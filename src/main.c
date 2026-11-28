// Spectrum: spectrum analyser and waterfall for the M5Stack CardputerZero.
// Sources: the built-in microphone (audio FFT) or a radio cap (RSSI sweep,
// receive only, see radio.c). Draws straight into /dev/fb0 (RGB565) and reads
// the keyboard through evdev, like the other apps in this folder.

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/fb.h>
#include <linux/input.h>
#include <math.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "font8.h"
#include "radio.h"

#define SCR_W 320
#define SCR_H 170
#define HDR_H 12
#define SPEC_Y HDR_H
#define SPEC_H 52
#define WF_Y (SPEC_Y + SPEC_H)
#define AXIS_H 10
#define WF_H (SCR_H - WF_Y - AXIS_H)
#define AXIS_Y (WF_Y + WF_H)
#define ADV 7 // glyph advance; the 8x8 font leaves the last column empty

enum { SRC_MIC, SRC_RADIO, NSRC };

static uint16_t back[SCR_H * SCR_W];
static uint16_t *fb;
static size_t fb_len;
static int fb_stride_px = SCR_W;
static volatile sig_atomic_t running = 1;

// ---------------------------------------------------------------- drawing
static inline uint16_t rgb(int r, int g, int b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h; j++) {
        if (j < 0 || j >= SCR_H) continue;
        for (int i = x; i < x + w; i++)
            if (i >= 0 && i < SCR_W) back[j * SCR_W + i] = c;
    }
}

static inline void pset(int x, int y, uint16_t c)
{
    if (x >= 0 && y >= 0 && x < SCR_W && y < SCR_H) back[y * SCR_W + x] = c;
}

static int text_w(const char *s) { return (int)strlen(s) * ADV; }

static void draw_text(int x, int y, const char *s, uint16_t c)
{
    for (; *s; s++, x += ADV) {
        unsigned ch = (unsigned char)*s;
        if (ch < 0x20 || ch > 0x7E) ch = '?';
        const unsigned char *g = font8[ch - 0x20];
        for (int j = 0; j < FONT_H; j++)
            for (int i = 0; i < 8; i++)
                if (g[j] & (0x80 >> i)) pset(x + i, y + j, c);
    }
}

// Text with a dark halo so it stays readable on top of the plot.
static void draw_text_halo(int x, int y, const char *s, uint16_t c)
{
    static const int ox[8] = {-1, 0, 1, -1, 1, -1, 0, 1}, oy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    for (int k = 0; k < 8; k++) draw_text(x + ox[k], y + oy[k], s, rgb(4, 6, 10));
    draw_text(x, y, s, c);
}

static void dim_rect(int x, int y, int w, int h)
{
    for (int j = y; j < y + h && j < SCR_H; j++)
        for (int i = x; i < x + w && i < SCR_W; i++) {
            uint16_t p = back[j * SCR_W + i];
            back[j * SCR_W + i] = (uint16_t)((p >> 2) & 0x39E7);
        }
}

// Colour map for levels 0..255: night blue, violet, ember, gold, white.
static uint16_t pal[256], pal_dim[256];
static void build_palette(void)
{
    static const float st[][4] = {
        {0.00f, 4, 6, 14}, {0.18f, 18, 22, 78}, {0.38f, 92, 28, 132}, {0.58f, 196, 54, 92},
        {0.76f, 246, 132, 36}, {0.90f, 254, 214, 92}, {1.00f, 255, 252, 230}};
    for (int i = 0; i < 256; i++) {
        float t = i / 255.0f;
        int k = 0;
        while (k < 5 && t > st[k + 1][0]) k++;
        float u = (t - st[k][0]) / (st[k + 1][0] - st[k][0]);
        float r = st[k][1] + u * (st[k + 1][1] - st[k][1]);
        float g = st[k][2] + u * (st[k + 1][2] - st[k][2]);
        float b = st[k][3] + u * (st[k + 1][3] - st[k][3]);
        pal[i] = rgb((int)r, (int)g, (int)b);
        pal_dim[i] = rgb((int)(r * 0.38f), (int)(g * 0.38f), (int)(b * 0.38f));
    }
}

// ------------------------------------------------------------------ views
typedef struct {
    const char *name;
    double lo, hi; // Hz for the mic, MHz for radio
    int logx;
} view_t;

static const view_t mic_views[] = {
    {"LOG 30-24k", 30, 24000, 1},
    {"0-24 kHz", 0, 24000, 0},
    {"VOICE 0-4k", 0, 4000, 0},
    {"BASS 0-1k", 0, 1000, 0},
    {"ULTRA 15-24k", 15000, 24000, 0},
};
#define N_MIC_VIEWS ((int)(sizeof mic_views / sizeof mic_views[0]))

static int src = SRC_MIC;
static int mic_view = 0;
static view_t radio_view = {"", 433.05, 434.79, 0};

static const view_t *cur_view(void) { return src == SRC_MIC ? &mic_views[mic_view] : &radio_view; }

static double col_freq(const view_t *v, double x) // x in columns, may be fractional
{
    double t = x / SCR_W;
    return v->logx ? v->lo * pow(v->hi / v->lo, t) : v->lo + t * (v->hi - v->lo);
}

static double freq_col(const view_t *v, double f)
{
    double t = v->logx ? log(f / v->lo) / log(v->hi / v->lo) : (f - v->lo) / (v->hi - v->lo);
    return t * SCR_W;
}

// Resample values at centres a + i*d (i < n) onto the screen columns:
// maximum over the column when it spans several values, otherwise interpolate.
static void map_columns(const float *val, int n, double a, double d, const view_t *v, float *out)
{
    for (int x = 0; x < SCR_W; x++) {
        double il = (col_freq(v, x) - a) / d, ir = (col_freq(v, x + 1) - a) / d;
        float r = NAN;
        if (ir - il >= 1.0) {
            int i0 = (int)ceil(il), i1 = (int)floor(ir);
            if (i0 < 0) i0 = 0;
            if (i1 > n - 1) i1 = n - 1;
            for (int i = i0; i <= i1; i++)
                if (!isnan(val[i]) && (isnan(r) || val[i] > r)) r = val[i];
        } else {
            double c = (il + ir) / 2;
            if (c < 0) c = 0;
            if (c > n - 1) c = n - 1;
            int i = (int)c;
            if (i > n - 2) i = n - 2;
            double t = c - i;
            if (i >= 0 && !isnan(val[i]) && !isnan(val[i + 1]))
                r = (float)(val[i] + t * (val[i + 1] - val[i]));
            else if (i >= 0)
                r = isnan(val[i]) ? val[i + 1] : val[i];
        }
        out[x] = r;
    }
}

// -------------------------------------------------------------- mic input
#define FS 48000
#define NFFT 4096
#define RING 16384

static int16_t ring[RING];
static uint64_t ring_total;
static int rec_fd = -1;
static pid_t rec_pid = -1;
static uint8_t rec_part[4];
static int rec_part_n;

static void mic_start(void)
{
    if (rec_fd >= 0) return;
    int p[2];
    if (pipe2(p, O_CLOEXEC)) return;
    pid_t pid = fork();
    if (pid == 0) {
        dup2(p[1], 1);
        int dn = open("/dev/null", O_WRONLY);
        if (dn >= 0) dup2(dn, 2);
        execlp("pw-record", "pw-record", "--rate", "48000", "--channels", "2", "--format", "s16",
               "--latency", "20ms", "-", (char *)NULL);
        _exit(127);
    }
    close(p[1]);
    if (pid < 0) { close(p[0]); return; }
    fcntl(p[0], F_SETFL, O_NONBLOCK);
    fcntl(p[0], F_SETPIPE_SZ, 1 << 18);
    rec_fd = p[0];
    rec_pid = pid;
    rec_part_n = 0;
}

static void mic_stop(void)
{
    if (rec_pid > 0) {
        kill(rec_pid, SIGTERM);
        waitpid(rec_pid, NULL, 0);
    }
    if (rec_fd >= 0) close(rec_fd);
    rec_fd = -1;
    rec_pid = -1;
}

// Returns the number of new mono samples. The MEMS mic sits on the left channel.
static int mic_poll(void)
{
    if (rec_fd < 0) return 0;
    uint8_t buf[16384];
    int got = 0;
    for (;;) {
        ssize_t n = read(rec_fd, buf, sizeof buf);
        if (n <= 0) {
            if (n == 0 || (errno != EAGAIN && errno != EINTR)) mic_stop();
            break;
        }
        for (ssize_t k = 0; k < n; k++) {
            rec_part[rec_part_n++] = buf[k];
            if (rec_part_n == 4) {
                ring[ring_total % RING] = (int16_t)(rec_part[0] | (rec_part[1] << 8));
                ring_total++;
                got++;
                rec_part_n = 0;
            }
        }
    }
    return got;
}

// ------------------------------------------------------------------- FFT
static float win[NFFT], fre[NFFT], fim[NFFT], twr[NFFT / 2], twi[NFFT / 2];
static uint16_t rev[NFFT];
static float bins_db[NFFT / 2];

static void fft_init(void)
{
    int bits = 0;
    while ((1 << bits) < NFFT) bits++;
    for (int i = 0; i < NFFT; i++) {
        int r = 0;
        for (int b = 0; b < bits; b++)
            if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        rev[i] = (uint16_t)r;
        win[i] = 0.5f - 0.5f * cosf(2 * (float)M_PI * i / NFFT);
    }
    for (int i = 0; i < NFFT / 2; i++) {
        twr[i] = cosf(2 * (float)M_PI * i / NFFT);
        twi[i] = -sinf(2 * (float)M_PI * i / NFFT);
    }
}

static void mic_spectrum(void)
{
    uint64_t start = ring_total - NFFT;
    for (int i = 0; i < NFFT; i++) {
        fre[rev[i]] = ring[(start + i) % RING] * win[i];
        fim[rev[i]] = 0;
    }
    for (int len = 2; len <= NFFT; len <<= 1) {
        int half = len >> 1, step = NFFT / len;
        for (int i = 0; i < NFFT; i += len)
            for (int j = 0; j < half; j++) {
                float wr = twr[j * step], wi = twi[j * step];
                int a = i + j, b = a + half;
                float xr = fre[b] * wr - fim[b] * wi, xi = fre[b] * wi + fim[b] * wr;
                fre[b] = fre[a] - xr; fim[b] = fim[a] - xi;
                fre[a] += xr; fim[a] += xi;
            }
    }
    // dBFS of a full-scale sine: amplitude * N/4 with a Hann window.
    const float norm = 20 * log10f(32768.0f * NFFT / 4);
    for (int k = 0; k < NFFT / 2; k++)
        bins_db[k] = 10 * log10f(fre[k] * fre[k] + fim[k] * fim[k] + 1e-9f) - norm;
    bins_db[0] = bins_db[1];
}

// ------------------------------------------------------------- app state
static float col[SCR_W], disp[SCR_W], hold[SCR_W];
static uint16_t wf[WF_H][SCR_W];
static int wf_head; // row index of the newest line
static int hold_on = 1, paused, show_help, auto_level = 1;
static float lvl_floor[NSRC] = {-105, -110}, lvl_range[NSRC] = {70, 42};
static int cursor_x = SCR_W / 2, cursor_timer;
static unsigned radio_seen_seq, radio_seen_gen = ~0u;
static int help_timer = 150;
static char peak_txt[64], peak_note[48];
static double peak_f = -1;

static void reset_traces(void)
{
    memset(wf, 0, sizeof wf);
    for (int x = 0; x < SCR_W; x++) col[x] = disp[x] = hold[x] = NAN;
    peak_f = -1;
    peak_txt[0] = peak_note[0] = 0;
}

static int level_idx(float db)
{
    float t = (db - lvl_floor[src]) / lvl_range[src];
    int i = (int)(t * 255);
    return i < 0 ? 0 : i > 255 ? 255 : i;
}

static void push_row(void)
{
    wf_head = (wf_head + WF_H - 1) % WF_H;
    for (int x = 0; x < SCR_W; x++) wf[wf_head][x] = isnan(col[x]) ? pal[0] : pal[level_idx(col[x])];
}

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

static float noise_floor(const float *v, int n)
{
    static float tmp[SCR_W];
    int m = 0;
    for (int i = 0; i < n && m < SCR_W; i++)
        if (!isnan(v[i])) tmp[m++] = v[i];
    if (!m) return NAN;
    qsort(tmp, (size_t)m, sizeof tmp[0], cmp_float);
    return tmp[m * 2 / 5];
}

static void adapt_level(float rate)
{
    if (!auto_level) return;
    float nf = noise_floor(col, SCR_W);
    if (isnan(nf)) return;
    float target = nf - (src == SRC_MIC ? 8 : 3);
    lvl_floor[src] += rate * (target - lvl_floor[src]);
}

static void note_name(double f, char *out, size_t n)
{
    static const char *names[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
    double m = 69 + 12 * log2(f / 440.0);
    int k = (int)lround(m);
    int cents = (int)lround((m - k) * 100);
    if (k < 0 || k > 127) { out[0] = 0; return; }
    snprintf(out, n, "%s%d %+dc", names[k % 12], k / 12 - 1, cents);
}

static void mic_frame(int fresh)
{
    const view_t *v = &mic_views[mic_view];
    if (ring_total < NFFT) return;
    if (fresh && !paused) {
        mic_spectrum();
        map_columns(bins_db, NFFT / 2, 0, (double)FS / NFFT, v, col);
        // Peak inside the view, refined by a parabola through three bins.
        double bw = (double)FS / NFFT;
        int k0 = (int)ceil(fmax(v->lo, 60) / bw), k1 = (int)floor(v->hi / bw);
        if (k1 > NFFT / 2 - 2) k1 = NFFT / 2 - 2;
        int best = -1;
        for (int k = k0; k <= k1; k++)
            if (best < 0 || bins_db[k] > bins_db[best]) best = k;
        float nf = noise_floor(col, SCR_W);
        if (best > 0 && bins_db[best] > nf + 15) {
            float a = bins_db[best - 1], b = bins_db[best], c = bins_db[best + 1];
            float den = a - 2 * b + c, off = den != 0 ? 0.5f * (a - c) / den : 0;
            peak_f = (best + off) * bw;
            if (peak_f >= 1000) snprintf(peak_txt, sizeof peak_txt, "%.2f kHz %.0f dB", peak_f / 1000, b);
            else snprintf(peak_txt, sizeof peak_txt, "%.1f Hz %.0f dB", peak_f, b);
            note_name(peak_f, peak_note, sizeof peak_note);
        } else {
            peak_f = -1;
            snprintf(peak_txt, sizeof peak_txt, "quiet");
            peak_note[0] = 0;
        }
        push_row();
        adapt_level(0.04f);
    }
}

// Known allocations to name what is probably sending (Germany / EU first).
static const struct { double lo, hi; const char *what; } known[] = {
    {433.05, 434.79, "LPD433: remotes, sensors"},
    {446.0, 446.2, "PMR446 walkie-talkies"},
    {430.0, 440.0, "70 cm amateur band"},
    {868.9, 869.0, "wM-Bus meters"},
    {869.4, 869.65, "SRD 869.5: Meshtastic EU"},
    {868.0, 868.6, "SRD 868: LoRaWAN, sensors"},
    {863.0, 865.0, "SRD 863: wireless audio"},
    {865.0, 868.0, "SRD 865-868: RFID"},
    {868.6, 870.0, "SRD 868-870"},
    {314.5, 315.5, "315 MHz remotes (US)"},
    {902.0, 928.0, "US ISM 915"},
};

static const char *known_label(double mhz)
{
    for (size_t k = 0; k < sizeof known / sizeof known[0]; k++)
        if (mhz >= known[k].lo && mhz <= known[k].hi) return known[k].what;
    return "";
}

static int radio_status;
static char radio_msg[160], radio_chip[24], radio_band_name[16];
static float radio_ms;

static void radio_frame(void)
{
    static float live[RADIO_PTS], last[RADIO_PTS];
    pthread_mutex_lock(&R.lock);
    radio_status = R.status;
    snprintf(radio_msg, sizeof radio_msg, "%s", R.msg);
    unsigned seq = R.seq, gen = R.gen;
    double f0 = R.f0, f1 = R.f1;
    int kind = R.kind, band = R.band;
    radio_ms = R.sweep_ms;
    memcpy(live, R.live, sizeof live);
    memcpy(last, R.last, sizeof last);
    pthread_mutex_unlock(&R.lock);

    if (radio_status != RS_RUNNING) return;
    int nb;
    const radio_band *bands = radio_bands(kind, &nb);
    snprintf(radio_chip, sizeof radio_chip, "%s", kind == RK_SX1262 ? "SX1262" : "CC1101");
    if (gen != radio_seen_gen) {
        radio_seen_gen = gen;
        radio_view.lo = f0;
        radio_view.hi = f1;
        if (bands && band < nb) snprintf(radio_band_name, sizeof radio_band_name, "%s", bands[band].name);
        radio_view.name = radio_band_name;
        reset_traces();
        radio_seen_seq = seq;
        auto_level = 1;
    }
    if (paused) return;
    double step = (f1 - f0) / RADIO_PTS;
    map_columns(live, RADIO_PTS, f0 + step / 2, step, &radio_view, col);
    if (seq != radio_seen_seq) {
        radio_seen_seq = seq;
        float tmp[SCR_W];
        memcpy(tmp, col, sizeof tmp);
        map_columns(last, RADIO_PTS, f0 + step / 2, step, &radio_view, col);
        push_row();
        adapt_level(0.35f);
        // Strongest point of the last sweep.
        int best = 0;
        for (int i = 1; i < RADIO_PTS; i++)
            if (last[i] > last[best]) best = i;
        float nf = noise_floor(col, SCR_W);
        if (last[best] > nf + 8) {
            peak_f = f0 + (best + 0.5) * step;
            snprintf(peak_txt, sizeof peak_txt, "%.3f MHz %.0f dBm", peak_f, last[best]);
            snprintf(peak_note, sizeof peak_note, "%s", known_label(peak_f));
        } else {
            peak_f = -1;
            snprintf(peak_txt, sizeof peak_txt, "noise %.0f dBm", nf);
            peak_note[0] = 0;
        }
        memcpy(col, tmp, sizeof col);
    }
}

// ----------------------------------------------------------------- render
static const uint16_t C_BG = 0x0841;

static uint16_t accent(void) { return src == SRC_MIC ? rgb(255, 196, 92) : rgb(110, 214, 255); }

static void fmt_freq(double f, double step, char *out, size_t n)
{
    if (src == SRC_MIC) {
        if (f >= 1000) {
            if (fmod(f, 1000) == 0) snprintf(out, n, "%.0fk", f / 1000);
            else snprintf(out, n, "%.1fk", f / 1000);
        } else {
            snprintf(out, n, "%.0f", f);
        }
    } else {
        int dec = step >= 1 ? 0 : step >= 0.1 ? 1 : step >= 0.01 ? 2 : 3;
        snprintf(out, n, "%.*f", dec, f);
    }
}

static int ticks(const view_t *v, double *out, double *step_out)
{
    int n = 0;
    if (v->logx) {
        static const double cand[] = {50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000};
        for (size_t k = 0; k < sizeof cand / sizeof cand[0]; k++)
            if (cand[k] > v->lo && cand[k] < v->hi) out[n++] = cand[k];
        *step_out = 1;
        return n;
    }
    double span = v->hi - v->lo, raw = span / 6, mag = pow(10, floor(log10(raw)));
    double st = raw / mag < 1.5 ? mag : raw / mag < 3.5 ? 2 * mag : raw / mag < 7.5 ? 5 * mag : 10 * mag;
    for (double f = ceil(v->lo / st) * st; f < v->hi - st * 0.2 && n < 16; f += st)
        if (f > v->lo + st * 0.2) out[n++] = f;
    *step_out = st;
    return n;
}

static void render(void)
{
    const view_t *v = cur_view();
    for (int i = 0; i < SCR_W * SCR_H; i++) back[i] = C_BG;
    int radio_live = src == SRC_RADIO && radio_status == RS_RUNNING;
    int have = src == SRC_MIC ? ring_total >= NFFT : radio_live;

    // Waterfall, newest line on top.
    if (have)
        for (int r = 0; r < WF_H; r++)
            memcpy(&back[(WF_Y + r) * SCR_W], wf[(wf_head + r) % WF_H], SCR_W * 2);

    // Grid: frequency ticks and level lines every 10 dB.
    double tk[16], st;
    int nt = ticks(v, tk, &st);
    uint16_t grid = rgb(34, 40, 56);
    for (int k = 0; k < nt; k++) {
        int x = (int)lround(freq_col(v, tk[k]));
        for (int y = SPEC_Y; y < WF_Y; y += 2) pset(x, y, grid);
    }
    float fl = lvl_floor[src], rg = lvl_range[src];
    for (int d = (int)ceil(fl / 10) * 10; d < fl + rg; d += 10) {
        int y = WF_Y - 1 - (int)((d - fl) / rg * (SPEC_H - 1));
        for (int x = 0; x < SCR_W; x += 3) pset(x, y, grid);
        if (d % 20 == 0 && y > SPEC_Y + 10 && y < WF_Y - 3) {
            char b[12];
            snprintf(b, sizeof b, "%d", d);
            draw_text(SCR_W - text_w(b) - 1, y - 8, b, rgb(70, 80, 102));
        }
    }

    // Spectrum: filled area in the waterfall colours, bright edge, peak hold.
    if (have) {
        int prev_y = -1;
        for (int x = 0; x < SCR_W; x++) {
            if (!paused && !isnan(col[x])) {
                // Fast attack, slower release so the line does not flicker.
                disp[x] = isnan(disp[x]) || col[x] > disp[x] ? col[x] : disp[x] + 0.45f * (col[x] - disp[x]);
                if (hold_on && (isnan(hold[x]) || disp[x] > hold[x])) hold[x] = disp[x];
            }
            if (isnan(disp[x])) { prev_y = -1; continue; }
            int li = level_idx(disp[x]);
            int y = WF_Y - 1 - li * (SPEC_H - 1) / 255;
            for (int j = y + 1; j < WF_Y; j++) pset(x, j, pal_dim[li * 3 / 4]);
            uint16_t edge = pal[li < 150 ? 150 : li];
            if (prev_y >= 0) {
                int a = prev_y < y ? prev_y : y, b = prev_y < y ? y : prev_y;
                for (int j = a; j <= b; j++) pset(x, j, edge);
            }
            pset(x, y, edge);
            prev_y = y;
            if (hold_on && !isnan(hold[x])) {
                int hy = WF_Y - 1 - level_idx(hold[x]) * (SPEC_H - 1) / 255;
                if (hy < y - 1) pset(x, hy, rgb(150, 160, 190));
            }
        }
    }
    // Separator between spectrum and waterfall.
    for (int x = 0; x < SCR_W; x++) pset(x, WF_Y - 1, rgb(46, 54, 74));

    // Peak marker.
    if (have && peak_f > 0) {
        int px = (int)lround(freq_col(v, peak_f));
        if (px >= 0 && px < SCR_W && !isnan(disp[px])) {
            // Small arrow just above the trace, pointing down at the peak.
            uint16_t a = accent();
            int ty = WF_Y - 1 - level_idx(disp[px]) * (SPEC_H - 1) / 255 - 3;
            if (ty < SPEC_Y + 4) ty = SPEC_Y + 4;
            for (int k = 0; k < 3; k++)
                for (int i = -(2 - k); i <= 2 - k; i++) pset(px + i, ty - 3 + k, a);
        }
    }

    // Cursor.
    char ctxt[64] = "";
    if (cursor_timer > 0 && have) {
        for (int y = SPEC_Y; y < AXIS_Y; y += 2) pset(cursor_x, y, 0xFFFF);
        double f = col_freq(v, cursor_x + 0.5);
        char fb2[24];
        fmt_freq(f, src == SRC_MIC ? 1 : (v->hi - v->lo) / 1000, fb2, sizeof fb2);
        float lv = disp[cursor_x];
        snprintf(ctxt, sizeof ctxt, "%s%s  %.0f %s", fb2, src == SRC_MIC ? " Hz" : " MHz", isnan(lv) ? 0 : lv,
                 src == SRC_MIC ? "dB" : "dBm");
    }

    // Readout in the top left of the spectrum.
    if (have) {
        if (ctxt[0]) {
            draw_text_halo(3, SPEC_Y + 2, ctxt, 0xFFFF);
        } else {
            draw_text_halo(3, SPEC_Y + 2, peak_txt, accent());
            if (peak_note[0]) draw_text_halo(3, SPEC_Y + 12, peak_note, rgb(200, 206, 222));
        }
    }

    // Axis.
    fill_rect(0, AXIS_Y, SCR_W, AXIS_H, rgb(10, 12, 18));
    int last_end = -100;
    for (int k = 0; k < nt; k++) {
        int x = (int)lround(freq_col(v, tk[k]));
        char b[16];
        fmt_freq(tk[k], st, b, sizeof b);
        int w = text_w(b), lx = x - w / 2;
        if (lx < 0 || lx + w > SCR_W || lx < last_end + 6) continue;
        pset(x, AXIS_Y, rgb(120, 130, 150));
        draw_text(lx, AXIS_Y + 2, b, rgb(120, 130, 150));
        last_end = lx + w;
    }

    // Header: source tabs, view, state.
    fill_rect(0, 0, SCR_W, HDR_H, rgb(12, 14, 22));
    static const char *tabs[NSRC] = {"MIC", "RADIO"};
    int x = 2;
    for (int s = 0; s < NSRC; s++) {
        int w = text_w(tabs[s]) + 8;
        if (s == src) {
            fill_rect(x, 1, w, HDR_H - 2, accent());
            draw_text(x + 4, 2, tabs[s], rgb(12, 14, 22));
        } else {
            draw_text(x + 4, 2, tabs[s], rgb(96, 104, 124));
        }
        x += w + 2;
    }
    char info[64];
    if (src == SRC_MIC) snprintf(info, sizeof info, "%s", v->name);
    else if (radio_live) snprintf(info, sizeof info, "%s %s", radio_chip, v->name);
    else snprintf(info, sizeof info, "%s", radio_status == RS_PROBING ? "searching" : "no cap");
    draw_text(x + 6, 2, info, rgb(210, 214, 226));
    char flags[48] = "";
    if (paused) strcat(flags, "FREEZE ");
    if (auto_level) strcat(flags, "AUTO ");
    if (hold_on) strcat(flags, "HOLD ");
    if (radio_live && radio_ms > 0) {
        char b[16];
        snprintf(b, sizeof b, "%.0fms", radio_ms);
        strcat(flags, b);
    }
    draw_text(SCR_W - text_w(flags) - 2, 2, flags, rgb(96, 104, 124));

    // Radio status message instead of the plot.
    if (src == SRC_RADIO && !radio_live) {
        char m[160];
        snprintf(m, sizeof m, "%s", radio_msg);
        int nl = 1;
        for (char *p = m; *p; p++) if (*p == '|') nl++;
        int y = WF_Y + (WF_H - nl * 12) / 2 - 10;
        char *save, *line = strtok_r(m, "|", &save);
        int first = 1;
        while (line) {
            draw_text((SCR_W - text_w(line)) / 2, y, line, first ? accent() : rgb(200, 206, 222));
            y += 12;
            first = 0;
            line = strtok_r(NULL, "|", &save);
        }
        const char *note = "Receive only. Caps are never hot-plugged.";
        draw_text((SCR_W - text_w(note)) / 2, AXIS_Y - 14, note, rgb(80, 88, 108));
    }

    if (show_help || help_timer > 0) {
        static const char *lines[] = {
            "SPECTRUM",
            "TAB / 1 2     mic or radio cap",
            "Q / E         view or band",
            "left right    cursor",
            "up down       level   A auto",
            "P peak hold   R reset hold",
            "SPACE freeze  H help  ESC quit",
            "Radio: LoRa-1262 or CC1101 cap,",
            "receive only, attach powered off.",
        };
        int n = (int)(sizeof lines / sizeof lines[0]);
        int bw = 250, bh = n * 11 + 8, bx = (SCR_W - bw) / 2, by = HDR_H + 4;
        dim_rect(bx, by, bw, bh);
        for (int k = 0; k < n; k++)
            draw_text(bx + 8, by + 5 + k * 11, lines[k], k == 0 ? accent() : 0xFFFF);
    }
}

static void present(void)
{
    if (fb_stride_px == SCR_W) memcpy(fb, back, sizeof back);
    else
        for (int y = 0; y < SCR_H; y++) memcpy(fb + y * fb_stride_px, back + y * SCR_W, SCR_W * 2);
}

// ------------------------------------------------------------------ input
static int open_keyboard(int grab)
{
    const char *env = getenv("APPLAUNCH_LINUX_KEYBOARD_DEVICE");
    if (env) {
        int fd = open(env, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd >= 0) { if (grab) ioctl(fd, EVIOCGRAB, 1); return fd; }
    }
    DIR *d = opendir("/dev/input");
    if (!d) return -1;
    struct dirent *e;
    int found = -1;
    while ((e = readdir(d)) && found < 0) {
        if (strncmp(e->d_name, "event", 5) != 0) continue;
        char path[300];
        snprintf(path, sizeof path, "/dev/input/%s", e->d_name);
        int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        char name[128] = "";
        ioctl(fd, EVIOCGNAME(sizeof name), name);
        if (strstr(name, "tca8418")) found = fd; else close(fd);
    }
    closedir(d);
    if (found >= 0 && grab) ioctl(found, EVIOCGRAB, 1);
    return found;
}

static uint8_t held[KEY_MAX + 1];
static int held_frames;

static void set_source(int s)
{
    if (s == src) return;
    if (src == SRC_RADIO) radio_stop();
    if (src == SRC_MIC) mic_stop();
    src = s;
    reset_traces();
    auto_level = 1;
    paused = 0;
    if (src == SRC_MIC) { ring_total = 0; mic_start(); }
    else { radio_seen_gen = ~0u; radio_status = RS_PROBING; radio_msg[0] = 0; radio_start(); }
}

static void on_key(int code)
{
    if (code != KEY_H && code != KEY_HELP) help_timer = 0;
    switch (code) {
    case KEY_TAB: set_source((src + 1) % NSRC); break;
    case KEY_1: set_source(SRC_MIC); break;
    case KEY_2: set_source(SRC_RADIO); break;
    case KEY_Q: case KEY_E: {
        int d = code == KEY_E ? 1 : -1;
        if (src == SRC_MIC) { mic_view = (mic_view + d + N_MIC_VIEWS) % N_MIC_VIEWS; reset_traces(); }
        else radio_step_band(d);
        break;
    }
    case KEY_LEFT: cursor_x = cursor_x > 0 ? cursor_x - 1 : 0; cursor_timer = 150; held_frames = 0; break;
    case KEY_RIGHT: cursor_x = cursor_x < SCR_W - 1 ? cursor_x + 1 : SCR_W - 1; cursor_timer = 150; held_frames = 0; break;
    case KEY_UP: lvl_floor[src] += 5; auto_level = 0; break;
    case KEY_DOWN: lvl_floor[src] -= 5; auto_level = 0; break;
    case KEY_A: auto_level = 1; break;
    case KEY_P: hold_on = !hold_on; for (int x = 0; x < SCR_W; x++) hold[x] = NAN; break;
    case KEY_R: for (int x = 0; x < SCR_W; x++) hold[x] = NAN; break;
    case KEY_SPACE: case KEY_ENTER: paused = !paused; break;
    case KEY_H: case KEY_HELP: show_help = !show_help; help_timer = 0; break;
    case KEY_ESC: if (show_help) show_help = 0; else running = 0; break;
    }
}

static void poll_keys(int fd)
{
    struct input_event ev[32];
    ssize_t n;
    while (fd >= 0 && (n = read(fd, ev, sizeof ev)) > 0)
        for (size_t k = 0; k < (size_t)n / sizeof ev[0]; k++) {
            if (ev[k].type != EV_KEY || ev[k].code > KEY_MAX) continue;
            if (ev[k].value == 1) on_key(ev[k].code);
            held[ev[k].code] = ev[k].value != 0;
        }
    // Holding left/right moves the cursor faster after a short delay.
    if (held[KEY_LEFT] || held[KEY_RIGHT]) {
        held_frames++;
        if (held_frames > 8) {
            int sp = held_frames > 40 ? 6 : 2;
            cursor_x += held[KEY_RIGHT] ? sp : -sp;
            if (cursor_x < 0) cursor_x = 0;
            if (cursor_x > SCR_W - 1) cursor_x = SCR_W - 1;
        }
        cursor_timer = 150;
    }
}

// ------------------------------------------------------------------- main
static void on_signal(int s) { (void)s; running = 0; }

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

int main(int argc, char **argv)
{
    int grab = 0, start_src = SRC_MIC;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--grab")) grab = 1;
        else if (!strcmp(argv[i], "--radio")) start_src = SRC_RADIO;
    }
    struct sigaction sa = {0};
    sa.sa_handler = on_signal;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    int fbfd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
    if (fbfd < 0) { perror("/dev/fb0"); return 1; }
    struct fb_var_screeninfo var;
    struct fb_fix_screeninfo fix;
    if (ioctl(fbfd, FBIOGET_VSCREENINFO, &var) || ioctl(fbfd, FBIOGET_FSCREENINFO, &fix)) {
        perror("fb ioctl");
        return 1;
    }
    if (var.bits_per_pixel != 16 || var.xres < SCR_W || var.yres < SCR_H) {
        fprintf(stderr, "unexpected framebuffer %ux%u@%u\n", var.xres, var.yres, var.bits_per_pixel);
        return 1;
    }
    fb_stride_px = (int)(fix.line_length / 2);
    fb_len = fix.line_length * var.yres;
    fb = mmap(NULL, fb_len, PROT_READ | PROT_WRITE, MAP_SHARED, fbfd, 0);
    if (fb == MAP_FAILED) { perror("mmap fb"); return 1; }

    int kbd = open_keyboard(grab);
    if (kbd < 0) fprintf(stderr, "keyboard not found, running without input\n");

    build_palette();
    fft_init();
    reset_traces();
    src = -1;
    set_source(start_src);

    const double dt = 1.0 / 30.0;
    double next = now_s();
    while (running) {
        poll_keys(kbd);
        if (src == SRC_MIC) {
            int got = mic_poll();
            if (rec_fd < 0) mic_start(); // pw-record died: try again
            mic_frame(got > 0);
        } else {
            radio_frame();
        }
        render();
        present();
        if (help_timer > 0) help_timer--;
        if (cursor_timer > 0) cursor_timer--;

        double t = now_s();
        next += dt;
        if (next > t) {
            struct timespec ts = {0, (long)((next - t) * 1e9)};
            nanosleep(&ts, NULL);
        } else {
            next = t;
        }
    }
    mic_stop();
    radio_stop();
    memset(back, 0, sizeof back);
    present();
    munmap(fb, fb_len);
    close(fbfd);
    if (kbd >= 0) close(kbd);
    return 0;
}
