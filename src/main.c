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
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "font8.h"
#include "png.h"
#include "radio.h"

#define SCR_W 320
#define SCR_H 170
#define HDR_H 12
#define AXIS_H 10
#define BODY_Y HDR_H
#define BODY_H (SCR_H - HDR_H - AXIS_H) // 148
#define AXIS_Y (SCR_H - AXIS_H)
#define WF_MAX BODY_H
#define ADV 7 // glyph advance; the 8x8 font leaves the last column empty

enum { SRC_MIC, SRC_RADIO, NSRC };
enum { MODE_SPLIT, MODE_SPEC, MODE_WF, MODE_EXTRA, NMODES }; // EXTRA: signal list / octave bars

static uint16_t back[SCR_H * SCR_W], saved_fb[SCR_H * SCR_W];
static uint16_t *fb;
static size_t fb_len;
static int fb_stride_px = SCR_W;
static volatile sig_atomic_t running = 1;

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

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

// ---------------------------------------------------------------- palettes
#define NPAL 3
static const char *pal_name[NPAL] = {"EMBER", "TURBO", "MONO"};
static uint16_t pals[NPAL][256], pals_dim[NPAL][256];
static int palette;
#define pal pals[palette]
#define pal_dim pals_dim[palette]

static void build_palettes(void)
{
    static const float st[NPAL][8][4] = {
        {{0.00f, 4, 6, 14}, {0.18f, 18, 22, 78}, {0.38f, 92, 28, 132}, {0.58f, 196, 54, 92},
         {0.76f, 246, 132, 36}, {0.90f, 254, 214, 92}, {1.00f, 255, 252, 230}, {2, 0, 0, 0}},
        {{0.00f, 6, 8, 30}, {0.15f, 40, 60, 170}, {0.32f, 30, 150, 230}, {0.48f, 40, 220, 170},
         {0.62f, 150, 240, 60}, {0.78f, 250, 200, 40}, {0.90f, 240, 90, 30}, {1.00f, 150, 20, 20}},
        {{0.00f, 4, 5, 8}, {1.00f, 245, 248, 255}, {2, 0, 0, 0}},
    };
    for (int p = 0; p < NPAL; p++)
        for (int i = 0; i < 256; i++) {
            float t = i / 255.0f;
            int k = 0;
            while (k < 7 && st[p][k + 1][0] <= 1.0f && t > st[p][k + 1][0]) k++;
            const float *a = st[p][k], *b = st[p][k + 1][0] <= 1.0f ? st[p][k + 1] : st[p][k];
            float u = b[0] > a[0] ? (t - a[0]) / (b[0] - a[0]) : 0;
            float r = a[1] + u * (b[1] - a[1]), g = a[2] + u * (b[2] - a[2]), bl = a[3] + u * (b[3] - a[3]);
            pals[p][i] = rgb((int)r, (int)g, (int)bl);
            pals_dim[p][i] = rgb((int)(r * 0.38f), (int)(g * 0.38f), (int)(bl * 0.38f));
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
static int mic_view = 0; // -1 = zoomed (mic_zoom)
static view_t mic_zoom = {"ZOOM", 0, 4000, 0};
static view_t radio_view = {"", 433.05, 434.79, 0};
static int mode[NSRC];

static const view_t *cur_view(void)
{
    if (src == SRC_RADIO) return &radio_view;
    return mic_view < 0 ? &mic_zoom : &mic_views[mic_view];
}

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
static double rec_started, rec_retry_at;
static int rec_fails;

static void mic_start(void)
{
    if (rec_fd >= 0 || now_s() < rec_retry_at) return;
    int p[2];
    if (pipe2(p, O_CLOEXEC)) return;
    pid_t parent = getpid();
    pid_t pid = fork();
    if (pid == 0) {
        signal(SIGPIPE, SIG_DFL);
        prctl(PR_SET_PDEATHSIG, SIGTERM);
        if (getppid() != parent) _exit(0);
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
    rec_started = now_s();
}

static void mic_stop(void)
{
    if (rec_pid > 0) {
        kill(rec_pid, SIGTERM);
        for (int k = 0; k < 40 && waitpid(rec_pid, NULL, WNOHANG) == 0; k++) usleep(5000);
        if (waitpid(rec_pid, NULL, WNOHANG) == 0) {
            kill(rec_pid, SIGKILL);
            waitpid(rec_pid, NULL, 0);
        }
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
            if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
                // pw-record ended: back off, and count it as a failure if it died early.
                rec_fails = now_s() - rec_started < 2 ? rec_fails + 1 : 1;
                rec_retry_at = now_s() + (rec_fails > 3 ? 3 : 1);
                mic_stop();
            }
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
    if (got && now_s() - rec_started > 2) rec_fails = 0;
    return got;
}

// ------------------------------------------------------------------- FFT
static float win[NFFT], fre[NFFT], fim[NFFT], twr[NFFT / 2], twi[NFFT / 2];
static uint16_t rev[NFFT];
static float bins_db[NFFT / 2], bins_pow[NFFT / 2];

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
    double mean = 0;
    for (int i = 0; i < NFFT; i++) mean += ring[(start + i) % RING];
    mean /= NFFT;
    for (int i = 0; i < NFFT; i++) {
        fre[rev[i]] = (float)(ring[(start + i) % RING] - mean) * win[i];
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
    const float scale = 1.0f / ((32768.0f * NFFT / 4) * (32768.0f * NFFT / 4));
    for (int k = 0; k < NFFT / 2; k++) {
        bins_pow[k] = (fre[k] * fre[k] + fim[k] * fim[k]) * scale;
        bins_db[k] = 10 * log10f(bins_pow[k] + 1e-14f);
    }
    bins_db[0] = bins_db[1];
    bins_pow[0] = 0;
}

// Third-octave bands 25 Hz .. 20 kHz and an A-weighted total.
#define NBANDS 30
static float band_db[NBANDS], band_disp[NBANDS], band_hold[NBANDS];
static float la_total = NAN;

static double a_weight_db(double f)
{
    double f2 = f * f;
    double ra = 12194.0 * 12194.0 * f2 * f2 /
                ((f2 + 20.6 * 20.6) * sqrt((f2 + 107.7 * 107.7) * (f2 + 737.9 * 737.9)) * (f2 + 12194.0 * 12194.0));
    return 20 * log10(ra) + 2.0;
}

static void mic_bands(void)
{
    double bw = (double)FS / NFFT, sum_a = 0;
    static float aw[NFFT / 2];
    static int aw_init;
    if (!aw_init) {
        for (int k = 1; k < NFFT / 2; k++) aw[k] = (float)pow(10, a_weight_db(k * bw) / 10);
        aw_init = 1;
    }
    for (int b = 0; b < NBANDS; b++) {
        double fc = 1000 * pow(2, (b - 16) / 3.0), lo = fc * pow(2, -1 / 6.0), hi = fc * pow(2, 1 / 6.0);
        double p = 0;
        for (int k = (int)ceil(lo / bw); k <= (int)floor(hi / bw) && k < NFFT / 2; k++) p += bins_pow[k];
        if (p == 0) { // narrower than a bin: take the bin under the centre
            int k = (int)lround(fc / bw);
            if (k < NFFT / 2) p = bins_pow[k];
        }
        band_db[b] = (float)(10 * log10(p + 1e-14));
    }
    for (int k = 1; k < NFFT / 2; k++) sum_a += bins_pow[k] * aw[k];
    // Hann window spreads one sine over ~1.5 bins of equivalent noise bandwidth.
    la_total = (float)(10 * log10(sum_a / 1.5 + 1e-14));
}

// ------------------------------------------------------------- app state
static float col[SCR_W], disp[SCR_W], hold[SCR_W], acc[SCR_W];
static float wfd[WF_MAX][SCR_W]; // waterfall in dB, so level changes re-colour history
static int wf_head, acc_n;
static int wf_avg_i; // index into wf_avg_tab
static const int wf_avg_tab[4] = {1, 2, 4, 8};
static int hold_on = 1, paused, show_help, auto_level = 1;
static float lvl_floor[NSRC] = {-105, -110}, lvl_base[NSRC] = {70, 40}, lvl_range[NSRC] = {70, 40};
static float lvl_peak[NSRC] = {NAN, NAN};
static int cursor_x = SCR_W / 2, cursor_timer;
static unsigned radio_seen_seq, radio_seen_gen = ~0u;
static int help_timer;
static char peak_txt[64], peak_note[48];
static double peak_f = -1;
static char toast[64];
static int toast_timer;

static void say(const char *s)
{
    snprintf(toast, sizeof toast, "%s", s);
    toast_timer = 60;
}

typedef struct {
    double f;
    float max, now;
    int hits;
    double first, last;
} sigent_t;
#define MAXSIG 24
static sigent_t sigs[MAXSIG];
static int nsig;

static void reset_traces(void)
{
    for (int r = 0; r < WF_MAX; r++)
        for (int x = 0; x < SCR_W; x++) wfd[r][x] = NAN;
    for (int x = 0; x < SCR_W; x++) col[x] = disp[x] = hold[x] = acc[x] = NAN;
    for (int b = 0; b < NBANDS; b++) band_disp[b] = band_hold[b] = NAN;
    acc_n = 0;
    peak_f = -1;
    peak_txt[0] = peak_note[0] = 0;
    nsig = 0;
    lvl_peak[src] = NAN;
}

static int level_idx(float db)
{
    float t = (db - lvl_floor[src]) / lvl_range[src];
    int i = (int)(t * 255);
    return i < 0 ? 0 : i > 255 ? 255 : i;
}

static void push_row(void)
{
    for (int x = 0; x < SCR_W; x++)
        if (!isnan(col[x]) && (isnan(acc[x]) || col[x] > acc[x])) acc[x] = col[x];
    if (++acc_n < wf_avg_tab[wf_avg_i]) return;
    wf_head = (wf_head + WF_MAX - 1) % WF_MAX;
    memcpy(wfd[wf_head], acc, sizeof acc);
    for (int x = 0; x < SCR_W; x++) acc[x] = NAN;
    acc_n = 0;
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

// Auto level: the floor follows the noise, the top follows the strongest
// signal (decaying slowly), never closer than the chosen base range.
static void adapt_level(float rate, float decay)
{
    float nf = noise_floor(col, SCR_W), mx = NAN;
    for (int x = 0; x < SCR_W; x++)
        if (!isnan(col[x]) && (isnan(mx) || col[x] > mx)) mx = col[x];
    if (isnan(nf)) return;
    float *pk = &lvl_peak[src];
    *pk = isnan(*pk) || mx > *pk ? mx : *pk - decay;
    if (!auto_level) { lvl_range[src] = lvl_base[src]; return; }
    float target = nf - (src == SRC_MIC ? 8 : 3);
    lvl_floor[src] += rate * (target - lvl_floor[src]);
    float r = *pk + 4 - lvl_floor[src];
    if (r < lvl_base[src]) r = lvl_base[src];
    if (r > 130) r = 130;
    lvl_range[src] += 0.5f * (r - lvl_range[src]);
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
    const view_t *v = cur_view();
    if (ring_total < NFFT || !fresh || paused) return;
    mic_spectrum();
    mic_bands();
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
    adapt_level(0.04f, 0.15f);
}

// Known allocations to name what is probably sending (Germany / EU first).
static const struct { double lo, hi; const char *what; } known[] = {
    {433.05, 434.79, "LPD433: remotes, sensors"},
    {446.0, 446.2, "PMR446 walkie-talkies"},
    {430.0, 440.0, "70 cm amateur band"},
    {868.9, 869.0, "wM-Bus meters"},
    {869.4, 869.65, "Meshtastic EU, SRD 869.5"},
    {868.0, 868.6, "SRD 868: LoRaWAN, sensors"},
    {863.0, 865.0, "SRD 863: wireless audio"},
    {865.0, 868.0, "SRD 865-868: RFID"},
    {868.6, 870.0, "SRD 868-870"},
    {314.5, 315.5, "315 MHz remotes (US)"},
    {902.0, 928.0, "US ISM 915"},
    {925.0, 960.0, "GSM-900 downlink"},
    {880.0, 915.0, "GSM-900 uplink"},
    {790.0, 862.0, "LTE 800"},
};

static const char *known_label(double mhz, double step)
{
    for (size_t k = 0; k < sizeof known / sizeof known[0]; k++)
        if (known[k].hi - known[k].lo >= step && mhz >= known[k].lo - step / 2 && mhz <= known[k].hi + step / 2)
            return known[k].what;
    return "";
}

static int freq_decimals(double step)
{
    return step < 0.005 ? 3 : step < 0.05 ? 2 : step < 0.5 ? 1 : 0;
}

static int radio_status, radio_kind;
static char radio_msg[200], radio_chip[24], radio_band_name[16];
static float radio_ms, radio_bw;
static double radio_step;

static void update_signals(const float *last, int n, double f0, double step, double t)
{
    float nf = noise_floor(last, n);
    if (isnan(nf)) return;
    for (int i = 0; i < nsig; i++) sigs[i].now = NAN;
    double tol = fmax(2.5 * step, 0.02);
    for (int i = 0; i < n; i++) {
        float v = last[i];
        if (isnan(v) || v < nf + 8) continue;
        int is_max = 1;
        for (int k = -2; k <= 2 && is_max; k++)
            if (k && i + k >= 0 && i + k < n && !isnan(last[i + k]) && last[i + k] > v) is_max = 0;
        if (!is_max) continue;
        double f = f0 + (i + 0.5) * step;
        int j = 0;
        while (j < nsig && fabs(sigs[j].f - f) > tol) j++;
        if (j == nsig) {
            if (nsig < MAXSIG) nsig++;
            else { // replace the entry not seen for the longest time
                j = 0;
                for (int k = 1; k < nsig; k++) if (sigs[k].last < sigs[j].last) j = k;
            }
            sigs[j] = (sigent_t){f, v, v, 0, t, t};
        }
        if (v > sigs[j].max) { sigs[j].max = v; sigs[j].f = f; }
        if (isnan(sigs[j].now) || v > sigs[j].now) sigs[j].now = v;
        if (sigs[j].last != t || sigs[j].hits == 0) sigs[j].hits++;
        sigs[j].last = t;
    }
}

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
    radio_bw = R.bw_khz;
    memcpy(live, R.live, sizeof live);
    memcpy(last, R.last, sizeof last);
    pthread_mutex_unlock(&R.lock);

    if (radio_status != RS_RUNNING) return;
    radio_kind = kind;
    int nb;
    const radio_band *bands = radio_bands(kind, &nb);
    snprintf(radio_chip, sizeof radio_chip, "%s", kind == RK_SX1262 ? "SX1262" : kind == RK_SIM ? "SIM" : "CC1101");
    if (gen != radio_seen_gen) {
        radio_seen_gen = gen;
        radio_view.lo = f0;
        radio_view.hi = f1;
        if (bands && band >= 0 && band < nb) snprintf(radio_band_name, sizeof radio_band_name, "%s", bands[band].name);
        else snprintf(radio_band_name, sizeof radio_band_name, "%.*f-%.*f", f1 - f0 < 10 ? 1 : 0, f0, f1 - f0 < 10 ? 1 : 0, f1);
        radio_view.name = radio_band_name;
        reset_traces();
        radio_seen_seq = seq;
    }
    radio_step = (f1 - f0) / RADIO_PTS;
    if (paused) return;
    double step = radio_step;
    map_columns(live, RADIO_PTS, f0 + step / 2, step, &radio_view, col);
    if (seq != radio_seen_seq) {
        radio_seen_seq = seq;
        float tmp[SCR_W];
        memcpy(tmp, col, sizeof tmp);
        map_columns(last, RADIO_PTS, f0 + step / 2, step, &radio_view, col);
        push_row();
        adapt_level(0.35f, 1.5f);
        update_signals(last, RADIO_PTS, f0, step, now_s());
        // Strongest point of the last sweep.
        int best = 0;
        for (int i = 1; i < RADIO_PTS; i++)
            if (!isnan(last[i]) && (isnan(last[best]) || last[i] > last[best])) best = i;
        float nf = noise_floor(col, SCR_W);
        if (!isnan(last[best]) && last[best] > nf + 8) {
            peak_f = f0 + (best + 0.5) * step;
            snprintf(peak_txt, sizeof peak_txt, "%.*f MHz %.0f dBm", freq_decimals(step), peak_f, last[best]);
            snprintf(peak_note, sizeof peak_note, "%s", known_label(peak_f, step));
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
#define C_DIM rgb(96, 104, 124)
#define C_TEXT rgb(200, 206, 222)
#define C_GRID rgb(34, 40, 56)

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

static int y_of(float db, int y0, int h)
{
    return y0 + h - 1 - level_idx(db) * (h - 1) / 255;
}

static void draw_spectrum(int y0, int h, const view_t *v, const double *tk, int nt)
{
    for (int k = 0; k < nt; k++) {
        int x = (int)lround(freq_col(v, tk[k]));
        for (int y = y0; y < y0 + h; y += 2) pset(x, y, C_GRID);
    }
    float fl = lvl_floor[src], rg = lvl_range[src];
    int stepdb = rg > 80 ? 20 : 10;
    for (int d = (int)ceil(fl / stepdb) * stepdb; d < fl + rg; d += stepdb) {
        int y = y0 + h - 1 - (int)((d - fl) / rg * (h - 1));
        for (int x = 0; x < SCR_W; x += 3) pset(x, y, C_GRID);
        if ((h > 80 || d % (2 * stepdb) == 0) && y > y0 + 10 && y < y0 + h - 3) {
            char b[12];
            snprintf(b, sizeof b, "%d", d);
            draw_text(SCR_W - text_w(b) - 1, y - 8, b, rgb(70, 80, 102));
        }
    }
    int prev_y = -1;
    for (int x = 0; x < SCR_W; x++) {
        if (isnan(disp[x])) { prev_y = -1; continue; }
        int li = level_idx(disp[x]);
        int y = y0 + h - 1 - li * (h - 1) / 255;
        for (int j = y + 1; j < y0 + h; j++) pset(x, j, pal_dim[li * 3 / 4]);
        uint16_t edge = pal[li < 150 ? 150 : li];
        if (prev_y >= 0) {
            int a = prev_y < y ? prev_y : y, b = prev_y < y ? y : prev_y;
            for (int j = a; j <= b; j++) pset(x, j, edge);
        }
        pset(x, y, edge);
        prev_y = y;
        if (hold_on && !isnan(hold[x])) {
            int hy = y_of(hold[x], y0, h);
            if (hy < y - 1) pset(x, hy, rgb(150, 160, 190));
        }
    }
    if (peak_f > 0) {
        int px = (int)lround(freq_col(v, peak_f));
        if (px >= 0 && px < SCR_W && !isnan(disp[px])) {
            int ty = y_of(disp[px], y0, h) - 3;
            if (ty < y0 + 4) ty = y0 + 4;
            for (int k = 0; k < 3; k++)
                for (int i = -(2 - k); i <= 2 - k; i++) pset(px + i, ty - 3 + k, accent());
        }
    }
}

static void draw_waterfall(int y0, int h)
{
    for (int r = 0; r < h; r++) {
        const float *row = wfd[(wf_head + r) % WF_MAX];
        uint16_t *dst = &back[(y0 + r) * SCR_W];
        for (int x = 0; x < SCR_W; x++) dst[x] = isnan(row[x]) ? C_BG : pal[level_idx(row[x])];
    }
}

static int cmp_sig(const void *a, const void *b)
{
    const sigent_t *x = a, *y = b;
    return (y->max > x->max) - (y->max < x->max);
}

static void draw_signals(int y0, int h)
{
    double t = now_s();
    char line[80];
    draw_text(3, y0 + 1, "MHz       MAX  NOW HITS  AGO", C_DIM);
    if (nsig == 0) {
        draw_text(3, y0 + 16, "Nothing above the noise yet.", C_TEXT);
        draw_text(3, y0 + 28, "Signals 8 dB over the floor are", C_DIM);
        draw_text(3, y0 + 38, "collected here. R clears the list.", C_DIM);
        return;
    }
    static sigent_t sorted[MAXSIG];
    memcpy(sorted, sigs, sizeof sigs[0] * (size_t)nsig);
    qsort(sorted, (size_t)nsig, sizeof sorted[0], cmp_sig);
    int rows = (h - 11) / 10, dec = freq_decimals(radio_step);
    for (int i = 0; i < nsig && i < rows; i++) {
        const sigent_t *s = &sorted[i];
        double ago = t - s->last;
        char agos[12], nows[8];
        if (ago < 1.5) snprintf(agos, sizeof agos, "now");
        else if (ago < 100) snprintf(agos, sizeof agos, "%.0fs", ago);
        else snprintf(agos, sizeof agos, "%.0fm", ago / 60);
        if (isnan(s->now)) snprintf(nows, sizeof nows, "  -");
        else snprintf(nows, sizeof nows, "%4.0f", s->now);
        snprintf(line, sizeof line, "%-9.*f %4.0f %s %4d %4s %s", dec, s->f, s->max, nows, s->hits, agos,
                 known_label(s->f, radio_step));
        line[45] = 0;
        int y = y0 + 12 + i * 10;
        uint16_t c = ago < 1.5 ? accent() : ago < 30 ? C_TEXT : C_DIM;
        // A small level bar left of the text, coloured like the waterfall.
        fill_rect(0, y, 2, 8, pal[level_idx(s->max)]);
        draw_text(3, y, line, c);
    }
}

static void draw_bands(int y0, int h)
{
    const int bw = 10, x0 = (SCR_W - NBANDS * bw) / 2;
    int lh = h - 10;
    for (int b = 0; b < NBANDS; b++) {
        float v = band_disp[b];
        int x = x0 + b * bw;
        for (int y = y0; y < y0 + lh; y += 2) pset(x + bw / 2, y, rgb(22, 26, 38));
        if (isnan(v)) continue;
        int top = y_of(v, y0, lh);
        for (int y = top; y < y0 + lh; y++) {
            int li = 255 - (y - y0) * 255 / lh;
            fill_rect(x + 1, y, bw - 2, 1, (y - top) < 2 ? pal[li > 80 ? li : 80] : pal[li * 3 / 5]);
        }
        if (hold_on && !isnan(band_hold[b])) fill_rect(x + 1, y_of(band_hold[b], y0, lh), bw - 2, 1, rgb(200, 206, 222));
    }
    static const struct { int b; const char *s; } lab[] = {
        {1, "31"}, {4, "63"}, {7, "125"}, {10, "250"}, {13, "500"}, {16, "1k"}, {19, "2k"},
        {22, "4k"}, {25, "8k"}, {28, "16k"}};
    for (size_t k = 0; k < sizeof lab / sizeof lab[0]; k++) {
        int cx = x0 + lab[k].b * bw + bw / 2;
        draw_text(cx - text_w(lab[k].s) / 2, y0 + lh + 1, lab[k].s, C_DIM);
    }
}

static void draw_header(int have)
{
    fill_rect(0, 0, SCR_W, HDR_H, rgb(12, 14, 22));
    static const char *tabs[NSRC] = {"MIC", "RADIO"};
    int x = 2;
    for (int s = 0; s < NSRC; s++) {
        int w = text_w(tabs[s]) + 8;
        if (s == src) {
            fill_rect(x, 1, w, HDR_H - 2, accent());
            draw_text(x + 4, 2, tabs[s], rgb(12, 14, 22));
        } else {
            draw_text(x + 4, 2, tabs[s], C_DIM);
        }
        x += w + 2;
    }
    char flags[48] = "";
    if (paused) strcat(flags, "FREEZE ");
    else if (src == SRC_RADIO && have && radio_ms > 0) snprintf(flags, sizeof flags, "%.0fms ", radio_ms);
    if (wf_avg_tab[wf_avg_i] > 1) {
        char b[8];
        snprintf(b, sizeof b, "x%d ", wf_avg_tab[wf_avg_i]);
        strcat(flags, b);
    }
    strcat(flags, auto_level ? "AUTO" : "MAN");
    int fx = SCR_W - text_w(flags) - 2;
    draw_text(fx, 2, flags, C_DIM);
    char info[64];
    const view_t *v = cur_view();
    if (src == SRC_MIC && mode[src] == MODE_EXTRA) snprintf(info, sizeof info, "1/3 OCT");
    else if (src == SRC_MIC) snprintf(info, sizeof info, "%s", v->name);
    else if (have) snprintf(info, sizeof info, "%s %s", radio_chip, v->name);
    else snprintf(info, sizeof info, "%s", radio_status == RS_PROBING ? "searching" : !strncmp(radio_msg, "Radio in use", 12) ? "busy" : "no cap");
    int room = (fx - (x + 6) - 6) / ADV;
    if (room < (int)strlen(info)) info[room > 0 ? room : 0] = 0;
    draw_text(x + 6, 2, info, C_TEXT);
}

static void draw_axis(const view_t *v, const double *tk, int nt, double st)
{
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
}

static void draw_message(const char *msg, int y0, int h)
{
    char m[200];
    snprintf(m, sizeof m, "%s", msg);
    int nl = 1;
    for (char *p = m; *p; p++) if (*p == '|') nl++;
    int y = y0 + (h - nl * 12) / 2 - 6;
    char *save, *line = strtok_r(m, "|", &save);
    int first = 1;
    while (line) {
        draw_text((SCR_W - text_w(line)) / 2, y, line, first ? accent() : C_TEXT);
        y += 12;
        first = 0;
        line = strtok_r(NULL, "|", &save);
    }
}

static void render(void)
{
    const view_t *v = cur_view();
    for (int i = 0; i < SCR_W * SCR_H; i++) back[i] = C_BG;
    int radio_live = src == SRC_RADIO && radio_status == RS_RUNNING;
    int have = src == SRC_MIC ? ring_total >= NFFT : radio_live;
    int m = mode[src];

    // Smooth the displayed trace: fast attack, slower release.
    if (!paused) {
        for (int x = 0; x < SCR_W; x++) {
            if (isnan(col[x])) continue;
            disp[x] = isnan(disp[x]) || col[x] > disp[x] ? col[x] : disp[x] + 0.45f * (col[x] - disp[x]);
            if (hold_on && (isnan(hold[x]) || disp[x] > hold[x])) hold[x] = disp[x];
        }
        if (src == SRC_MIC)
            for (int b = 0; b < NBANDS; b++) {
                float n = band_db[b];
                if (isnan(n)) continue;
                band_disp[b] = isnan(band_disp[b]) || n > band_disp[b] ? n : band_disp[b] + 0.25f * (n - band_disp[b]);
                band_hold[b] = isnan(band_hold[b]) || band_disp[b] > band_hold[b] ? band_disp[b] : band_hold[b] - 0.25f;
            }
    }

    double tk[16], st;
    int nt = ticks(v, tk, &st);
    int spec_y = BODY_Y, spec_h = 0, wf_y = 0, wf_h = 0, ext_y = 0, ext_h = 0;
    switch (m) {
    case MODE_SPLIT: spec_h = 52; wf_y = BODY_Y + 52; wf_h = BODY_H - 52; break;
    case MODE_SPEC: spec_h = BODY_H; break;
    case MODE_WF: wf_y = BODY_Y; wf_h = BODY_H; break;
    default:
        if (src == SRC_RADIO) { spec_h = 40; ext_y = BODY_Y + 40; ext_h = BODY_H + AXIS_H - 40; }
        else { ext_y = BODY_Y; ext_h = BODY_H + AXIS_H; }
    }

    if (have) {
        if (wf_h) draw_waterfall(wf_y, wf_h);
        if (spec_h) draw_spectrum(spec_y, spec_h, v, tk, nt);
        if (spec_h && (wf_h || ext_h))
            for (int x = 0; x < SCR_W; x++) pset(x, spec_y + spec_h - 1, rgb(46, 54, 74));
        if (ext_h && src == SRC_RADIO) draw_signals(ext_y, ext_h);
        if (ext_h && src == SRC_MIC) draw_bands(ext_y, ext_h);
    }

    // Cursor and readout.
    char ctxt[64] = "";
    int show_cursor = cursor_timer > 0 && have && !(src == SRC_MIC && m == MODE_EXTRA);
    if (show_cursor) {
        int y1 = m == MODE_EXTRA ? spec_y + spec_h : AXIS_Y;
        for (int y = BODY_Y; y < y1; y += 2) pset(cursor_x, y, 0xFFFF);
        double f = col_freq(v, cursor_x + 0.5);
        char fb2[24];
        fmt_freq(f, src == SRC_MIC ? 1 : radio_step / 4, fb2, sizeof fb2);
        float lv = m == MODE_WF ? wfd[wf_head][cursor_x] : disp[cursor_x];
        if (isnan(lv)) snprintf(ctxt, sizeof ctxt, "%s%s", fb2, src == SRC_MIC ? " Hz" : " MHz");
        else snprintf(ctxt, sizeof ctxt, "%s%s  %.0f %s", fb2, src == SRC_MIC ? " Hz" : " MHz", lv, src == SRC_MIC ? "dB" : "dBm");
    }
    if (have) {
        int ry = BODY_Y + 2;
        if (ctxt[0]) {
            draw_text_halo(3, ry, ctxt, 0xFFFF);
        } else if (src == SRC_MIC && m == MODE_EXTRA) {
            char b[48];
            snprintf(b, sizeof b, "%.0f dBFS(A)", la_total);
            draw_text_halo(3, ry, b, accent());
            draw_text_halo(3, ry + 10, "relative, not calibrated SPL", C_DIM);
        } else if (!(src == SRC_RADIO && m == MODE_EXTRA && !spec_h)) {
            draw_text_halo(3, ry, peak_txt, accent());
            if (peak_note[0] && (spec_h >= 52 || m == MODE_WF)) draw_text_halo(3, ry + 10, peak_note, C_TEXT);
        }
    }

    if (have && m != MODE_EXTRA) draw_axis(v, tk, nt, st);
    draw_header(have);

    if (src == SRC_RADIO && !radio_live) {
        draw_message(radio_msg, BODY_Y, BODY_H);
        const char *note = "Receive only. Attach caps powered off.";
        draw_text((SCR_W - text_w(note)) / 2, AXIS_Y - 14, note, rgb(80, 88, 108));
    } else if (src == SRC_MIC && !have) {
        if (rec_fails >= 3) draw_message("Microphone unavailable.|pw-record keeps failing.|Is PipeWire running?", BODY_Y, BODY_H);
        else draw_message("Starting microphone...", BODY_Y, BODY_H);
    }

    if (toast_timer > 0) {
        int w = text_w(toast) + 12;
        int x = (SCR_W - w) / 2, y = BODY_Y + BODY_H / 2 - 8;
        fill_rect(x, y, w, 16, rgb(20, 24, 36));
        fill_rect(x, y, w, 1, accent());
        draw_text(x + 6, y + 4, toast, 0xFFFF);
    }

    if (show_help || help_timer > 0) {
        static const char *lines[] = {
            "SPECTRUM                         H: close",
            "TAB 1 2   microphone / radio cap",
            "Q E       view or band",
            "V         display: split spec wf extra",
            "arrows    cursor, level (also Z C F X)",
            "I O T     zoom in, out, to the peak",
            "W S       dB range wider, narrower",
            "A         auto level   M colours",
            "B         waterfall speed x1 2 4 8",
            "P R       peak hold, reset hold/list",
            "SPACE     freeze     G screenshot",
            "ESC       quit. Radio is receive only.",
        };
        int n = (int)(sizeof lines / sizeof lines[0]);
        int bw = 300, bh = n * 11 + 8, bx = (SCR_W - bw) / 2, by = HDR_H + 2;
        dim_rect(bx, by, bw, bh);
        for (int k = 0; k < n; k++) draw_text(bx + 8, by + 5 + k * 11, lines[k], k == 0 ? accent() : 0xFFFF);
    }
}

static void present(void)
{
    if (fb_stride_px == SCR_W) memcpy(fb, back, sizeof back);
    else
        for (int y = 0; y < SCR_H; y++) memcpy(fb + y * fb_stride_px, back + y * SCR_W, SCR_W * 2);
}

// --------------------------------------------------------------- settings
static char cfg_path[512];
static int radio_band_pref;

static void cfg_load(void)
{
    const char *home = getenv("HOME");
    if (!home) return;
    snprintf(cfg_path, sizeof cfg_path, "%s/.config/spectrumzero/config", home);
    FILE *f = fopen(cfg_path, "r");
    if (!f) { help_timer = 150; return; } // first start: show the keys once
    char k[64];
    double v;
    while (fscanf(f, " %63[^=]=%lf", k, &v) == 2) {
        if (!strcmp(k, "src")) src = (int)v == SRC_RADIO ? SRC_RADIO : SRC_MIC;
        else if (!strcmp(k, "mic_view")) mic_view = (int)v >= 0 && (int)v < N_MIC_VIEWS ? (int)v : 0;
        else if (!strcmp(k, "radio_band")) radio_band_pref = (int)v;
        else if (!strcmp(k, "mode_mic")) mode[SRC_MIC] = ((int)v % NMODES + NMODES) % NMODES;
        else if (!strcmp(k, "mode_radio")) mode[SRC_RADIO] = ((int)v % NMODES + NMODES) % NMODES;
        else if (!strcmp(k, "hold")) hold_on = v != 0;
        else if (!strcmp(k, "palette")) palette = ((int)v % NPAL + NPAL) % NPAL;
        else if (!strcmp(k, "wf_avg")) wf_avg_i = (int)v & 3;
        else if (!strcmp(k, "range_mic") && v >= 20 && v <= 120) lvl_base[SRC_MIC] = (float)v;
        else if (!strcmp(k, "range_radio") && v >= 20 && v <= 120) lvl_base[SRC_RADIO] = (float)v;
    }
    fclose(f);
}

static void cfg_save(void)
{
    if (!cfg_path[0]) return;
    char dir[512];
    snprintf(dir, sizeof dir, "%s", cfg_path);
    char *slash = strrchr(dir, '/');
    if (slash) *slash = 0;
    char parent[512];
    snprintf(parent, sizeof parent, "%s", dir);
    slash = strrchr(parent, '/');
    if (slash) { *slash = 0; mkdir(parent, 0755); }
    mkdir(dir, 0755);
    pthread_mutex_lock(&R.lock);
    int band = R.band >= 0 && R.kind != RK_NONE ? R.band : radio_band_pref;
    pthread_mutex_unlock(&R.lock);
    FILE *f = fopen(cfg_path, "w");
    if (!f) return;
    fprintf(f, "src=%d\nmic_view=%d\nradio_band=%d\nmode_mic=%d\nmode_radio=%d\nhold=%d\npalette=%d\nwf_avg=%d\n"
               "range_mic=%.0f\nrange_radio=%.0f\n",
            src, mic_view < 0 ? 0 : mic_view, band, mode[SRC_MIC], mode[SRC_RADIO], hold_on, palette, wf_avg_i,
            lvl_base[SRC_MIC], lvl_base[SRC_RADIO]);
    fclose(f);
}

// ------------------------------------------------------------- screenshot
static void screenshot(void)
{
    const char *home = getenv("HOME");
    if (!home) return;
    char dir[512], base[600], path[700];
    snprintf(dir, sizeof dir, "%s/Pictures", home);
    mkdir(dir, 0755);
    snprintf(dir, sizeof dir, "%s/Pictures/spectrumzero", home);
    mkdir(dir, 0755);
    time_t t = time(NULL);
    struct tm tm;
    localtime_r(&t, &tm);
    char stamp[32];
    strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", &tm);
    snprintf(base, sizeof base, "%s/spectrum-%s", dir, stamp);
    snprintf(path, sizeof path, "%s.png", base);
    int ok = png_write_rgb565(path, back, SCR_W, SCR_H) == 0;
    snprintf(path, sizeof path, "%s.csv", base);
    FILE *f = fopen(path, "w");
    if (f) {
        const view_t *v = cur_view();
        fprintf(f, "%s,level_%s,hold_%s\n", src == SRC_MIC ? "freq_hz" : "freq_mhz", src == SRC_MIC ? "dbfs" : "dbm",
                src == SRC_MIC ? "dbfs" : "dbm");
        for (int x = 0; x < SCR_W; x++)
            fprintf(f, "%.6f,%.1f,%.1f\n", col_freq(v, x + 0.5), disp[x], hold[x]);
        fclose(f);
    }
    char msg[64];
    snprintf(msg, sizeof msg, ok ? "Saved spectrum-%s" : "Screenshot failed", stamp);
    say(msg);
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

// Plain Z/C/F/X work as arrows, as the device convention suggests.
static int arrow_of(int code)
{
    switch (code) {
    case KEY_Z: return KEY_LEFT;
    case KEY_C: return KEY_RIGHT;
    case KEY_F: return KEY_UP;
    case KEY_X: return KEY_DOWN;
    }
    return code;
}

static void set_source(int s)
{
    if (s == src) return;
    if (src == SRC_RADIO) radio_stop();
    if (src == SRC_MIC) mic_stop();
    src = s;
    reset_traces();
    paused = 0;
    if (src == SRC_MIC) { ring_total = 0; rec_retry_at = 0; rec_fails = 0; mic_start(); }
    else {
        radio_seen_gen = ~0u;
        radio_status = RS_PROBING;
        snprintf(radio_msg, sizeof radio_msg, "Looking for a radio cap...");
        radio_set_band(radio_band_pref);
        radio_start();
    }
}

static double cursor_or_peak(const view_t *v)
{
    if (cursor_timer > 0) return col_freq(v, cursor_x + 0.5);
    if (peak_f > 0) return peak_f;
    return (v->lo + v->hi) / 2;
}

// Zoom by a factor around a centre frequency (factor < 1 zooms in).
static void zoom(double factor, double centre)
{
    const view_t *v = cur_view();
    if (src == SRC_MIC) {
        double span = v->logx ? 4000 : (v->hi - v->lo) * factor;
        if (span < 200) span = 200;
        if (span >= 24000) { mic_view = 1; reset_traces(); return; }
        double lo = centre - span / 2;
        if (lo < 0) lo = 0;
        if (lo + span > 24000) lo = 24000 - span;
        mic_zoom.lo = lo;
        mic_zoom.hi = lo + span;
        mic_view = -1;
        reset_traces();
    } else if (radio_status == RS_RUNNING) {
        double lo, hi;
        radio_limits(radio_kind, centre, &lo, &hi);
        double span = (v->hi - v->lo) * factor, minspan = radio_kind == RK_SX1262 ? 0.5 : 0.4;
        if (span < minspan) span = minspan;
        if (span > hi - lo) span = hi - lo;
        double f0 = centre - span / 2;
        if (f0 < lo) f0 = lo;
        if (f0 + span > hi) f0 = hi - span;
        radio_set_span(f0, f0 + span);
    }
    cursor_x = SCR_W / 2;
}

static void on_key(int code)
{
    if (code != KEY_H && code != KEY_HELP) help_timer = 0;
    if (show_help && code != KEY_H && code != KEY_HELP && code != KEY_ESC) show_help = 0;
    code = arrow_of(code);
    const view_t *v = cur_view();
    switch (code) {
    case KEY_TAB: set_source((src + 1) % NSRC); break;
    case KEY_1: set_source(SRC_MIC); break;
    case KEY_2: set_source(SRC_RADIO); break;
    case KEY_Q: case KEY_E: {
        int d = code == KEY_E ? 1 : -1;
        if (src == SRC_MIC) {
            mic_view = mic_view < 0 ? 0 : (mic_view + d + N_MIC_VIEWS) % N_MIC_VIEWS;
            reset_traces();
        } else {
            radio_step_band(d);
        }
        break;
    }
    case KEY_V: mode[src] = (mode[src] + 1) % NMODES; break;
    case KEY_I: zoom(0.5, cursor_or_peak(v)); break;
    case KEY_O: zoom(2.0, (v->lo + v->hi) / 2); break;
    case KEY_T:
        if (peak_f > 0) zoom(1.0, peak_f);
        else say("No peak to tune to");
        break;
    case KEY_LEFT: cursor_x = cursor_x > 0 ? cursor_x - 1 : 0; cursor_timer = 150; held_frames = 0; break;
    case KEY_RIGHT: cursor_x = cursor_x < SCR_W - 1 ? cursor_x + 1 : SCR_W - 1; cursor_timer = 150; held_frames = 0; break;
    case KEY_UP: lvl_floor[src] += 5; auto_level = 0; lvl_range[src] = lvl_base[src]; break;
    case KEY_DOWN: lvl_floor[src] -= 5; auto_level = 0; lvl_range[src] = lvl_base[src]; break;
    case KEY_W: case KEY_S: {
        float r = lvl_base[src] + (code == KEY_W ? 10 : -10);
        lvl_base[src] = r < 20 ? 20 : r > 120 ? 120 : r;
        if (!auto_level) lvl_range[src] = lvl_base[src];
        char b[32];
        snprintf(b, sizeof b, "Range %.0f dB", lvl_base[src]);
        say(b);
        break;
    }
    case KEY_A: auto_level = 1; say("Auto level"); break;
    case KEY_M: {
        palette = (palette + 1) % NPAL;
        char b[32];
        snprintf(b, sizeof b, "Colours: %s", pal_name[palette]);
        say(b);
        break;
    }
    case KEY_B: {
        wf_avg_i = (wf_avg_i + 1) & 3;
        char b[40];
        snprintf(b, sizeof b, "Waterfall: max of %d", wf_avg_tab[wf_avg_i]);
        say(b);
        break;
    }
    case KEY_P: hold_on = !hold_on; for (int x = 0; x < SCR_W; x++) hold[x] = NAN; say(hold_on ? "Peak hold on" : "Peak hold off"); break;
    case KEY_R:
        for (int x = 0; x < SCR_W; x++) hold[x] = NAN;
        for (int b = 0; b < NBANDS; b++) band_hold[b] = NAN;
        nsig = 0;
        say("Hold and list cleared");
        break;
    case KEY_SPACE: case KEY_ENTER: paused = !paused; break;
    case KEY_G: screenshot(); break;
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
            held[arrow_of(ev[k].code)] = ev[k].value != 0;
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

int main(int argc, char **argv)
{
    int grab = 0, force_src = -1;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--grab")) grab = 1;
        else if (!strcmp(argv[i], "--radio")) force_src = SRC_RADIO;
        else if (!strcmp(argv[i], "--mic")) force_src = SRC_MIC;
        else if (!strcmp(argv[i], "--sim-radio")) { radio_sim = 1; force_src = SRC_RADIO; }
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
    // Keep what was on screen and put it back on exit, so whatever runs
    // underneath (launcher or another app) is not left with a blank screen.
    for (int y = 0; y < SCR_H; y++) memcpy(saved_fb + y * SCR_W, fb + y * fb_stride_px, SCR_W * 2);

    int kbd = open_keyboard(grab);
    if (kbd < 0) fprintf(stderr, "keyboard not found, running without input\n");

    build_palettes();
    fft_init();
    cfg_load();
    if (force_src >= 0) src = force_src;
    int start = src;
    src = -1;
    reset_traces();
    set_source(start);

    const double dt = 1.0 / 30.0;
    double next = now_s();
    while (running) {
        poll_keys(kbd);
        if (src == SRC_MIC) {
            int got = mic_poll();
            if (rec_fd < 0) mic_start(); // rate-limited restart
            mic_frame(got > 0);
        } else {
            radio_frame();
        }
        render();
        present();
        if (help_timer > 0) help_timer--;
        if (cursor_timer > 0) cursor_timer--;
        if (toast_timer > 0) toast_timer--;

        double t = now_s();
        next += dt;
        if (next > t) {
            struct timespec ts = {0, (long)((next - t) * 1e9)};
            nanosleep(&ts, NULL);
        } else {
            next = t;
        }
    }
    cfg_save();
    mic_stop();
    radio_stop();
    memcpy(back, saved_fb, sizeof back);
    present();
    munmap(fb, fb_len);
    close(fbfd);
    if (kbd >= 0) close(kbd);
    return 0;
}
