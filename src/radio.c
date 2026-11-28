// Receive-only RSSI sweeps with the CardputerZero caps.
//
// Wiring (taken from M5Stack's own cap apps and pocket-lorascan):
//   both caps:  SPI0 CE1 = /dev/spidev0.1, cap power over /sys/class/leds/ext_5v_out
//   LoRa-1262:  SX1262 BUSY = GPIO22, NRST = GPIO26, antenna switch on a
//               PI4IOE5V6408 at I2C1 0x43 (P0 high)
//   CC1101:     GDO0 = GPIO15, RF_SW0 = GPIO14, RF_SW1 = CC1101 GDO2,
//               POWER_EN = GPIO26 (already high, also feeds the LCD bus: never touched)
//
// Neither driver ever issues a transmit command.

#define _GNU_SOURCE
#include "radio.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/spi/spidev.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

radio_shared R = {.lock = PTHREAD_MUTEX_INITIALIZER, .band = 0};

int radio_sim;
static pthread_t thr;
static volatile int thr_stop;
static int thr_running;

// Requests from the UI, guarded by R.lock.
static int req_band = -1;
static int req_span;
static double req_f0, req_f1;
static int want_band = 0; // band to start with after detection

static const radio_band sx_bands[] = {
    {"868 SRD", 863.0, 870.0},
    {"869 MESH", 869.0, 870.0},
    {"915 US", 902.0, 928.0},
    {"850-930", 850.0, 930.0},
};
static const radio_band cc_bands[] = {
    {"433 ISM", 433.05, 434.79},
    {"868 SRD", 863.0, 870.0},
    {"433 WIDE", 415.0, 455.0},
    {"868 WIDE", 840.0, 900.0},
    {"915 US", 902.0, 928.0},
    {"315 BAND", 300.0, 348.0},
};

const radio_band *radio_bands(int kind, int *n)
{
    if (kind == RK_SX1262) { *n = (int)(sizeof sx_bands / sizeof sx_bands[0]); return sx_bands; }
    if (kind == RK_CC1101 || kind == RK_SIM) { *n = (int)(sizeof cc_bands / sizeof cc_bands[0]); return cc_bands; }
    *n = 0;
    return NULL;
}

void radio_limits(int kind, double c, double *lo, double *hi)
{
    if (kind == RK_SX1262) { *lo = 850; *hi = 930; return; }
    // CC1101 and the simulator share the three CC1101 sub-bands.
    if (c < 368) { *lo = 300; *hi = 348; }
    else if (c < 620) { *lo = 387; *hi = 464; }
    else { *lo = 779; *hi = 928; }
}

__attribute__((format(printf, 2, 3)))
static void set_msg(int status, const char *fmt, ...)
{
    va_list ap;
    pthread_mutex_lock(&R.lock);
    R.status = status;
    va_start(ap, fmt);
    vsnprintf(R.msg, sizeof R.msg, fmt, ap);
    va_end(ap);
    pthread_mutex_unlock(&R.lock);
}

static void sleep_us(long us)
{
    struct timespec ts = {us / 1000000, (us % 1000000) * 1000};
    nanosleep(&ts, NULL);
}

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

// ------------------------------------------------------------------ GPIO
// Direct register access through /dev/gpiomem (group gpio). Only the pins
// named above are touched, and GPIO14's original function is restored.
static volatile uint32_t *gpio;
static int gpio14_saved_fsel = -1;

static int gpio_open(void)
{
    if (gpio) return 0;
    int fd = open("/dev/gpiomem", O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) return -1;
    void *p = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    int e = errno;
    close(fd);
    if (p == MAP_FAILED) { errno = e; return -1; }
    gpio = p;
    return 0;
}
static int gpio_get_fsel(int pin) { return (int)((gpio[pin / 10] >> ((pin % 10) * 3)) & 7); }
static void gpio_set_fsel(int pin, int f)
{
    int sh = (pin % 10) * 3;
    gpio[pin / 10] = (gpio[pin / 10] & ~(7u << sh)) | ((uint32_t)f << sh);
}
static void gpio_write(int pin, int v) { gpio[v ? 7 : 10] = 1u << pin; }
static int gpio_read(int pin) { return (int)((gpio[13] >> pin) & 1); }

// ------------------------------------------------------------------- SPI
static int spi_fd = -1;
static uint32_t spi_hz = 500000;
static int spi_errors;

static int spi_open(uint32_t hz)
{
    if (spi_fd < 0) spi_fd = open("/dev/spidev0.1", O_RDWR | O_CLOEXEC);
    if (spi_fd < 0) return -1;
    uint8_t mode = SPI_MODE_0, bits = 8;
    ioctl(spi_fd, SPI_IOC_WR_MODE, &mode);
    ioctl(spi_fd, SPI_IOC_WR_BITS_PER_WORD, &bits);
    ioctl(spi_fd, SPI_IOC_WR_MAX_SPEED_HZ, &hz);
    spi_hz = hz;
    return 0;
}

static int spi_xfer(const uint8_t *tx, uint8_t *rx, int n)
{
    struct spi_ioc_transfer t = {0};
    t.tx_buf = (uintptr_t)tx;
    t.rx_buf = (uintptr_t)rx;
    t.len = (uint32_t)n;
    t.speed_hz = spi_hz;
    t.bits_per_word = 8;
    if (ioctl(spi_fd, SPI_IOC_MESSAGE(1), &t) < 0) { spi_errors++; return -1; }
    return 0;
}

static void spi_close(void)
{
    if (spi_fd >= 0) close(spi_fd);
    spi_fd = -1;
}

// ------------------------------------------------------------- cap power
#define EXT5V "/sys/class/leds/ext_5v_out/brightness"
static int ext5v_prev = -1; // 0 if we switched the rail on and must switch it off again

// Returns 0 when the rail is on, else errno of the failed write.
static int ext5v_on(void)
{
    FILE *f = fopen(EXT5V, "r");
    if (!f) return 0; // no such control: assume always powered
    int v = 0;
    if (fscanf(f, "%d", &v) != 1) v = 0;
    fclose(f);
    if (v > 0) return 0;
    int fd = open(EXT5V, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return errno;
    int ok = write(fd, "1\n", 2) == 2;
    int e = errno;
    close(fd);
    if (!ok) return e;
    ext5v_prev = 0;
    sleep_us(250000);
    return 0;
}

static void ext5v_restore(void)
{
    if (ext5v_prev != 0) return;
    int fd = open(EXT5V, O_WRONLY | O_CLOEXEC);
    if (fd >= 0) {
        if (write(fd, "0\n", 2) != 2) { /* nothing else to do */ }
        close(fd);
    }
    ext5v_prev = -1;
}

// PI4IOE5V6408 on the LoRa cap. Returns 1 if it answers with the right
// manufacturer ID (0b101 in bits 7..5); then drives P0 (antenna switch) high.
// Returns -errno if the bus itself cannot be opened.
static int pi4io_power(void)
{
    int fd = open("/dev/i2c-1", O_RDWR | O_CLOEXEC);
    if (fd < 0) return -errno;
    int ok = 0;
    if (ioctl(fd, I2C_SLAVE, 0x43) == 0) {
        uint8_t reg = 0x01, id = 0;
        for (int tries = 0; tries < 3 && !ok; tries++) {
            if (write(fd, &reg, 1) == 1 && read(fd, &id, 1) == 1) ok = (id & 0xE0) == 0xA0;
            else sleep_us(50000);
        }
        if (ok) {
            uint8_t r[3] = {0x05, 0x07, 0x03}, v[3];
            for (int k = 0; k < 3; k++)
                if (write(fd, &r[k], 1) != 1 || read(fd, &v[k], 1) != 1) ok = 0;
            if (ok) {
                uint8_t w[3][2] = {{0x05, (uint8_t)(v[0] | 1)}, {0x07, (uint8_t)(v[1] & 0xFE)},
                                   {0x03, (uint8_t)(v[2] | 1)}};
                for (int k = 0; k < 3; k++)
                    if (write(fd, w[k], 2) != 2) ok = 0;
            }
        }
    }
    close(fd);
    return ok;
}

// Other programs that drive the cap radio. Running alongside them would break both.
// Only the program name and a script name in argv[1] are compared.
static int radio_user(char *out, size_t n)
{
    static const char *names[] = {"camillia", "meshtastic", "meshterm", "meshcore", "meshzero", "cardmesh",
                                  "lorascan", "lora-decoder", "loradecoder", "cap-lora-1262", "cap-cc1101",
                                  "pocketmesh", "quartermaster", "rf-heatmap", "rfheatmap", "subghz",
                                  "zerosub", "ghost-hunter", "ghosthunter", "meshtandem", "plai"};
    DIR *d = opendir("/proc");
    if (!d) return 0;
    struct dirent *e;
    int found = 0;
    pid_t me = getpid();
    while (!found && (e = readdir(d))) {
        if (!isdigit((unsigned char)e->d_name[0]) || atoi(e->d_name) == me) continue;
        char path[300], buf[1024];
        snprintf(path, sizeof path, "/proc/%s/cmdline", e->d_name);
        int fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;
        ssize_t len = read(fd, buf, sizeof buf - 1);
        close(fd);
        if (len <= 0) continue;
        buf[len] = 0;
        const char *args[2] = {buf, NULL};
        size_t l0 = strlen(buf);
        if ((ssize_t)l0 + 1 < len) args[1] = buf + l0 + 1;
        for (int a = 0; a < 2 && !found; a++) {
            if (!args[a] || args[a][0] == '-') continue;
            const char *base = strrchr(args[a], '/');
            base = base ? base + 1 : args[a];
            char low[128];
            size_t k = 0;
            for (; base[k] && k < sizeof low - 1; k++) low[k] = (char)tolower((unsigned char)base[k]);
            low[k] = 0;
            for (size_t i = 0; i < sizeof names / sizeof names[0]; i++)
                if (strncmp(low, names[i], strlen(names[i])) == 0) {
                    snprintf(out, n, "%s", base);
                    found = 1;
                    break;
                }
        }
    }
    closedir(d);
    return found;
}

// ---------------------------------------------------------------- SX1262
#define SX_BUSY 22
#define SX_RESET 26

static int sx_fail; // consecutive BUSY timeouts

static int sx_wait(double ms)
{
    double end = now_ms() + ms;
    while (gpio_read(SX_BUSY)) {
        if (now_ms() > end) { sx_fail++; return -1; }
        sleep_us(100);
    }
    sx_fail = 0;
    return 0;
}

static int sx_cmd(uint8_t op, const uint8_t *p, int n)
{
    if (op == 0x83 || op == 0xD1 || op == 0xD2) return -1; // SetTx / TxContinuousWave / TxInfinitePreamble
    if (sx_wait(100)) return -1;
    uint8_t tx[16] = {op}, rx[16];
    memcpy(tx + 1, p, (size_t)n);
    return spi_xfer(tx, rx, n + 1);
}

static int sx_read(uint8_t op, uint8_t *out, int n)
{
    if (sx_wait(100)) return -1;
    uint8_t tx[8] = {op}, rx[8];
    if (spi_xfer(tx, rx, n + 2)) return -1;
    memcpy(out, rx + 2, (size_t)n);
    return 0;
}

static int sx_write_reg(uint16_t a, const uint8_t *d, int n)
{
    uint8_t p[8] = {(uint8_t)(a >> 8), (uint8_t)a};
    memcpy(p + 2, d, (size_t)n);
    return sx_cmd(0x0D, p, n + 2);
}

static int sx_read_reg(uint16_t a, uint8_t *d, int n)
{
    if (sx_wait(100)) return -1;
    uint8_t tx[8] = {0x1D, (uint8_t)(a >> 8), (uint8_t)a, 0}, rx[8];
    if (spi_xfer(tx, rx, 4 + n)) return -1;
    memcpy(d, rx + 4, (size_t)n);
    return 0;
}

static int sx_freq(double mhz)
{
    uint32_t r = (uint32_t)llround(mhz * 1e6 * 33554432.0 / 32e6);
    uint8_t p[4] = {(uint8_t)(r >> 24), (uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r};
    return sx_cmd(0x86, p, 4);
}

static int sx_open(void)
{
    // A falling NSS edge wakes the chip from sleep: send GetStatus without waiting.
    uint8_t tx[2] = {0xC0, 0}, rx[2];
    spi_xfer(tx, rx, 2);
    sleep_us(2000);
    if (sx_wait(100)) {
        // Only on the LoRa cap is GPIO26 the radio reset; we only get here after
        // the cap's I/O expander answered with the right ID.
        gpio_set_fsel(SX_RESET, 1);
        gpio_write(SX_RESET, 0);
        sleep_us(2000);
        gpio_write(SX_RESET, 1);
        sleep_us(10000);
        if (sx_wait(500)) return -1;
    }
    static const uint8_t stdby_rc[] = {0x00}, tcxo[] = {0x06, 0x00, 0x01, 0x40}, calall[] = {0x7F},
                         clr[] = {0x00, 0x00}, dcdc[] = {0x01}, rfsw[] = {0x01}, stdby_xosc[] = {0x01},
                         lora[] = {0x01};
    if (sx_cmd(0x80, stdby_rc, 1) || sx_cmd(0x97, tcxo, 4) || sx_cmd(0x89, calall, 1)) return -1;
    sleep_us(5000);
    if (sx_wait(500) || sx_cmd(0x07, clr, 2) || sx_cmd(0x96, dcdc, 1) || sx_cmd(0x9D, rfsw, 1) ||
        sx_cmd(0x80, stdby_xosc, 1) || sx_cmd(0x8A, lora, 1))
        return -1;
    // Probe: write the LoRa sync word register and read it back.
    static const uint8_t sw[2] = {0x14, 0x24};
    uint8_t rd[2] = {0};
    if (sx_write_reg(0x0740, sw, 2) || sx_read_reg(0x0740, rd, 2) || memcmp(sw, rd, 2)) return -1;
    static const uint8_t boost[] = {0x96};
    sx_write_reg(0x08AC, boost, 1); // RX boosted gain
    return 0;
}

static long sx_settle_us = 700;

static float sx_band(double f0, double f1, double step_mhz)
{
    static const uint8_t stdby[] = {0x01};
    sx_cmd(0x80, stdby, 1);
    uint8_t img[2] = {(uint8_t)floor(f0 / 4), (uint8_t)(floor(f1 / 4) + 1)};
    sx_cmd(0x98, img, 2);
    sleep_us(5000);
    sx_wait(500);
    // LoRa bandwidth: the narrowest one that still covers a sweep step
    // (narrower than 31.25 kHz settles too slowly for a sweep).
    static const struct { float khz; uint8_t code; long settle; } bw[] = {
        {31.25f, 0x02, 1500}, {41.7f, 0x0A, 1200}, {62.5f, 0x03, 1000},
        {125.0f, 0x04, 700}, {250.0f, 0x05, 600}, {500.0f, 0x06, 500}};
    int k = 0;
    while (k < 5 && bw[k].khz < step_mhz * 1000) k++;
    uint8_t mod[4] = {7, bw[k].code, 0x01, 0x00};
    sx_cmd(0x8B, mod, 4);
    sx_settle_us = bw[k].settle;
    return bw[k].khz;
}

static float sx_measure(double mhz)
{
    static const uint8_t stdby[] = {0x01}, rxc[] = {0xFF, 0xFF, 0xFF};
    sx_cmd(0x80, stdby, 1);
    sx_freq(mhz);
    sx_cmd(0x82, rxc, 3);
    sleep_us(sx_settle_us);
    float best = NAN;
    for (int k = 0; k < 3; k++) {
        uint8_t v;
        if (sx_read(0x15, &v, 1) == 0 && (isnan(best) || -v / 2.0f > best)) best = -v / 2.0f;
        sleep_us(200);
    }
    return best;
}

static void sx_close(void)
{
    static const uint8_t cold[] = {0x00};
    sx_cmd(0x84, cold, 1); // SetSleep
}

// ---------------------------------------------------------------- CC1101
#define CC_RFSW0 14
#define CC_XTAL 26e6

static uint8_t cc_strobe(uint8_t s)
{
    uint8_t tx[1] = {s}, rx[1] = {0};
    if (s == 0x35) return 0; // STX: never
    spi_xfer(tx, rx, 1);
    return rx[0];
}
static void cc_write(uint8_t a, uint8_t v)
{
    uint8_t tx[2] = {a, v}, rx[2];
    spi_xfer(tx, rx, 2);
}
static void cc_write_burst(uint8_t a, const uint8_t *d, int n)
{
    uint8_t tx[8] = {(uint8_t)(a | 0x40)}, rx[8];
    memcpy(tx + 1, d, (size_t)n);
    spi_xfer(tx, rx, n + 1);
}
static uint8_t cc_status(uint8_t a) // status registers 0x30..0x3D need the burst bit
{
    uint8_t tx[2] = {(uint8_t)(a | 0xC0), 0}, rx[2] = {0};
    spi_xfer(tx, rx, 2);
    return rx[1];
}
static void cc_read_burst(uint8_t a, uint8_t *d, int n)
{
    uint8_t tx[8] = {(uint8_t)(a | 0xC0)}, rx[8] = {0};
    spi_xfer(tx, rx, n + 1);
    memcpy(d, rx + 1, (size_t)n);
}

static uint8_t cc_version;

static int cc_open(void)
{
    // After SPWD the chip needs a CS edge and time for the crystal before SRES.
    cc_strobe(0x36);
    sleep_us(1000);
    cc_strobe(0x30); // SRES
    sleep_us(2000);
    uint8_t part = cc_status(0x30), ver = cc_status(0x31);
    if (part != 0x00 || ver == 0x00 || ver == 0xFF) return -1;
    cc_version = ver;
    static const uint8_t cfg[][2] = {
        {0x01, 0x2E}, {0x02, 0x2E},             // GDO1/GDO0 hi-Z
        {0x03, 0x47}, {0x07, 0x04}, {0x08, 0x32}, // async serial mode, no packet handling
        {0x0B, 0x06}, {0x0C, 0x00},             // IF 152 kHz
        {0x11, 0x93}, {0x12, 0x30}, {0x13, 0x22}, {0x14, 0xF8}, // OOK, no sync word
        {0x15, 0x15}, {0x16, 0x07}, {0x17, 0x30}, {0x18, 0x08}, // MCSM0: no auto calibration
        {0x19, 0x16}, {0x1A, 0x6C}, {0x1B, 0x43}, {0x1C, 0x40}, {0x1D, 0x91},
        {0x21, 0x56}, {0x22, 0x10},
        {0x23, 0xE9}, {0x24, 0x2A}, {0x25, 0x00}, {0x26, 0x1F},
        {0x2E, 0x0B},                           // TEST0: VCO selection calibration on
    };
    for (size_t k = 0; k < sizeof cfg / sizeof cfg[0]; k++) cc_write(cfg[k][0], cfg[k][1]);
    if (gpio14_saved_fsel < 0) gpio14_saved_fsel = gpio_get_fsel(CC_RFSW0);
    gpio_set_fsel(CC_RFSW0, 1); // output
    return 0;
}

static uint8_t cc_cal[RADIO_PTS][3];
static int cc_cal_ok;
static double cc_cal_time;
static long cc_settle_us = 400;

static float cc_band(double f0, double f1, double step_mhz)
{
    cc_strobe(0x36); // SIDLE
    // Front-end switch: RF_SW0 on GPIO14, RF_SW1 on GDO2 (0x2F = low, 0x6F = high).
    double c = (f0 + f1) / 2;
    int sw0 = c < 368 ? 0 : 1, sw1 = (c < 368 || c > 620) ? 1 : 0;
    gpio_write(CC_RFSW0, sw0);
    cc_write(0x00, sw1 ? 0x6F : 0x2F);
    // Narrowest channel filter that still covers one sweep step.
    static const struct { int khz; uint8_t em; } bw[] = {
        {58, 0xF0}, {68, 0xE0}, {81, 0xD0}, {102, 0xC0}, {116, 0xB0}, {135, 0xA0}, {162, 0x90},
        {203, 0x80}, {232, 0x70}, {270, 0x60}, {325, 0x50}, {406, 0x40}, {464, 0x30}, {541, 0x20},
        {650, 0x10}, {812, 0x00}};
    int k = 0;
    while (k < 15 && bw[k].khz < step_mhz * 1000) k++;
    cc_write(0x10, (uint8_t)(bw[k].em | 0x07));
    // Recommended TEST2/TEST1 depend on the filter bandwidth.
    cc_write(0x2C, bw[k].khz > 325 ? 0x88 : 0x81);
    cc_write(0x2D, bw[k].khz > 325 ? 0x31 : 0x35);
    // RSSI needs longer to settle behind a narrow filter.
    cc_settle_us = 200 + 18000 / bw[k].khz;
    cc_cal_ok = 0;
    return (float)bw[k].khz;
}

static void cc_set_freq(double mhz)
{
    uint32_t r = (uint32_t)llround(mhz * 1e6 * 65536.0 / CC_XTAL);
    uint8_t f[3] = {(uint8_t)(r >> 16), (uint8_t)(r >> 8), (uint8_t)r};
    cc_write_burst(0x0D, f, 3);
}

static float cc_rssi(void)
{
    int v = cc_status(0x34);
    return (v >= 128 ? (v - 256) / 2.0f : v / 2.0f) - 74.0f;
}

static int cc_not_rx; // points where the chip did not reach RX

// Fast hopping as in TI DN505: calibrate every point once, then reuse the
// stored FSCAL3..1 values so each later hop only needs the PLL to settle.
// The table is refreshed every 45 s against temperature drift.
static float cc_measure(int i, double mhz)
{
    cc_strobe(0x36);
    cc_set_freq(mhz);
    if (!cc_cal_ok) {
        cc_strobe(0x33); // SCAL
        double end = now_ms() + 3;
        while ((cc_status(0x35) & 0x1F) != 0x01 && now_ms() < end) sleep_us(100);
        cc_read_burst(0x23, cc_cal[i], 3);
    } else {
        cc_write_burst(0x23, cc_cal[i], 3);
    }
    cc_strobe(0x34); // SRX
    sleep_us(cc_settle_us);
    if ((cc_status(0x35) & 0x1F) != 0x0D) cc_not_rx++;
    float best = -200;
    for (int k = 0; k < 3; k++) {
        float v = cc_rssi();
        if (v > best) best = v;
        sleep_us(120);
    }
    return best;
}

static void cc_close(void)
{
    cc_strobe(0x36);
    cc_strobe(0x39); // SPWD
    if (gpio14_saved_fsel >= 0) {
        gpio_set_fsel(CC_RFSW0, gpio14_saved_fsel);
        gpio14_saved_fsel = -1;
    }
}

// ------------------------------------------------------------- simulator
static uint32_t sim_rng = 12345;
static float sim_noise(void)
{
    sim_rng = sim_rng * 1664525u + 1013904223u;
    return ((sim_rng >> 8) & 0xFFFF) / 65536.0f;
}

static float sim_measure(double f, double bw_mhz)
{
    double t = now_ms() / 1000.0;
    float v = -106 + 4 * sim_noise();
    static const struct { double f, dbm, period, duty; } tx[] = {
        {433.92, -48, 7.0, 0.12}, {434.42, -71, 3.0, 0.5}, {433.35, -88, 20, 1.0},
        {868.30, -62, 5.0, 0.15}, {869.525, -77, 11.0, 0.08}, {868.95, -84, 9.0, 0.2}, {865.70, -93, 1, 1.0}};
    for (size_t k = 0; k < sizeof tx / sizeof tx[0]; k++) {
        double d = fabs(f - tx[k].f) / fmax(bw_mhz, 0.02);
        if (d > 3 || fmod(t + k * 1.7, tx[k].period) > tx[k].period * tx[k].duty) continue;
        float p = (float)(tx[k].dbm - 12 * d * d) + 2 * sim_noise();
        if (p > v) v = p;
    }
    sleep_us(1500);
    return v;
}

// ---------------------------------------------------------------- thread
static void close_radio(int kind)
{
    if (kind == RK_SIM) return;
    if (kind == RK_SX1262) sx_close();
    else if (kind == RK_CC1101) cc_close();
    spi_close();
}

static const char *access_hint(int e)
{
    return (e == EACCES || e == EPERM) ? "no permission" : strerror(e);
}

static int probe(void)
{
    if (radio_sim) return RK_SIM;
    char who[64];
    if (radio_user(who, sizeof who)) {
        set_msg(RS_ERROR, "Radio in use by %s.|Close it to use the cap here.", who);
        return RK_NONE;
    }
    if (gpio_open()) {
        set_msg(RS_ERROR, "Cannot open /dev/gpiomem:|%s (group gpio).", access_hint(errno));
        return RK_NONE;
    }
    int e = ext5v_on();
    if (e) {
        set_msg(RS_ERROR, "Cannot switch on cap power:|%s. Enable 5V under|Settings > ExtPort.", access_hint(e));
        return RK_NONE;
    }
    int pi = pi4io_power();
    if (pi < 0) {
        set_msg(RS_ERROR, "Cannot open /dev/i2c-1:|%s (group i2c).", access_hint(-pi));
        return RK_NONE;
    }
    if (spi_open(pi ? 1000000 : 500000)) {
        set_msg(RS_ERROR, "Cannot open /dev/spidev0.1:|%s (group spi).", access_hint(errno));
        return RK_NONE;
    }
    if (pi == 1) {
        // The NFC app's overlay turns GPIO22 (SX1262 BUSY) into a chip select.
        if (gpio_get_fsel(SX_BUSY) != 0) {
            spi_close();
            set_msg(RS_ERROR, "LoRa cap found, but GPIO22 is|taken by the NFC overlay.|Reboot to free it.");
            return RK_NONE;
        }
        if (sx_open() == 0) return RK_SX1262;
        spi_close();
        set_msg(RS_ERROR, "LoRa cap found, but the SX1262|does not answer. Power-cycle|the device.");
        return RK_NONE;
    }
    spi_open(500000);
    if (cc_open() == 0) return RK_CC1101;
    spi_close();
    set_msg(RS_ERROR, "No radio cap found.|Power off, attach the LoRa-1262|or CC1101 cap, power on.");
    return RK_NONE;
}

static void publish_axis(int kind, int band, double f0, double f1, float bw)
{
    pthread_mutex_lock(&R.lock);
    R.kind = kind;
    R.band = band;
    R.f0 = f0;
    R.f1 = f1;
    R.bw_khz = bw;
    for (int i = 0; i < RADIO_PTS; i++) R.live[i] = R.last[i] = NAN;
    R.gen++;
    R.status = RS_RUNNING;
    snprintf(R.msg, sizeof R.msg, "%s", kind == RK_SX1262 ? "LoRa-1262" : kind == RK_SIM ? "SIM" : "CC1101");
    pthread_mutex_unlock(&R.lock);
}

static void *radio_main(void *arg)
{
    (void)arg;
    int kind = RK_NONE, band = 0, pos = 0, need_axis = 1;
    double f0 = 0, f1 = 0, step = 0, t_sweep = 0;
    while (!thr_stop) {
        if (kind == RK_NONE) {
            set_msg(RS_PROBING, "Looking for a radio cap...");
            kind = probe();
            if (kind == RK_NONE) {
                for (int k = 0; k < 30 && !thr_stop; k++) sleep_us(100000);
                continue;
            }
            int nb;
            radio_bands(kind, &nb);
            pthread_mutex_lock(&R.lock);
            band = want_band >= 0 && want_band < nb ? want_band : 0;
            req_band = -1;
            req_span = 0;
            pthread_mutex_unlock(&R.lock);
            need_axis = 1;
            spi_errors = sx_fail = cc_not_rx = 0;
        }
        int nb;
        const radio_band *bands = radio_bands(kind, &nb);
        pthread_mutex_lock(&R.lock);
        if (req_band >= 0) { band = req_band % nb; req_band = -1; req_span = 0; need_axis = 1; }
        if (req_span) {
            double lo, hi;
            radio_limits(kind, (req_f0 + req_f1) / 2, &lo, &hi);
            f0 = fmax(req_f0, lo);
            f1 = fmin(req_f1, hi);
            band = -1;
            req_span = 0;
            need_axis = 2;
        }
        pthread_mutex_unlock(&R.lock);
        if (need_axis) {
            if (need_axis == 1) { f0 = bands[band].f0; f1 = bands[band].f1; }
            step = (f1 - f0) / RADIO_PTS;
            float bw = kind == RK_SX1262 ? sx_band(f0, f1, step)
                       : kind == RK_SIM   ? (float)fmax(58, step * 1000)
                                          : cc_band(f0, f1, step);
            publish_axis(kind, band, f0, f1, bw);
            if (band >= 0) want_band = band;
            pos = 0;
            need_axis = 0;
            t_sweep = now_ms();
            cc_cal_time = t_sweep;
        }
        // A handful of points per round keeps band changes responsive.
        for (int k = 0; k < 8 && pos < RADIO_PTS; k++, pos++) {
            double f = f0 + (pos + 0.5) * step;
            float v = kind == RK_SX1262 ? sx_measure(f)
                      : kind == RK_SIM   ? sim_measure(f, R.bw_khz / 1000.0)
                                         : cc_measure(pos, f);
            pthread_mutex_lock(&R.lock);
            R.live[pos] = v;
            pthread_mutex_unlock(&R.lock);
        }
        if (pos >= RADIO_PTS) {
            double t = now_ms();
            pthread_mutex_lock(&R.lock);
            memcpy(R.last, R.live, sizeof R.last);
            R.seq++;
            R.sweep_ms = (float)(t - t_sweep);
            pthread_mutex_unlock(&R.lock);
            pos = 0;
            t_sweep = t;
            if (kind == RK_CC1101) {
                cc_cal_ok = 1;
                if (t - cc_cal_time > 45000) { cc_cal_ok = 0; cc_cal_time = t; }
            }
            // Lost the radio? Re-detect instead of drawing a flat line forever.
            int lost = spi_errors > 20 || (kind == RK_SX1262 && sx_fail > 10) ||
                       (kind == RK_CC1101 && (cc_not_rx > RADIO_PTS / 2 || cc_status(0x31) != cc_version));
            spi_errors = cc_not_rx = 0;
            if (lost) {
                close_radio(kind);
                kind = RK_NONE;
            }
        }
    }
    close_radio(kind);
    if (kind != RK_SIM) ext5v_restore();
    pthread_mutex_lock(&R.lock);
    R.kind = RK_NONE;
    R.status = RS_OFF;
    pthread_mutex_unlock(&R.lock);
    return NULL;
}

void radio_start(void)
{
    if (thr_running) return;
    thr_stop = 0;
    if (pthread_create(&thr, NULL, radio_main, NULL) == 0) thr_running = 1;
}

void radio_stop(void)
{
    if (!thr_running) return;
    thr_stop = 1;
    pthread_join(thr, NULL);
    thr_running = 0;
}

void radio_set_band(int band)
{
    pthread_mutex_lock(&R.lock);
    want_band = band;
    req_band = band;
    pthread_mutex_unlock(&R.lock);
}

void radio_step_band(int delta)
{
    pthread_mutex_lock(&R.lock);
    int n;
    radio_bands(R.kind, &n);
    if (n > 0) {
        int base = req_band >= 0 ? req_band : R.band >= 0 ? R.band : want_band;
        req_band = ((base + delta) % n + n) % n;
    }
    pthread_mutex_unlock(&R.lock);
}

void radio_set_span(double f0, double f1)
{
    pthread_mutex_lock(&R.lock);
    req_f0 = f0;
    req_f1 = f1;
    req_span = 1;
    pthread_mutex_unlock(&R.lock);
}
