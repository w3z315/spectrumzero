// Receive-only RSSI sweeps with the CardputerZero caps (LoRa-1262 or CC1101).
#pragma once
#include <pthread.h>

#define RADIO_PTS 160

enum { RK_NONE, RK_SX1262, RK_CC1101, RK_SIM };
enum { RS_OFF, RS_PROBING, RS_RUNNING, RS_ERROR };

typedef struct {
    const char *name;
    double f0, f1; // MHz
} radio_band;

typedef struct {
    pthread_mutex_t lock;
    int kind;            // RK_*
    int status;          // RS_*
    char msg[200];       // status text, lines separated by '|'
    int band;            // index into radio_bands(kind), -1 for a zoomed span
    double f0, f1;       // MHz of the current sweep
    float bw_khz;        // receiver filter bandwidth
    float live[RADIO_PTS]; // dBm, the sweep in progress overwrites in place
    float last[RADIO_PTS]; // last complete sweep
    unsigned seq;        // number of complete sweeps
    unsigned gen;        // changes whenever the frequency axis changes
    float sweep_ms;
} radio_shared;

extern radio_shared R;

// Simulated CC1101-like radio for UI tests without a cap (--sim-radio).
extern int radio_sim;
void radio_start(void);
void radio_stop(void);
void radio_set_band(int band);
void radio_step_band(int delta);
// Sweep an arbitrary span; it is clamped to what the detected chip can tune.
void radio_set_span(double f0, double f1);
const radio_band *radio_bands(int kind, int *n);
// Tunable range around a centre frequency for the chip (CC1101 has three sub-bands).
void radio_limits(int kind, double centre, double *lo, double *hi);
