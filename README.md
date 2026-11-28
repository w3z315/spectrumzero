# Spectrum (spectrumzero)

Spectrum analyser and waterfall for the M5Stack CardputerZero. Plain C, no
dependencies beyond `pw-record`; draws straight into `/dev/fb0` and reads the
keyboard via evdev.

Sources (TAB or 1/2):
- **MIC**: 4096-point FFT of the built-in MEMS mic (48 kHz, left channel) with
  peak frequency and note name. Views: log 30 Hz–24 kHz, linear 0–24 kHz,
  voice 0–4 kHz, bass 0–1 kHz, ultrasonic 15–24 kHz.
- **RADIO**: receive-only RSSI sweep with whichever cap is attached, detected
  automatically. LoRa-1262 (SX1262): 868 SRD, 869 mesh, 915 US, 850–930 MHz.
  CC1101: 433 ISM, 868 SRD, 433/868 wide, 300–348 MHz, 779–928 MHz. The
  strongest signal is named from a small table of EU allocations.

## Keys
| Key | Action |
|---|---|
| TAB / 1 / 2 | switch source |
| Q / E | previous / next view or band |
| left / right | cursor (hold to move faster) |
| up / down | shift level, A = auto level |
| P / R | peak hold on/off, reset |
| SPACE / ENTER | freeze |
| H | help |
| ESC | quit |

## Hardware notes
Pins come from M5Stack's own cap apps and pocket-lorascan:
- both caps on `/dev/spidev0.1`, cap power via `/sys/class/leds/ext_5v_out`
  (switched on if needed and restored on exit)
- LoRa-1262: BUSY GPIO22, NRST GPIO26, antenna switch PI4IOE5V6408 at I2C1 0x43.
  Detected through that I2C chip plus a register write/read-back.
- CC1101: RF_SW0 GPIO14 (normally UART TXD, restored on exit), RF_SW1 = GDO2,
  26 MHz crystal. Fast hopping with stored calibration values (TI DN505).
  GPIO26 is POWER_EN and also feeds the LCD bus, so it is never touched.

The radio is never put into TX. If another radio app (Camillia, MeshTerm,
LoRa Scanner, the M5 cap apps …) is running, the app says so and waits.

## Build
`./build.sh [VERSION]` copies the sources to the device (`ssh cpz`), compiles
natively there and fetches `dist/spectrumzero_<VERSION>_arm64.deb`. Test
without installing: `~/spectrumzero-build/spectrumzero --grab [--radio]`.
`tools/make_icon.py` draws the launcher icon.
