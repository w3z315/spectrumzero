# Spectrum (spectrumzero)

Spectrum analyser and waterfall for the M5Stack CardputerZero, with three
sources in one app. Plain C, no dependencies beyond `pw-record`; draws straight
into `/dev/fb0` and reads the keyboard via evdev. About 30 fps on the Zero.

- **MIC**: 4096-point FFT of the built-in MEMS mic (48 kHz, left channel) with
  peak frequency and note name. Views: log 30 Hz–24 kHz, linear 0–24 kHz,
  voice 0–4 kHz, bass 0–1 kHz, ultrasonic 15–24 kHz, plus free zoom. The extra
  display mode shows third-octave bands and an A-weighted level (relative
  dBFS, not a calibrated SPL meter).
- **RADIO**: receive-only RSSI sweep with whichever cap is attached, detected
  automatically. LoRa-1262 (SX1262): 868 SRD, 869 mesh, 915 US, 850–930 MHz.
  CC1101: 433 ISM, 868 SRD, 433/868 wide, 915 US, 300–348 MHz; zoom anywhere
  inside 300–348, 387–464 and 779–928 MHz. The extra display mode is a signal
  list: everything 8 dB above the noise with frequency, max/now level, hits,
  last seen and the likely allocation.

## Keys
| Key | Action |
|---|---|
| TAB / 1 / 2 | switch source |
| Q / E | previous / next view or band |
| V | display: split, spectrum, waterfall, extra (signal list / octave bands) |
| arrows or Z C F X | cursor left/right (hold to move faster), level up/down |
| I / O / T | zoom in around the cursor or peak, zoom out, centre on the peak |
| W / S | dB range wider / narrower |
| A | auto level (floor follows the noise, top follows the strongest signal) |
| M | colour map (ember, turbo, mono) |
| B | waterfall speed: each line is the maximum of 1, 2, 4 or 8 frames/sweeps |
| P / R | peak hold on/off, reset hold and signal list |
| SPACE / ENTER | freeze |
| G | save `~/Pictures/spectrumzero/spectrum-<time>.png` and `.csv` |
| H | help |
| ESC | quit |

Settings are kept in `~/.config/spectrumzero/config`.

## Hardware notes
Pins come from M5Stack's own cap apps and pocket-lorascan:
- both caps on `/dev/spidev0.1`, cap power via `/sys/class/leds/ext_5v_out`
  (switched on if needed, restored when leaving the radio page)
- LoRa-1262: BUSY GPIO22, NRST GPIO26, antenna switch PI4IOE5V6408 at I2C1 0x43.
  Detected through that chip's ID register plus an SX1262 register read-back.
  If the NFC app's overlay has taken GPIO22, the app says so.
- CC1101: RF_SW0 GPIO14 (normally UART TXD, restored on exit), RF_SW1 = GDO2,
  26 MHz crystal. Fast hopping with stored calibration values (TI DN505),
  refreshed every 45 s. GPIO26 is POWER_EN and also feeds the LCD bus, so it
  is never touched on this cap.
- Needs the groups `gpio`, `spi`, `i2c` and `audio` (the default user on the
  stock image has them); missing permissions are reported on screen.

The radio is never put into TX. If another radio app (Camillia, MeshTerm,
LoRa Scanner, the M5 cap apps …) is running, the app says so and waits.

## Build
`./build.sh [VERSION]` copies the sources to the device (`ssh cpz`), compiles
natively there and fetches `dist/spectrumzero_<VERSION>_arm64.deb`. Test
without installing: `~/spectrumzero-build/spectrumzero --grab [--mic|--radio]`.
`--sim-radio` feeds the radio page with simulated sweeps to test the UI
without a cap (shown as SIM). `tools/make_icon.py` draws the icon.

## License
GPL-2.0-or-later (see LICENSE). The 8×8 bitmap font in `src/font8.h` is
converted from the `lat0-08` Linux console font (kbd package).
