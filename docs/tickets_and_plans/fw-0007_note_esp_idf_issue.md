# Draft: espressif/esp-idf issue (Runtime bug form)

Paste each section below into the matching field of
https://github.com/espressif/esp-idf/issues/new?template=02_runtime_bug.yml
Numbers marked (*) are from runs still in progress; update before filing.

---

## Title

Light sleep: RTC_SLOW is calibrated at sleep entry on a warm chip, so esp_timer runs 300–800 ppm fast (ESP32-C6)

## Answers checklist

- [x] I have read the documentation and the issue is not addressed there.
- [x] I have updated my IDF branch to the latest version and checked that the issue is present there.
- [x] I have searched the issue tracker for a similar issue and not found a similar issue.

## IDF version

master @ ab95e70748 (v6.1-dev-8440-gab95e70748). Also present in v6.0.2; `sleep_low_power_clock_calibration()` is identical on release/v6.0 and release/v6.1.

## Espressif SoC revision

ESP32-C6FH4 (QFN32) (revision v0.2)

## Operating System used

Linux

## How did you build your project?

Command line with idf.py

## Development Kit

Seeed Studio XIAO ESP32C6

## Power Supply used

USB

## What is the expected behavior?

With automatic light sleep and the internal RC oscillator as RTC_SLOW (`CONFIG_RTC_CLK_SRC_INT_RC`), esp_timer and the RTC time should keep time within the RC calibration accuracy (tens of ppm), independent of how long the chip is active between sleeps.

## What is the actual behavior?

esp_timer runs **300–800 ppm fast**, and the error grows with the active time before each sleep and with the sleep length.

Cause: `sleep_low_power_clock_calibration()` (components/esp_hw_support/sleep_modes.c) calibrates RTC_SLOW on the way *into* light sleep, while the chip is still warm from the active period. The RC oscillator has a strong negative temperature coefficient (we measured about **−1540 ppm/°C** on-die on ESP32-C6), so it speeds up as the chip cools down during the sleep. The sleep is then converted to time with a period that is too long.

Measured with a minimal reproducer (below) against the host clock, on stock master. Each run alternates 30-min windows of stock ESP-IDF and of the proposed fix (calibrating right after wakeup instead), emulated in the app:

| Sleep / active per cycle | Stock ESP-IDF | Calibration after wakeup | Data |
|---|---|---|---|
| 1 s / 50 ms | **+349 ppm** (+294…+385) | **+11 ppm** (+1…+29) | 15 h, 15 + 15 windows |
| 1 s / 200 ms | **+504 ppm** (+416…+538) | **−103 ppm** (−95…−121) | 4.5 h, 5 + 4 windows |
| 5 s / 200 ms | **+774 ppm** (*) | **+13 ppm** (*) | (*) in progress |

- The error grows with the active time (50 → 200 ms) and with the sleep length (1 → 5 s): in a long sleep the chip cools down completely, so the whole sleep runs on a faster oscillator than the one measured at entry. Real sleepy devices (seconds to minutes per sleep) get the full error.
- Die temperature covered: 21–39 °C. The calibration-after-wakeup result stays within ±30 ppm except for very short sleeps after long active periods (1 s / 200 ms), where the chip has not cooled down completely by the time of the wakeup reading and the clock runs about 100 ppm slow instead.

In our application (an OpenThread sleepy device) this error broke CSL: the receive windows drifted out of the parent's expected timing.

## Steps to reproduce

1. Build the reproducer (an ESP-IDF app plus a host script, Apache-2.0):
   https://github.com/kasetkin/openthread-sleepy-sensor/tree/feat/rtc-cal-repro/tools/rtc_slow_cal_repro
   It enables automatic light sleep (`esp_pm_configure`, tickless idle, RTC_SLOW = internal RC, CPU fixed at 160 MHz), wakes every `REPRO_WAKE_PERIOD_MS`, busy-loops `REPRO_BUSY_MS` to warm the chip, and prints `esp_timer_get_time()` over UART0.
2. Flash, connect a USB-UART adapter to UART0 TX (USB-Serial-JTAG drops out in light sleep), and capture with host timestamps:
   `./clock_drift.py log /dev/ttyUSB0 -o rtc_cal.log`
3. After an hour or more: `./clock_drift.py fit rtc_cal.log`. Positive ppm means the device clock runs fast.

The app can alternate stock ESP-IDF and an in-app emulation of calibration after wakeup (a `--wrap` of `rtc_clk_cal()` plus a light-sleep exit callback) every 30 min, so both modes run on the same board, at the same temperature, against the same reference.

## Debug Logs

```
REPRO idf=v6.1-dev-8440-gab95e70748 wake_ms=1000 busy_ms=50 report_every=10 switch_s=1800
CLK n=10 t_us=10639443 mode=stock cal=3618898 die_cold=27.12 die_warm=27.94
...
$ ./clock_drift.py fit rtc_cal.log      (1 s / 50 ms, first windows of 15 h)
mode     start (UTC host)    min lines       ppm    ±SE rms ms   cal kHz  die C warm-up
stock         10-14 13:21   29.8   170    +334.5    0.6   4.13   145.417  25.22   +0.27
fix-emul      10-14 13:51   29.8   170     +22.2    0.7   4.51   145.458  25.63   +0.31
stock         10-14 14:21   29.8   170    +368.2    1.0   6.54   145.384  26.00   +0.01
fix-emul      10-14 14:51   29.8   170     +12.8    0.7   4.56   145.394  26.00   +0.02
...
stock     15 segments,   447.2 min, duration-weighted   +348.7 ppm
fix-emul  15 segments,   446.6 min, duration-weighted    +11.3 ppm
```

## More Information

**Proposed fix** (happy to open a PR): calibrate RTC_SLOW in `esp_light_sleep_start()` right after waking up from a light sleep of at least 50 ms, and let the next sleep entry use that value instead of measuring the warm chip. Behind a new `CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP` (default n). The number and length of calibrations stay the same (one 10-cycle calibration per sleep, following `CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_INTERVAL`); the calibration only moves from sleep entry to wakeup. Deep sleep, XTAL32K and the ESP32-S2 cycling calibration are not affected. About 30 lines:
https://github.com/kasetkin/esp-idf/tree/fix/rtc-slow-cal-after-wakeup

Notes:
- Tested on ESP32-C6 only. Other chips that calibrate the internal RC at sleep entry probably behave the same way.
- RC_FAST (`fast_clk_cal_period`) is calibrated at sleep entry too and may have the same bias; we did not measure it.
- We considered weighting the entry and wakeup calibrations by sleep length to also cover very short sleeps after long active periods, but kept the first version simple.
