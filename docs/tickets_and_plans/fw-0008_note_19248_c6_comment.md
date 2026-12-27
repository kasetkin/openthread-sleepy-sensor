## Three more ESP32-C6 boards, on the current PR head

**TL;DR:** the fix removes about half of the clock error on all three new boards: 51 %, 52 % and 51 %, against 50 % on the board I used in October. Stock runs +746 to +836 ppm fast, the fix +358 to +410 ppm.

### Setup

Same test as the overnight run above: the same app source ([4f5c67c](https://github.com/kasetkin/openthread-sleepy-sensor/tree/4f5c67c/tools/rtc_slow_cal_repro)), random log-uniform sleeps from 1 ms to 10 s with the same seed, and active windows of 10, 10, 200, 200 ms. Clock error is the rate of `esp_timer` against the host clock over the whole run; positive means the device runs fast.

- **Boards:** three ESP32-C6FH4, revision v0.2, at room temperature.
- **Builds:** the PR head [ad3eb0a3aa](https://github.com/kasetkin/esp-idf/commit/ad3eb0a3aa) with `CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP` off (stock) and on (fix). No other option differs.
- **Runs:** 130 min each, one per board and build, fitted over minutes 10–120. That leaves out the settling after the flash and gives every run the same sleeps.

### Results

| Board | Stock | Fix | Error removed | Die, stock run | Die, fix run |
|---|---|---|---|---|---|
| C6-1 | +789.0 ppm | **+384.1 ppm** | 51 % | 23.8–25.8 °C (mean 24.3) | 23.8–26.1 °C (mean 25.0) |
| C6-2 | +746.1 ppm | **+358.2 ppm** | 52 % | 23.8–26.8 °C (mean 24.9) | 23.8–26.8 °C (mean 24.9) |
| C6-3 | +835.9 ppm | **+409.6 ppm** | 51 % | 24.4–27.4 °C (mean 25.5) | 24.4–27.3 °C (mean 25.6) |
| October board | +729.3 ppm | **+361.3 ppm** | 50 % | 24.0–26.0 °C (mean 24.6) | 22.8–27.0 °C (mean 23.6) |

The October row is the 2 h stock run and the 10 h run posted above, refitted over the same minutes 10–120. They ran on an earlier commit of this PR (5f666735c6), with the threshold set to 0, which is what the PR does now.

None of the new runs had a reset or an overrun of an active window.

### The merge of master did not change the result

The PR head includes a merge of master that came after the version I checked in October, [c67e414a1c](https://github.com/kasetkin/esp-idf/commit/c67e414a1ce77657b2fdc0ca5e898c82f217eb9f). I ran both versions on C6-1:

| ESP-IDF | Stock | Fix |
|---|---|---|
| c67e414a1c | +788.0 ppm | +378.5 ppm |
| ad3eb0a3aa | +789.0 ppm | +384.1 ppm |

The differences, 1.0 and 5.6 ppm, are smaller than the variation within a single run.

### How precise these numbers are

- **The error varies within a run.** Minutes 10–74 and 74–120 of the same run differ by up to 41 ppm in the new runs (C6-2, stock: +736 and +776 ppm), and by 69 ppm in October's stock run (+756 and +687 ppm). It happens with both builds, and I don't know the cause. The fit's own standard error, 0.2 ppm or less, does not include it.
- **Recalculation from the same sleeps agrees.** The app logs a calibration before and after every sleep, so both policies can be recalculated from one run. In each of the eight new runs, the fix comes out 372–468 ppm lower than stock. For the policy that was really running, the recalculated error is 7–23 ppm away from the measured one. In October it was 3–16 ppm.

### Logs

One file per board, with all of its runs:

- c6-1_4_runs.log (both ESP-IDF versions)
- c6-2_2_runs.log
- c6-3_2_runs.log

To check the numbers, run this from `tools/rtc_slow_cal_repro`; add `--replay stock 0` for the recalculated ones:

```
uv run --script clock_drift.py fit <log> --skip 600 --length 7200
```
