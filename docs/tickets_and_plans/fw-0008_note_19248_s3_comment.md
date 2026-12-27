## Two ESP32-S3 boards

**TL;DR:** the fix also works on the ESP32-S3. It lowers the clock error by 340 and 347 ppm on the two boards: from +490 to +150 ppm (69 %) and from +651 to +304 ppm (53 %).

### Setup

Same test, method and PR head ([ad3eb0a3aa](https://github.com/kasetkin/esp-idf/commit/ad3eb0a3aa)) as for the three ESP32-C6 boards above, with an unchanged app source: random sleeps from 1 ms to 10 s with the same seed, active windows of 10, 10, 200, 200 ms, and 130 min per run, fitted over minutes 10–120. Positive means the device clock runs fast.

- **Boards:** two LilyGO T-Beam Supreme, ESP32-S3 revision v0.2, powered with 5 V through VBUS, no battery, at room temperature. The other parts on the board (GPS, LoRa, display) were left as they are.
- **Configuration:** ESP32-S3 defaults, with both cores on, plus the options below. Stock and fix differ only in `CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP`.

<details><summary>sdkconfig.defaults for the ESP32-S3</summary>

```
CONFIG_IDF_TARGET="esp32s3"
CONFIG_PM_ENABLE=y
CONFIG_FREERTOS_USE_TICKLESS_IDLE=y
CONFIG_PM_LIGHT_SLEEP_CALLBACKS=y
CONFIG_RTC_CLK_SRC_INT_RC=y
CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_INTERVAL=1
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_160=y
CONFIG_FREERTOS_HZ=1000
CONFIG_FREERTOS_IDLE_TIME_BEFORE_SLEEP=2
CONFIG_ESP_CONSOLE_UART_DEFAULT=y
CONFIG_ESP_CONSOLE_SECONDARY_NONE=y
```

</details>

### Results

| Board | Stock | Fix | Difference | Error removed | Die, stock run | Die, fix run |
|---|---|---|---|---|---|---|
| S3-1 | +490.0 ppm | **+149.7 ppm** | 340 ppm | 69 % | 25.8–28.8 °C (mean 26.4) | 25.9–28.9 °C (mean 26.7) |
| S3-2 | +650.9 ppm | **+303.6 ppm** | 347 ppm | 53 % | 21.7–24.7 °C (mean 23.0) | 22.7–25.7 °C (mean 23.5) |

None of the runs had an unexpected reset, a missing line or an overrun of an active window.

- **The two boards differ mostly in what is left after the fix.** The fix lowers the error by nearly the same amount on both. I don't know why the rest differs. S3-2 was also about 3 °C cooler, so this is not a clean chip-to-chip comparison.
- **Compared with the ESP32-C6:** there the fix lowered the error by 388–426 ppm, or 51–52 %. The sleeps and active windows are the same, but the chip, the board and the number of cores are not.

### How precise these numbers are

- **The error varies within a run.** Minutes 10–74 and 74–120 of the same run differ by up to 49 ppm (S3-1, stock: +465 and +514 ppm). The fit's own standard error, 0.2 ppm or less, does not include it.
- **Recalculation from the same sleeps agrees.** The app logs a calibration before and after every sleep, so both policies can be recalculated from one run. In each of the four runs, the fix comes out 301–370 ppm lower than stock. For the policy that was really running, the recalculated error is 4–28 ppm away from the measured one.

### Logs

One file per board, with both of its runs:

- s3-1_2_runs.log
- s3-2_2_runs.log

They are checked the same way as the ESP32-C6 logs, from `tools/rtc_slow_cal_repro`; add `--replay stock 0` for the recalculated numbers:

```
uv run --script clock_drift.py fit <log> --skip 600 --length 7200
```
