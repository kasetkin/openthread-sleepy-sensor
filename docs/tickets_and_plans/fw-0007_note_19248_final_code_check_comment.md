## Check of the final code (c67e414a1c)

After removing the threshold in [c67e414a1c](https://github.com/kasetkin/esp-idf/commit/c67e414a1ce77657b2fdc0ca5e898c82f217eb9f), I rebuilt the reproducer from clean against that commit (ESP-IDF `v6.1-dev-8448-gc67e414a1c`, reproducer [4f5c67c](https://github.com/kasetkin/openthread-sleepy-sensor/tree/4f5c67c/tools/rtc_slow_cal_repro), neither dirty). I ran it once with the option on and once with it off, on the same board and with the same seeded sleep sequence as the overnight run:

| Build | Boot (UTC) | Length | Clock error | Die |
|---|---|---|---|---|
| `CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP=y` | 2026-10-22 08:16:25 | 12.1 min, 684 lines | **+394.9 ppm** | 24.3–30.0 °C (mean 25.4) |
| Option off (stock) | 2026-10-22 08:29:09 | 17.5 min, 923 lines | **+751.7 ppm** | 24.8–30.1 °C (mean 25.5) |

- Both boot logs show `ESP-IDF: v6.1-dev-8448-gc67e414a1c` and `App version: 4f5c67c`. There are no truncated report lines and no resets other than the boot.
- With the option on, the calibration used for each sleep follows the after-wakeup reading of the previous wakeup, as intended.
- The roughly 2× ratio matches the overnight run: +346 ppm against +755 ppm.

These are short sanity runs, not measurements: in 12–17 minutes, a few hundred long sleeps carry the result.

Logs:
- [12min_final_code_option_on.log](https://github.com/user-attachments/files/33814660/12min_final_code_option_on.log)
- [17min_final_code_stock.log](https://github.com/user-attachments/files/33814658/17min_final_code_stock.log)

Each file starts with the download-mode messages of the flash, then the boot. To check the numbers, run `uv run --script clock_drift.py fit <log>` from `tools/rtc_slow_cal_repro`.
