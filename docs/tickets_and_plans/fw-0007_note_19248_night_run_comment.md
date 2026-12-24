## Overnight run: calibration after wakeup vs stock, and why the threshold was removed

**TL;DR:** calibrating RTC_SLOW after wakeup removes most of the clock error of long light sleeps, which is where the error matters. On an ESP32-C6 over 10 hours, a 1–10 s sleep that follows another long sleep is off by **+137 ppm instead of +645 ppm** (5× less, 1.4 ms error instead of 6.5 ms). Over all sleeps the error drops from +755 to +346 ppm if we account short sleep. A minimum-sleep threshold (calibrate at entry after short sleeps) made it worse for every value and every work pattern I tried, so I removed it from the PR in [c67e414a1c](https://github.com/kasetkin/esp-idf/commit/c67e414a1ce77657b2fdc0ca5e898c82f217eb9f).

### Setup

Random log-uniform sleeps from 1 ms to 10 s (fixed seed). After each wakeup there is an active window that cycles 10, 10, 200, 200 ms. Each wakeup prints one UART line, and the host stamps it with `CLOCK_MONOTONIC` as the time reference.

### Result per policy, same 619 min of sleeps (31,621 lines)

| Policy | Clock error |
|---|---|
| **Calibrate after wakeup (this PR)** | **+346 ppm** |
| Threshold 10 ms | +395 ppm |
| Threshold 50 ms | +464 ppm |
| Threshold 100 ms | +496 ppm |
| Threshold 1000 ms | +614 ppm |
| Stock (calibrate at entry) | +755 ppm |

### Error per sleep: previous sleep × own sleep

The previous sleep decides how cold the after-wakeup reading is. Cells are ppm of sleep time ±SE.

**Own sleep 1–10 s** (90 % of the sleep time):

| Previous sleep | Sleeps | After wakeup (this PR) | Stock |
|---|---|---|---|
| 1–10 ms | 576 | +884 ±38 | +1090 ±38 |
| 10–100 ms | 1003 | +741 ±29 | +1104 ±29 |
| 0.1–1 s | 1927 | +389 ±23 | +831 ±23 |
| 1–10 s | 1964 | +137 ±20 | +645 ±21 |

**Own sleep 0.1–1 s** (9 % of the sleep time):

| Previous sleep | Sleeps | After wakeup (this PR) | Stock |
|---|---|---|---|
| 1–10 ms | 636 | +116 ±282 | +360 ±282 |
| 10–100 ms | 959 | +231 ±239 | +561 ±240 |
| 0.1–1 s | 1946 | −121 ±164 | +326 ±164 |
| 1–10 s | 1938 | −113 ±158 | +362 ±158 |

- **After wakeup wins in every cell**, and by more the longer the previous sleep was: the after-wakeup reading is then colder.
- **Most of the remaining error is in long sleeps right after a short one** (+741…+884 ppm). There the after-wakeup reading is still warm from the active window before the short sleep.
- **The 0.1–1 s cells are noisy.** The values are measured against host timestamps, which carry stamp noise of about 1 ms per line: ±160…280 ppm per cell for these sleeps. Both columns of a row share the same sleeps and timestamps, so the difference between them is much more precise (±15…26 ppm).
- **Cells exclude sleeps next to a known stamp artifact.** A line printed in a 10 ms active window followed by a sleep under 100 ms can reach the host a few ms late, so sleeps bounded by such a line are left out: 10,051 of 25,461. Only their timestamps are affected, not the calibration.

**Sleeps of 1–100 ms are not shown, because ppm is not a meaningful metric for them here.** Each sleep's error is the device interval minus the host interval between two UART lines. With about 1 ms of stamp noise per line, a 3 ms sleep reads as ±300,000 ppm whatever the real clock error is, and the measured cells for these sleeps reach tens of thousands of ppm (−4,700…+32,000), with error bars of the same size. The real error is far below what this method can resolve, and it doesn't matter anyway:
- even 1000 ppm is only 1–100 µs on a 1–100 ms sleep;
- the two policies differ there by just 2–20 µs per sleep, which is known precisely from the readings;
- these sleeps are 1 % of the sleep time.

### The case the threshold was designed for, and why it still loses

The night run was designed to test this case: a long active window, a short sleep, then a *short* window before a long sleep. The after-wakeup reading is then still warm from the long window, so calibrating at entry might be no worse. The table shows threshold 100 ms minus after wakeup, for long sleeps (1–10 s) after a sleep under 100 ms, paired per sleep:

| Active windows (ms) before / after the short sleep | Sleeps | Threshold 100 − after wakeup |
|---|---|---|
| 200 / 200 | 795 | +457 ±22 ppm |
| 10 / 200 | 781 | +666 ±24 ppm |
| **200 / 10** | 783 | **+132 ±21 ppm** |
| 10 / 10 | 756 | +103 ±21 ppm |

The warm after-wakeup reading is real. In the 200 / 10 case, long sleeps at the after-wakeup setting are +860…+930 ppm off, against +630…+840 for 200 / 200. But the entry reading is warmer still, because the 10 ms window adds heat of its own. So the threshold loses there too, by about 6 SE. What would help those sleeps is a *colder* reading, not an earlier one, and that is outside this PR.

[10h_threshold_test.log](https://github.com/user-attachments/files/33814646/10h_threshold_test.log)

[2h_stock_test.log](https://github.com/user-attachments/files/33814652/2h_stock_test.log)
