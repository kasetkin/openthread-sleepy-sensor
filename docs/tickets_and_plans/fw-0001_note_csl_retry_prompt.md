I want to retry enabling Thread CSL (Coordinated Sampled Listening) in this ESP32-C6
sleepy-sensor firmware. It failed 3/3 times in August 2026; the border router's radio
firmware has changed since, so this is a clean re-test. Read the memory notes
`project_csl_integration.md` and `hardware_radio_mode_change_near_attach.md` first --
they have the full history, raw evidence and code-level findings. Summary below.

## What failed before (Aug 2026, commits 6ea1f2e, 52d0a0b/fb93e14/df3e01e, f72bbc3)
- Every attempt called `otLinkSetCslPeriod(nonzero)`; every attempt broke downlink
  ~5 min later (`esp-tls: select() timeout` on every MQTT connect), even the fully
  isolated "Stage A" (engage once after a good cycle, never read CSL state, never touch
  the poll override). Attempt 1 (engage at first attach) also bricked 2 OTA flashes
  (unconfirmed-OTA rollback).
- Border-router child table during the failure: `CSL:1` (negotiation landed on both
  sides), `Age` resetting (MAC contact alive), but `QMsgCnt` climbed 0->1->2 and drained
  without delivery -> the parent queues CSL frames that never reach the child.
- Raw logs: `logs/csl-bad-second-push-log-1.txt`, `logs/csl-bad-phase-a-log.txt`,
  `logs/csl-bad-phase-a-log-big.txt`.
- Current code (2c8f8b1 tree): read-only `cslStatus()` in `main/net/openthread_link.cpp`
  (`otLinkIsCslSupported()` only); nothing calls `otLinkSetCslPeriod`.
  `CONFIG_OPENTHREAD_CSL_ENABLE=y` already in sdkconfig.defaults;
  `CONFIG_OPENTHREAD_CSL_ACCURACY=50`, `CONFIG_OPENTHREAD_CSL_UNCERTAIN=50` (defaults).

## What changed since (2026-09-19)
- Border router: HA OTBR add-on 3.2.0, otbr-agent `OPENTHREAD/c7a3a19` (was `c34311f`),
  Thread 1.4.0.
- Border-router radio: SONOFF Dongle Plus MG24 (EFR32MG24). Replaced official
  SL-OpenThread 2.4.4.0 with self-built darkxst/silabs-firmware-builder RCP
  **SL-OPENTHREAD/2.5.3.0_GitHub-1fceb225b** (Simplicity SDK 2024.6.3, 460800, no flow
  control, 38.4 MHz HFXO fix from PR #260). Verified working with non-CSL polling:
  child 0x2401 reattached, MQTT sessions fine, 41/41 unicast TX acked, 0 retries,
  0 RX errors, `TxErrAbort: 4` of 231 (watch it).
- Recovery for the dongle if needed: reflash the official 2.4.4 via SONOFF Dongle Flasher.

## Leading hypothesis to check BEFORE writing code
The EFR32 RCP (radio.c, SDK 2024.6.3) advertises `OT_RADIO_CAPS_TRANSMIT_TIMING` and
reports `SL_OPENTHREAD_CSL_TX_UNCERTAINTY = 175` (x10 us = +-1.75 ms) for RCP builds
(vs 20 FTD / 12 SSED). CSL scheduling itself runs on the OTBR host. The child is supposed
to widen its CSL receive window using the parent's accuracy/uncertainty. Hypothesis: the
ESP32-C6 (esp-idf v6.0.2, native 802.15.4 radio) opens a window too narrow for +-1.75 ms,
so frames arrive while it isn't listening -> exactly the "queued, never delivered" symptom.

Research tasks (source reading under `$IDF_PATH`, no hardware yet):
1. How OpenThread core (`src/core/mac/mac.cpp`, `sub_mac.cpp`, `mle` CSL clock-accuracy
   TLV handling) computes the CSL receive window from the parent's accuracy/uncertainty,
   and whether the ESP port (`components/openthread/src/port/esp_openthread_radio.c`,
   `components/ieee802154`) honours it (`otPlatRadioReceiveAt`/CSL sample time,
   `otPlatRadioEnableCsl`, `otPlatRadioUpdateCslSampleTime`).
2. Whether the parent actually receives our CSL IE and what window/phase it uses
   (`OPENTHREAD_CONFIG_MAC_CSL_REQUEST_AHEAD_US`, `CSL_RECEIVE_TIME_AHEAD`).
3. Known esp-idf / openthread GitHub issues about ESP32-C6 CSL with a Silicon Labs RCP.
4. What `CONFIG_OPENTHREAD_CSL_ACCURACY`/`CSL_UNCERTAIN` (our side's advertisement to the
   parent) should be for the C6's actual 32 kHz clock source.
Report findings and a proposed plan before changing code.

## Other untested confounds from the last round
- Enhanced-ACK link-metrics probing (`register_enh_ack_probing()` in
  `openthread_link.cpp`) was active in all 3 attempts; never tried CSL without it.
- TX-vs-RX side of the failure never pinned down: log `otLinkGetCounters()` /
  `otRadioTimeStatsGet()` unconditionally after a connect failure, not only inside a
  successful publish.
- Known OT behaviour: CSL period is stored in 160 us units (max ~10.49 s, silently
  clamped); DataPollSender keeps polling with CSL on; default poll period becomes
  Min(child timeout, CSL timeout).

## Safety rules for any hardware test
- Never engage CSL at/near attach or during OTA/publish windows.
- Do NOT deliver a CSL test build via OTA. Flash over USB with the project's
  `flash_and_monitor.py` so a failure doesn't trigger an OTA rollback. If USB-Serial-JTAG
  is unavailable because of light sleep, ask me to capture instead of retry-looping.
- Build in a revert path from the start (e.g. a runtime `cfg/*` knob, or a pending/known-good
  revert-after-N-failed-cycles state machine like the TX-power one in `runtime_config.cpp`),
  so a broken downlink recovers without a manual reflash.
- Known-good fallback: commit 2c8f8b1's tree (== b5df0c0). Revert with git, not by hand.
- During the test I'll sample on the HA shell: `ot-ctl child table` (CSL / Age / QMsgCnt)
  every few seconds, plus `ot-ctl counters mac` before and after to compare with the
  baseline above.

## Context
- Board: Seeed XIAO ESP32-C6, esp-idf v6.0.2, build with `python3 $IDF_PATH/tools/idf.py build`.
- Poll constants in `openthread_link.cpp`: POLL_SLOW_MS=70000, POLL_FAST_MS=500, POLL_OTA_MS=50.
- Code style: one declaration per line; match surrounding comment density.
- Current branch is `feat/ha-log-metrics` with uncommitted tooling changes. Put CSL work on
  its own branch from `origin/main` so the two don't mix.
