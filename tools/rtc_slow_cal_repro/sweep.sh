#!/usr/bin/env bash
# Builds and runs the reproducer with CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP on and off.
# Campaigns: FW-7 (docs/tickets_and_plans/fw-0007_plan_min_slp_sweep.html) and
# FW-8 (docs/tickets_and_plans/fw-0008_plan_clock_error_more_chips.html).
#
#   ./sweep.sh build [values...]   build each value (default: all) and check the chip, the ESP-IDF
#                                  commit and that neither the app nor ESP-IDF is dirty
#   ./sweep.sh flash <v>           flash that build over USB-Serial-JTAG; the board must already
#                                  be in download mode (hold BOOT, tap RESET); tap RESET after it.
#                                  A board that keeps USB awake needs no BOOT: BEFORE=default-reset
#   ./sweep.sh capture <log>       start the UART capture detached, so it survives the shell/session
#   ./sweep.sh status <log>        is the capture running, last lines, fit per segment (minutes 10-120)
#   ./sweep.sh stop                stop the capture
#
# Values: "stock" (option off), "fix" (option on), or a MIN_SLP_MS value for an ESP-IDF revision
# that still has that sub-option (removed in c67e414a1c). Environment overrides: JTAG, UART, BEFORE,
# TARGET (chip, default esp32c6), SWEEP_IDF_PATH (default: esp-idf/ at the repo root),
# SWEEP_IDF_REV (the commit expected there, default ad3eb0a3aa), SWEEP_IDF_TOOLS_PATH.
# Build directories are build-<TARGET>-<SWEEP_IDF_REV>-<value>; build-sweep-* are from October 2026.
# The active-window lengths are k_busy_ms in main/rtc_slow_cal_repro.c.
# Each build has its own sdkconfig inside its build directory; the project's sdkconfig is not used.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ALL_VALUES="stock fix"
JTAG="${JTAG:-/dev/ttyACM0}"
UART="${UART:-/dev/ttyUSB0}"
TARGET="${TARGET:-esp32c6}"
BEFORE="${BEFORE:-no-reset}"

# Not named IDF_PATH and IDF_TOOLS_PATH: the container sets those for the sensor firmware's ESP-IDF.
SWEEP_IDF_PATH="${SWEEP_IDF_PATH:-$HERE/../../esp-idf}"
SWEEP_IDF_REV="${SWEEP_IDF_REV:-ad3eb0a3aa}"
SWEEP_IDF_TOOLS_PATH="${SWEEP_IDF_TOOLS_PATH:-/workspaces/.espressif-master}"

idf_env() {
    [ -f "$SWEEP_IDF_PATH/export.sh" ] \
        || { echo "no ESP-IDF at $SWEEP_IDF_PATH: clone it there or set SWEEP_IDF_PATH"; exit 1; }
    IDF_PATH="$(cd "$SWEEP_IDF_PATH" && pwd)"
    export IDF_PATH
    export IDF_TOOLS_PATH="$SWEEP_IDF_TOOLS_PATH"
    # The container's value points at the IDF v6.0 Python env, which fails on master. Unset, ESP-IDF
    # finds the one for its own version in IDF_TOOLS_PATH.
    unset IDF_PYTHON_ENV_PATH
    [ -d "$IDF_TOOLS_PATH/python_env" ] \
        || { echo "no ESP-IDF tools in $IDF_TOOLS_PATH: run env -u IDF_PYTHON_ENV_PATH IDF_TOOLS_PATH=$IDF_TOOLS_PATH $IDF_PATH/install.sh $TARGET"; exit 1; }
    # shellcheck disable=SC1091
    . "$IDF_PATH/export.sh" > /dev/null
}

build_dir() {
    echo "$HERE/build-$TARGET-$SWEEP_IDF_REV-$1"
}

# The C6 file has the unsuffixed name because the version posted upstream has it.
defaults_file() {
    if [ "$TARGET" = esp32c6 ]; then
        echo sdkconfig.defaults
    else
        echo "sdkconfig.defaults.$TARGET"
    fi
}

# The versions come from "git describe" at build time, so they describe what was really compiled.
check_build() {
    local desc="$1/project_description.json"
    local app
    local idf
    local chip
    chip="$(sed -n 's/^ *"target": *"\(esp32.*\)",$/\1/p' "$desc")"
    app="$(sed -n 's/^ *"project_version": *"\(.*\)",$/\1/p' "$desc")"
    idf="$(sed -n 's/^ *"git_revision": *"\(.*\)",$/\1/p' "$desc")"
    echo "   $chip, app $app, ESP-IDF $idf"
    [ "$chip" = "$TARGET" ] || { echo "built for $chip, not $TARGET"; return 1; }
    case "$app" in
        "" | *-dirty) echo "the app version is missing or dirty: commit first"; return 1 ;;
    esac
    case "$idf" in
        *-dirty) echo "ESP-IDF is dirty"; return 1 ;;
        "$SWEEP_IDF_REV"* | *-g"$SWEEP_IDF_REV"*) ;;
        *) echo "ESP-IDF is not at $SWEEP_IDF_REV: set SWEEP_IDF_REV"; return 1 ;;
    esac
}

cmd_build() {
    idf_env
    local values="${*:-$ALL_VALUES}"
    local defaults
    defaults="$(defaults_file)"
    [ -f "$HERE/$defaults" ] || { echo "no $HERE/$defaults for TARGET=$TARGET"; exit 1; }
    for v in $values; do
        local dir
        dir="$(build_dir "$v")"
        mkdir -p "$dir"
        if [ "$v" = stock ]; then
            echo "# CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP is not set" > "$dir/sweep.defaults"
        elif [ "$v" = fix ]; then
            echo "CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP=y" > "$dir/sweep.defaults"
        else
            printf 'CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP=y\nCONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP_MIN_SLP_MS=%s\n' "$v" > "$dir/sweep.defaults"
        fi
        # A stale sdkconfig would ignore changed defaults.
        rm -f "$dir/sdkconfig"
        echo "== build $v -> $dir"
        # Without IDF_TARGET, ESP-IDF guesses the chip from the project's own sdkconfig.
        (cd "$HERE" && idf.py -B "$dir" -D IDF_TARGET="$TARGET" -D SDKCONFIG="$dir/sdkconfig" \
            -D SDKCONFIG_DEFAULTS="$defaults;$dir/sweep.defaults" build > "$dir/sweep_build.log" 2>&1) \
            || { tail -20 "$dir/sweep_build.log"; exit 1; }
        grep -E "CAL_AFTER_WAKEUP|FREERTOS_HZ |REPRO_SEED" "$dir/config/sdkconfig.h" | sed 's/^/   /'
        check_build "$dir" || exit 1
    done
}

cmd_flash() {
    local v="${1:?value}"
    local dir
    dir="$(build_dir "$v")"
    [ -f "$dir/flash_args" ] || { echo "no $dir/flash_args: run ./sweep.sh build $v"; exit 1; }
    idf_env
    (cd "$dir" && python -m esptool --chip "$TARGET" -p "$JTAG" -b 460800 \
        --before "$BEFORE" --after hard-reset write-flash @flash_args)
    echo "flashed $v at $(date -u +%FT%TZ)."
    if [ "$BEFORE" = no-reset ]; then
        echo "Tap RESET: after this flash the chip stays in download mode."
    else
        echo "Check that the app starts. If the chip is still in download mode, tap RESET."
    fi
}

capture_pids() {
    pgrep -f "clock_drift.py log $UART" || true
}

cmd_capture() {
    local log="${1:?log file}"
    if [ -n "$(capture_pids)" ]; then
        echo "a capture on $UART is already running: $(capture_pids)"; exit 1
    fi
    mkdir -p "$(dirname "$log")"
    # clock_drift.py appends, so restarting it on the same file continues the same capture.
    setsid nohup uv run --script "$HERE/clock_drift.py" log "$UART" -o "$log" > /dev/null 2>> "$log.err" < /dev/null &
    sleep 2
    echo "capture $UART -> $log, pid(s): $(capture_pids)"
}

cmd_status() {
    local log="${1:?log file}"
    echo "capture pid(s): $(capture_pids)"
    [ -s "$log.err" ] && { echo "--- $log.err:"; tail -5 "$log.err"; }
    echo "--- last lines:"; tail -3 "$log"
    # Each run lasts 130 min: drop the first 10 (settling after the reflash), cut at 120 so that
    # every run covers the same part of the seeded sleep sequence.
    echo "--- fit (minutes 10-120 of each run):"; uv run --script "$HERE/clock_drift.py" fit "$log" --skip 600 --length 7200
}

cmd_stop() {
    local pids
    pids="$(capture_pids)"
    # shellcheck disable=SC2086  # one word per pid: uv and the Python it runs
    [ -n "$pids" ] && kill $pids && echo "stopped $pids" || echo "no capture running"
}

case "${1:-}" in
    build) shift; cmd_build "$@" ;;
    flash) shift; cmd_flash "$@" ;;
    capture) shift; cmd_capture "$@" ;;
    status) shift; cmd_status "$@" ;;
    stop) cmd_stop ;;
    *) sed -n '2,21p' "$0"; exit 1 ;;
esac
