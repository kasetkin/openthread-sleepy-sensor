#!/usr/bin/env bash
# Builds and runs the reproducer with CONFIG_PM_LIGHTSLEEP_RTC_OSC_CAL_AFTER_WAKEUP on and off.
# Plan and campaign status: docs/tickets_and_plans/fw-0007_plan_min_slp_sweep.html.
#
#   ./sweep.sh build [values...]   build build-sweep-<v> for each value (default: all)
#   ./sweep.sh flash <v>           flash build-sweep-<v> over USB-Serial-JTAG; the board must already
#                                  be in download mode (hold BOOT, tap RESET); tap RESET after it
#   ./sweep.sh capture <log>       start the UART capture detached, so it survives the shell/session
#   ./sweep.sh status <log>        is the capture running, last lines, fit per segment (minutes 10-70)
#   ./sweep.sh stop                stop the capture
#
# Values: "stock" (option off), "fix" (option on), or a MIN_SLP_MS value for an ESP-IDF revision
# that still has that sub-option (removed in c67e414a1c). Environment overrides: JTAG, UART,
# SWEEP_IDF_PATH (default: esp-idf/ at the repo root), SWEEP_IDF_TOOLS_PATH.
# The active-window lengths are k_busy_ms in main/rtc_slow_cal_repro.c.
# Each build has its own sdkconfig inside its build directory; the project's sdkconfig is not used.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ALL_VALUES="stock fix"
JTAG="${JTAG:-/dev/ttyACM0}"
UART="${UART:-/dev/ttyUSB0}"

# Not named IDF_PATH and IDF_TOOLS_PATH: the container sets those for the sensor firmware's ESP-IDF.
SWEEP_IDF_PATH="${SWEEP_IDF_PATH:-$HERE/../../esp-idf}"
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
        || { echo "no ESP-IDF tools in $IDF_TOOLS_PATH: run env -u IDF_PYTHON_ENV_PATH IDF_TOOLS_PATH=$IDF_TOOLS_PATH $IDF_PATH/install.sh esp32c6"; exit 1; }
    # shellcheck disable=SC1091
    . "$IDF_PATH/export.sh" > /dev/null
}

build_dir() {
    echo "$HERE/build-sweep-$1"
}

cmd_build() {
    idf_env
    local values="${*:-$ALL_VALUES}"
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
        (cd "$HERE" && idf.py -B "$dir" -D SDKCONFIG="$dir/sdkconfig" \
            -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;$dir/sweep.defaults" build > "$dir/sweep_build.log" 2>&1) \
            || { tail -20 "$dir/sweep_build.log"; exit 1; }
        grep -E "CAL_AFTER_WAKEUP|FREERTOS_HZ |REPRO_SEED" "$dir/config/sdkconfig.h" | sed 's/^/   /'
    done
}

cmd_flash() {
    local v="${1:?value}"
    local dir
    dir="$(build_dir "$v")"
    [ -f "$dir/flash_args" ] || { echo "no $dir/flash_args: run ./sweep.sh build $v"; exit 1; }
    idf_env
    (cd "$dir" && python -m esptool --chip esp32c6 -p "$JTAG" -b 460800 \
        --before no-reset --after hard-reset write-flash @flash_args)
    echo "flashed $v at $(date -u +%FT%TZ). Tap RESET: after this flash the chip stays in download mode."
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
    # Each run lasts 70 min: drop the first 10 (settling after the reflash), cut at 70 so that
    # every run covers the same part of the seeded sleep sequence.
    echo "--- fit (minutes 10-70 of each run):"; uv run --script "$HERE/clock_drift.py" fit "$log" --skip 600 --length 4200
}

cmd_stop() {
    local pids
    pids="$(capture_pids)"
    [ -n "$pids" ] && kill $pids && echo "stopped $pids" || echo "no capture running"
}

case "${1:-}" in
    build) shift; cmd_build "$@" ;;
    flash) shift; cmd_flash "$@" ;;
    capture) shift; cmd_capture "$@" ;;
    status) shift; cmd_status "$@" ;;
    stop) cmd_stop ;;
    *) sed -n '2,15p' "$0"; exit 1 ;;
esac
