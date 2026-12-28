#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.12"
# dependencies = ["esptool==5.7.0"]
#
# [tool.uv]
# exclude-newer = "2026-12-19T00:00:00Z"
# ///
"""Flash a build of the reproducer as soon as the board can be reached over USB-Serial-JTAG.

    ./flash_when_awake.py build-esp32c6-ad3eb0a3aa-stock

    # detached, so that it survives the shell
    setsid nohup ./flash_when_awake.py <build dir> > flash.log 2>&1 < /dev/null &

Light sleep switches USB-Serial-JTAG off, so a board that light-sleeps is on the bus only while it
is awake, if at all. The script waits for the port with no time limit, resets the chip into download
mode, checks that it is the chip the build is for, writes the files in the build's flash_args and restarts the chip. A
failed attempt is logged and repeated. A board already in download mode is flashed at once: hold
BOOT, tap RESET.

Exit codes: 0 = flashed, and the app started; 2 = another chip, nothing written; 3 = flashed, but the
chip is still in download mode: tap RESET, without BOOT.

Why 3 happens: the USB reset is a core reset, which does not sample the strapping pins again. A chip
that entered download mode with the buttons can stay there. One that esptool had reset into download
mode over USB stayed there too (ESP32-C6, FW-8 run 1).
https://docs.espressif.com/projects/esptool/en/latest/esp32c6/esptool/advanced-options.html
"""

import argparse
import datetime
import enum
import json
import os
import sys
import tempfile
import time
from pathlib import Path

POLL_S = 0.002
RETRY_PAUSE_S = 0.1
ALIVE_EVERY_S = 600
# After the restart: the app is running if the port stays away this long within the window. A
# reset alone makes it vanish for less.
AWAY_S = 2
RESTART_WINDOW_S = 30

# esptool's own USB-Serial-JTAG sequence without its first two 0.1 s waits: the board may be awake
# for only 0.2 s. D is DTR (download mode), R is RTS (reset).
FAST_RESET = "R0|D0|D1|R0|R1|D0|R1|W0.1|D0|R0"


class BoardError(Exception):
    """An attempt failed; another one may succeed."""


class Outcome(enum.Enum):
    RUNNING = 0
    WRONG_CHIP = 2
    TAP_RESET = 3


def chip_of_build(build_dir):
    """The chip a build is for, by esptool's name: ESP32-C6 for ESP-IDF's esp32c6."""
    description = json.loads((build_dir / "project_description.json").read_text())
    family = "esp32"
    variant = description["target"].removeprefix(family).upper()
    return f"{family.upper()}-{variant}" if variant else family.upper()


def flash_when_awake(board, chip, log, clock, sleep):
    """Repeat until the board is flashed or turns out to be another chip."""
    started = clock()
    attempt = 0
    while True:
        wait_for_port(board, log, clock, sleep)
        attempt += 1
        log(
            f"attempt {attempt}, {clock() - started:.1f} s after the start: port present, connecting"
        )
        try:
            found = board.connect()
            if found != chip:
                log(f"this is an {found}, not an {chip}: nothing written")
                board.release()
                return Outcome.WRONG_CHIP
            log(f"attempt {attempt}: {found} in download mode, writing")
            board.write_and_restart()
        except BoardError as error:
            log(f"attempt {attempt} failed: {error}")
            board.release()
            sleep(RETRY_PAUSE_S)
            continue
        log(f"flashed at attempt {attempt}, {clock() - started:.1f} s after the start")
        if app_started(board, clock, sleep):
            log("the port is gone, so the app is running and light-sleeping")
            return Outcome.RUNNING
        log("the chip is still in download mode: tap RESET, without BOOT")
        return Outcome.TAP_RESET


def wait_for_port(board, log, clock, sleep):
    since = clock()
    reports = 0
    while not board.is_present():
        sleep(POLL_S)
        if clock() - since >= (reports + 1) * ALIVE_EVERY_S:
            reports += 1
            log(f"still waiting for the port, {clock() - since:.0f} s so far")


def app_started(board, clock, sleep):
    ends = clock() + RESTART_WINDOW_S
    away_since = None
    while clock() < ends:
        if board.is_present():
            away_since = None
        elif away_since is None:
            away_since = clock()
        elif clock() - away_since >= AWAY_S:
            return True
        sleep(POLL_S)
    return False


class EsptoolBoard:
    """The real board, through esptool's Python API."""

    def __init__(self, port, build_dir):
        self.port = port
        self.build_dir = build_dir
        # In a container the /dev node outlives the device; sysfs shows whether it is there.
        self.sysfs = Path("/sys/class/tty") / Path(port).name
        self.esp = None
        # esptool reads its configuration file on import. Importing it here also keeps the
        # slow import out of the short time in which the board is awake.
        with tempfile.NamedTemporaryFile("w", suffix=".cfg") as config:
            config.write(f"[esptool]\ncustom_reset_sequence = {FAST_RESET}\n")
            config.flush()
            os.environ["ESPTOOL_CFGFILE"] = config.name
            import esptool
            import esptool.cmds
        import termios

        import serial

        self.esptool = esptool
        self.errors = (esptool.FatalError, serial.SerialException, OSError, termios.error)

    def is_present(self):
        return self.sysfs.exists()

    def connect(self):
        try:
            self.esp = self.esptool.cmds.detect_chip(self.port, connect_attempts=1)
        except self.errors as error:
            raise BoardError(f"{type(error).__name__}: {error}") from error
        return self.esp.CHIP_NAME

    def write_and_restart(self):
        # flash_args names its files relative to the build directory.
        os.chdir(self.build_dir)
        arguments = ["-b", "460800", "--after", "hard-reset", "write-flash", "@flash_args"]
        try:
            self.esptool.main(arguments, esp=self.esp)
        except (*self.errors, SystemExit) as error:
            raise BoardError(f"{type(error).__name__}: {error}") from error
        self.release()

    def release(self):
        """Close the port: held open, it would come back under another name."""
        if self.esp is not None:
            try:
                self.esp._port.close()
            except self.errors:
                pass
            self.esp = None


def log_line(text):
    now = datetime.datetime.now(datetime.UTC).isoformat(timespec="milliseconds")
    print(f"{now} {text}", flush=True)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("build_dir", type=Path)
    parser.add_argument("--port", default="/dev/ttyACM0")
    args = parser.parse_args()
    build_dir = args.build_dir.resolve()
    if not (build_dir / "flash_args").is_file():
        parser.error(f"no flash_args in {build_dir}")
    chip = chip_of_build(build_dir)
    log_line(f"waiting for {args.port} to flash {build_dir.name} ({chip}), pid {os.getpid()}")
    board = EsptoolBoard(args.port, build_dir)
    outcome = flash_when_awake(board, chip, log_line, time.monotonic, time.sleep)
    return outcome.value


if __name__ == "__main__":
    sys.exit(main())
