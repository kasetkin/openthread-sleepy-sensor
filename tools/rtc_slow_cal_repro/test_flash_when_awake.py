#!/usr/bin/env python3
"""Tests for flash_when_awake.py, with the board (esptool and the port) faked.

Run: python3 -m unittest discover -s tools/rtc_slow_cal_repro -p "test_*.py"
"""

import json
import tempfile
import unittest
from pathlib import Path

from flash_when_awake import BoardError, Outcome, chip_of_build, flash_when_awake


class FakeBoard:
    """A board on a fake clock. connects and writes hold what each call does, in order."""

    def __init__(self, connects=("ESP32-C6",), writes=(None,), appears_at=0.0, leaves=True):
        self.now = 0.0
        self.connects = list(connects)
        self.writes = list(writes)
        self.appears_at = appears_at
        self.leaves = leaves  # the app light-sleeps after the restart, which takes USB away
        self.events = []

    def clock(self):
        return self.now

    def sleep(self, seconds):
        # Polling a long wait at the real rate would make the tests slow.
        self.now += max(seconds, 60) if self.now + 60 <= self.appears_at else seconds

    def is_present(self):
        if "write" in self.events and not self.writes:
            return not self.leaves
        return self.now >= self.appears_at

    def connect(self):
        self.events.append("connect")
        self.now += 0.5
        result = self.connects.pop(0)
        if isinstance(result, Exception):
            raise result
        return result

    def write_and_restart(self):
        self.events.append("write")
        self.now += 5
        result = self.writes.pop(0)
        if result is not None:
            raise result

    def release(self):
        self.events.append("release")


class FlashWhenAwakeTest(unittest.TestCase):
    def run_script(self, board):
        self.log = []
        return flash_when_awake(board, "ESP32-C6", self.log.append, board.clock, board.sleep)

    def test_a_board_that_answers_at_once_is_flashed_at_the_first_attempt(self):
        board = FakeBoard()
        self.assertEqual(self.run_script(board), Outcome.RUNNING)
        self.assertEqual(board.events, ["connect", "write"])

    def test_it_waits_as_long_as_it_takes_for_the_port(self):
        week = 7 * 24 * 3600.0
        board = FakeBoard(appears_at=week)
        self.assertEqual(self.run_script(board), Outcome.RUNNING)
        self.assertGreaterEqual(board.now, week)
        self.assertEqual(board.events, ["connect", "write"])

    def test_failed_attempts_are_logged_and_repeated(self):
        board = FakeBoard(connects=[BoardError("no answer")] * 500 + ["ESP32-C6"])
        self.assertEqual(self.run_script(board), Outcome.RUNNING)
        self.assertEqual(board.events, ["connect", "release"] * 500 + ["connect", "write"])
        self.assertEqual(sum("no answer" in line for line in self.log), 500)
        self.assertTrue(any("attempt 501" in line for line in self.log))

    def test_a_write_that_breaks_off_is_repeated_from_the_connection(self):
        board = FakeBoard(connects=["ESP32-C6"] * 2, writes=[BoardError("port lost"), None])
        self.assertEqual(self.run_script(board), Outcome.RUNNING)
        self.assertEqual(board.events, ["connect", "write", "release", "connect", "write"])

    def test_another_chip_is_never_written(self):
        board = FakeBoard(connects=["ESP32-S3"])
        self.assertEqual(self.run_script(board), Outcome.WRONG_CHIP)
        self.assertEqual(board.events, ["connect", "release"])
        self.assertTrue(any("ESP32-S3" in line for line in self.log))

    def test_a_board_that_stays_in_download_mode_needs_the_reset_button(self):
        board = FakeBoard(leaves=False)
        self.assertEqual(self.run_script(board), Outcome.TAP_RESET)
        self.assertEqual(board.events, ["connect", "write"])
        self.assertTrue(any("RESET" in line for line in self.log))

    def test_a_short_drop_of_the_port_is_not_a_started_app(self):
        # The USB reset itself makes the port vanish for a moment.
        board = FakeBoard(leaves=False)
        drop_ends = 5.5 + 1.0
        still_there = board.is_present
        board.is_present = lambda: still_there() and not (5.5 <= board.now < drop_ends)
        self.assertEqual(self.run_script(board), Outcome.TAP_RESET)

    def test_a_long_wait_shows_in_the_log_that_the_script_is_alive(self):
        board = FakeBoard(appears_at=3500.0)
        self.run_script(board)
        self.assertEqual(sum("still waiting" in line for line in self.log), 5)


class ChipOfBuildTest(unittest.TestCase):
    def test_the_chip_comes_from_the_build_by_esptools_name(self):
        for target, chip in (("esp32c6", "ESP32-C6"), ("esp32s3", "ESP32-S3"), ("esp32", "ESP32")):
            with self.subTest(target), tempfile.TemporaryDirectory() as folder:
                build_dir = Path(folder)
                text = json.dumps({"target": target})
                (build_dir / "project_description.json").write_text(text)
                self.assertEqual(chip_of_build(build_dir), chip)


if __name__ == "__main__":
    unittest.main()
