#!/usr/bin/env python3
"""Tests for render_check.py, through its command line.

Run: python3 -m unittest discover -s tools -p "test_*.py"

The script runs through uv, which supplies Playwright, so these tests need only the standard
library. They are skipped where uv or the headless browser is not installed.
"""
import os
import shutil
import socket
import subprocess
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent / "render_check.py"
BROWSERS = Path(os.environ.get("PLAYWRIGHT_BROWSERS_PATH", Path.home() / ".cache/ms-playwright"))

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>Test</title>{head}</head>
<body><p>Text</p>{body}</body></html>
"""


@unittest.skipUnless(shutil.which("uv"), "uv is not installed")
class RenderCheckTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.shots = self.folder / "shots"

    def write_page(self, name, head="", body=""):
        path = self.folder / name
        path.write_text(PAGE.format(head=head, body=body), encoding="utf-8")
        return path

    def run_script(self, *pages, **env):
        cmd = ["uv", "run", "--script", SCRIPT, "-o", self.shots, *pages]
        return subprocess.run(cmd, capture_output=True, text=True, check=False,
                              env={**os.environ, **env})

    def need_browser(self):
        if not list(BROWSERS.glob("chromium_headless_shell-*")):
            self.skipTest("the headless browser is not installed")

    def test_clean_page_exits_0_and_saves_four_screenshots(self):
        self.need_browser()
        result = self.run_script(self.write_page("clean.html"))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(
            sorted(path.name for path in self.shots.iterdir()),
            ["clean__1280_dark.png", "clean__1280_light.png",
             "clean__390_dark.png", "clean__390_light.png"])
        self.assertIn(str(self.shots), result.stdout)

    def test_console_error_is_reported_by_page_width_and_mode(self):
        self.need_browser()
        script = """<script>
            if (matchMedia("(prefers-color-scheme: dark)").matches && innerWidth < 500)
                console.error("broken in the dark");
            </script>"""
        result = self.run_script(self.write_page("clean.html"),
                                 self.write_page("faulty.html", body=script))
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        problems = [line for line in result.stdout.splitlines() if line.startswith("PROBLEM")]
        self.assertEqual(len(problems), 1, problems)
        for part in ("faulty.html", "390", "dark", "broken in the dark"):
            self.assertIn(part, problems[0])

    def test_uncaught_exception_is_reported(self):
        self.need_browser()
        page = self.write_page("throws.html", body="<script>throw new Error(\"went wrong\")</script>")
        result = self.run_script(page)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("went wrong", result.stdout)

    def test_error_shortly_after_loading_is_reported(self):
        self.need_browser()
        script = "<script>setTimeout(() => console.error('too late'), 300)</script>"
        result = self.run_script(self.write_page("late.html", body=script))
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("too late", result.stdout)

    def test_page_that_never_finishes_loading_does_not_stop_the_others(self):
        self.need_browser()
        with socket.create_server(("127.0.0.1", 0)) as silent:  # accepts, but never answers
            image = f'<img src="http://127.0.0.1:{silent.getsockname()[1]}/x.png">'
            result = self.run_script(self.write_page("hangs.html", body=image),
                                     self.write_page("throws.html", body="<script>oops()</script>"))
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertRegex(result.stdout, r"hangs\.html at 390 px, dark: .*could not be checked.*Timeout")
        self.assertIn("oops is not defined", result.stdout)
        self.assertNotIn("Traceback", result.stderr)

    def test_page_that_redirects_does_not_stop_the_others(self):
        self.need_browser()
        redirect = '<meta http-equiv="refresh" content="0;url=clean.html"><script></script>'
        self.write_page("clean.html")
        result = self.run_script(self.write_page("redirects.html", head=redirect),
                                 self.write_page("throws.html", body="<script>oops()</script>"))
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("oops is not defined", result.stdout)
        self.assertNotIn("Traceback", result.stderr)

    def test_horizontal_overflow_is_reported(self):
        self.need_browser()
        page = self.write_page("wide.html", body="<div style=\"width: 600px\">Wide</div>")
        result = self.run_script(page)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        problems = [line for line in result.stdout.splitlines() if line.startswith("PROBLEM")]
        self.assertEqual(len(problems), 2, problems)  # light and dark, phone width only
        for line in problems:
            self.assertIn("390", line)
            self.assertIn("too wide", line)

    def test_wide_table_that_scrolls_inside_its_own_box_is_fine(self):
        self.need_browser()
        body = "<div style=\"overflow-x: auto\"><div style=\"width: 3000px\">Wide</div></div>"
        result = self.run_script(self.write_page("scrolls.html", body=body))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_failed_font_download_is_not_a_problem(self):
        self.need_browser()
        # Google Fonts has no such family, so this fails with or without internet access.
        font = '<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=No+Such+Font">'
        result = self.run_script(self.write_page("font.html", head=font))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_missing_stylesheet_is_a_problem(self):
        self.need_browser()
        link = '<link rel="stylesheet" href="missing.css">'
        result = self.run_script(self.write_page("unstyled.html", head=link))
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("missing.css", result.stdout)

    def test_without_the_browser_it_prints_the_install_command(self):
        result = self.run_script(self.write_page("clean.html"),
                                 PLAYWRIGHT_BROWSERS_PATH=str(self.folder / "no-browsers"))
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertRegex(result.stderr, r"uvx --exclude-newer 2\d{3}-\S+Z --from playwright==[\d.]+ playwright install "
                                        r"--with-deps --only-shell chromium")
        self.assertNotIn("Traceback", result.stderr)

    def test_missing_page_is_refused(self):
        result = self.run_script(self.folder / "nowhere.html")
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertIn("nowhere.html", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_pages_whose_screenshots_would_collide_are_refused(self):
        (self.folder / "other").mkdir()
        result = self.run_script(self.write_page("same.html"), self.write_page("other/same.html"))
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertIn("same", result.stderr)


if __name__ == "__main__":
    unittest.main()
