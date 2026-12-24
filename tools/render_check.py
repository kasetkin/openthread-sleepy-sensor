#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.12"
# dependencies = ["playwright==1.66.1"]
#
# [tool.uv]
# exclude-newer = "2026-12-19T00:00:00Z"
# ///
"""Open HTML pages in a headless browser, save screenshots and report problems.

    tools/render_check.py docs/tickets_and_plans/tool-0003_ticket_render_check.html

Each page is opened at phone and desktop width, in light and dark mode. Problems are console
errors, uncaught exceptions, files that fail to load, a page that could not be checked, and a
page wider than the window. Errors later than 0.5 s after loading are missed. Fonts from
Google Fonts may fail to load: the pages then use local fonts.

Exit code: 0 no problems, 1 problems found, 2 the pages could not be checked.

The browser is not part of the dev container. Without it, the script prints the command that
installs it; that lasts until the next container rebuild.
"""

import argparse
import re
import socket
import sys
from concurrent.futures import ThreadPoolExecutor
from importlib.metadata import version
from pathlib import Path
from urllib.parse import urlsplit

from playwright.sync_api import BrowserContext, ConsoleMessage, Error, sync_playwright

# exclude-newer in the header keeps out releases younger than 5 days, also of the packages
# Playwright depends on (ticket TOOL-2, D1). Move it when changing the version. The install
# command uses the same date.
NEWEST_RELEASE = re.search(r'^# exclude-newer = "(.+)"$',
                           Path(__file__).read_text(encoding="utf-8"), re.MULTILINE)[1]
INSTALL_COMMAND = (f"uvx --exclude-newer {NEWEST_RELEASE} --from playwright=={version('playwright')} "
                   "playwright install --with-deps --only-shell chromium")

DEFAULT_OUTPUT = Path(__file__).resolve().parent.parent / "logs" / "render_check"
WIDTHS = (390, 1280)
MODES = ("light", "dark")
HEIGHT = 900
LOAD_TIMEOUT_MS = 10_000
SCRIPT_WAIT_MS = 500
FONT_HOSTS = ("fonts.googleapis.com", "fonts.gstatic.com")

# Pixels the page is wider than the window. Boxes that scroll on their own don't count.
OVERFLOW_JS = "document.documentElement.scrollWidth - document.documentElement.clientWidth"


def fonts_reachable() -> bool:
    try:
        socket.create_connection((FONT_HOSTS[0], 443), timeout=3).close()
    except OSError:
        return False
    return True


def console_problem(message: ConsoleMessage) -> str | None:
    if message.type != "error":
        return None
    url = message.location["url"]
    if message.text.startswith("Failed to load resource"):
        if urlsplit(url).hostname in FONT_HOSTS:
            return None
        return f"{message.text} {url}"
    return f"console error: {message.text}"


def check_page(context: BrowserContext, path: Path, screenshot: Path) -> list[str]:
    problems: list[str] = []

    def on_console(message: ConsoleMessage) -> None:
        problem = console_problem(message)
        if problem:
            problems.append(problem)

    page = context.new_page()
    page.on("console", on_console)
    page.on("pageerror", lambda error: problems.append(f"uncaught exception: {error}"))
    try:
        page.goto(path.resolve().as_uri(), timeout=LOAD_TIMEOUT_MS)
        page.evaluate("document.fonts.ready.then(() => null)")
        if page.evaluate("document.scripts.length"):
            page.wait_for_timeout(SCRIPT_WAIT_MS)  # for errors and layout changes just after loading
        overflow = page.evaluate(OVERFLOW_JS)
        if overflow > 0:
            problems.append(f"page is {overflow} px too wide")
        page.screenshot(path=screenshot, full_page=True)
    except Error as error:  # such as a page that never finishes loading, or that redirects
        problems.append(f"page could not be checked: {error.message.splitlines()[0]}")
    page.close()
    return problems


def check_pages(pages: list[Path], output: Path, width: int, mode: str,
                block_fonts: bool) -> dict[Path, list[str]]:
    """The problems of every page in one width and mode."""
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch()
        context = browser.new_context(viewport={"width": width, "height": HEIGHT}, color_scheme=mode)
        if block_fonts:
            # Fail at once, instead of holding up every page until the network times out
            for host in FONT_HOSTS:
                context.route(f"https://{host}/**", lambda route: route.abort())
        problems = {path: check_page(context, path, output / f"{path.stem}__{width}_{mode}.png")
                    for path in pages}
        browser.close()
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pages", nargs="+", type=Path, metavar="PAGE", help="HTML file to check")
    ap.add_argument("-o", "--output", type=Path, default=DEFAULT_OUTPUT,
                    help="folder for the screenshots (default logs/render_check)")
    args = ap.parse_args()

    stems: set[str] = set()
    for path in args.pages:
        if not path.is_file():
            ap.error(f"no such file: {path}")
        if path.stem in stems:
            ap.error(f"two pages are named {path.stem}, so their screenshots would overwrite each other")
        stems.add(path.stem)

    args.output.mkdir(parents=True, exist_ok=True)
    try:
        block_fonts = not fonts_reachable()
        # One browser per combination, side by side: Playwright's sync API is bound to its thread
        with ThreadPoolExecutor() as pool:
            runs = [(width, mode, pool.submit(check_pages, args.pages, args.output, width, mode, block_fonts))
                    for width in WIDTHS for mode in MODES]
        results = [(width, mode, run.result()) for width, mode, run in runs]
    except Error as error:
        if "Executable doesn't exist" not in error.message and "missing dependencies" not in error.message:
            raise
        print(f"The headless browser is not installed. Install it with:\n\n    {INSTALL_COMMAND}\n",
              file=sys.stderr)
        return 2
    count = 0
    for path in args.pages:
        for width, mode, problems in results:
            for problem in problems[path]:
                print(f"PROBLEM {path} at {width} px, {mode}: {problem}")
                count += 1
    print(f"{len(args.pages)} page(s) checked, {count} problem(s), screenshots in {args.output}")
    return 1 if count else 0


if __name__ == "__main__":
    sys.exit(main())
