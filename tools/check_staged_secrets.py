#!/usr/bin/env python3
"""Pre-commit: refuse staged lines that contain a sensitive value from secrets.yaml.

Only added lines are checked, and the value itself is never printed. It can't recognise private
data that isn't in secrets.yaml. Standard library only.
"""
import os
import re
import subprocess
import sys

SENSITIVE = re.compile(r"password|username|ssid|tlv|broker_address|psk|token")
MIN_LENGTH = 5


def sensitive_values(path):
    values = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            match = re.match(r"""\s*([\w-]+)\s*:\s*(?:"([^"]*)"|'([^']*)'|([^\s#]+))""", line)
            if match and SENSITIVE.search(match[1]):
                value = match[2] or match[3] or match[4] or ""
                if len(value) >= MIN_LENGTH:
                    values[match[1]] = value.lower()
    return values


def main():
    if not os.path.exists("secrets.yaml"):
        return 0
    patterns = {
        key: re.compile(r"(?<!\w)" + re.escape(value) + r"(?!\w)")
        for key, value in sensitive_values("secrets.yaml").items()
    }
    diff = subprocess.run(
        ["git", "diff", "--cached", "--no-color", "--no-ext-diff", "--unified=0", "--src-prefix=a/", "--dst-prefix=b/"],
        check=True, capture_output=True,
    ).stdout.decode("utf-8", "replace")
    path = "?"
    found = set()
    for line in diff.split("\n"):
        if line.startswith("+++ "):
            path = line[4:].removeprefix("b/")
        elif line.startswith("+"):
            for key, pattern in patterns.items():
                if pattern.search(line[1:].lower()):
                    found.add((path, key))
    for path, key in sorted(found):
        print(f"secrets: {path} contains the value of {key} from secrets.yaml", file=sys.stderr)
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
