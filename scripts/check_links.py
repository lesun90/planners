#!/usr/bin/env python3
"""Checks the links of the Markdown files in git: every relative link and image
resolves to a file, and every #anchor to a heading of its page.

  python3 scripts/check_links.py          # exit code 1 if a link is broken
Links to the web are not fetched.
"""

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LINK = re.compile(r"!?\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")
FENCE = re.compile(r"^```.*?^```", re.M | re.S)


def anchors(page: Path) -> set:
    """GitHub's anchors of a page's headings."""
    out = set()
    for line in FENCE.sub("", page.read_text()).splitlines():
        if m := re.match(r"#{1,6}\s+(.*)", line):
            text = re.sub(r"[`*_]", "", m.group(1)).strip().lower()
            out.add(re.sub(r"[^\w\- ]", "", text).replace(" ", "-"))
    return out


def main() -> int:
    files = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", "*.md"],
                           cwd=ROOT, capture_output=True, text=True, check=True).stdout.split()
    broken = 0
    for name in files:
        page = ROOT / name
        if not page.exists():
            continue
        for target in LINK.findall(FENCE.sub("", page.read_text())):
            if re.match(r"[a-z]+:", target):
                continue  # http:, https:, mailto:
            path, _, anchor = target.partition("#")
            dest = (page.parent / path).resolve() if path else page
            if not dest.exists():
                print(f"{name}: {target}: no such file")
                broken += 1
            elif anchor and dest.suffix == ".md" and anchor not in anchors(dest):
                print(f"{name}: {target}: no such heading")
                broken += 1
    print(f"{len(files)} pages, {broken} broken link{'s' if broken != 1 else ''}")
    return 1 if broken else 0


if __name__ == "__main__":
    sys.exit(main())
