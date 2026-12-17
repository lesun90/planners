#!/usr/bin/env python3
"""The layers of le_planners, read from the Bazel build graph.

Checks the rules the layers follow, then writes the diagram of the packages
into docs/architecture.md, between its two `layers.py` markers. Bazel must be
on the PATH, so run it in the workspace container:

  ./le shell -c "python3 scripts/layers.py"            check the rules, write the diagram
  ./le shell -c "python3 scripts/layers.py --check"    check the rules, and that the diagram is current

Exits 1 if a rule is broken (or, with --check, if the diagram is stale).
"""

import argparse
import re
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DOC = ROOT / "docs" / "architecture.md"
BEGIN, END = "<!-- layers.py: begin -->", "<!-- layers.py: end -->"
QUERY = 'kind("cc_library|cc_binary|cc_proto_library|proto_library", deps(//apps/... + //examples/...))'
# The outside libraries the diagram shows: each comes in through one target.
SHOWN_OUTSIDE = {"bullet": "Bullet", "rerun_sdk": "Rerun", "boost.graph": "Boost Graph"}


def target_edges() -> list[tuple[str, str]]:
    """(target, a target it depends on directly), for the libraries and binaries of the apps."""
    out = subprocess.run(["bazel", "query", "--noimplicit_deps", "--output=graph", "--nograph:factored", QUERY],
                         cwd=ROOT, capture_output=True, text=True)
    if out.returncode:
        sys.exit("layers.py: bazel query failed:\n" + out.stderr[-2000:])
    return re.findall(r'^\s*"([^"]+)" -> "([^"]+)"', out.stdout, re.M)


def package(label: str) -> str | None:
    """The diagram's node for a target: le_planners/robots:car -> robots, @bullet//:bullet -> bullet."""
    if label.startswith("@"):
        repo = label[1:].split("//")[0]
        return repo if repo in SHOWN_OUTSIDE else None
    path = label[2:].split(":")[0].split("/")
    if path[0] == "le_planners":
        return path[1]
    return path[-1]  # apps/le_demo -> le_demo, third_party/pas -> pas, examples


def reach(edges, start: str, skip=frozenset()) -> set[str]:
    """The targets `start` depends on, directly or not, not going through `skip`."""
    out = defaultdict(list)
    for a, b in edges:
        out[a].append(b)
    seen, todo = set(), [start]
    while todo:
        for b in out[todo.pop()]:
            if b not in seen and b not in skip:
                seen.add(b)
                todo.append(b)
    return seen


def check_rules(edges) -> list[str]:
    """The broken rules (empty: every rule holds). Prints each rule."""
    targets = {t for e in edges for t in e}
    inside = lambda t: t.startswith("//")
    planners = {t for t in targets if re.match(r"//le_planners/planners(/example)?:\w+_planner$", t)}
    broken = []

    def rule(text, failures):
        print(("ok    " if not failures else "FAIL  ") + text)
        for f in sorted(failures):
            print("        " + f)
        if failures:
            broken.append(text)

    algo = "//le_planners/algo:algo"
    rule("algo depends on nothing else in the repository, and outside it on glog only",
         {b for a, b in edges if a == algo and (inside(b) or not b.startswith("@glog//"))})
    rule("a planner does not depend on another planner",
         {f"{p} -> {q}" for p in planners for q in reach(edges, p) & planners})
    rule("le_planners does not depend on the apps, and only the apps depend on viz",
         {f"{t} -> {b}" for t in targets if t.startswith("//le_planners/") and not t.startswith("//le_planners/viz:")
          for b in reach(edges, t) if b.startswith(("//apps/", "//le_planners/viz:"))})
    rule("le_bench links no planner: it runs le_demo, one process per run",
         {p for p in reach(edges, "//apps/le_bench:le_bench", skip={"//apps/le_demo:le_demo"}) & planners})
    for repo, name in SHOWN_OUTSIDE.items():
        users = {a for a, b in edges if b.startswith(f"@{repo}//")}
        rule(f"{name} comes in through one target ({', '.join(sorted(users)) or 'none'})",
             {"used by " + ", ".join(sorted(users))} if len(users) != 1 else set())
    return broken


def package_graph(edges) -> dict[str, set[str]]:
    """Package -> the packages it depends on, with every edge implied by a longer path removed."""
    deps = defaultdict(set)
    for a, b in edges:
        pa, pb = package(a), package(b)
        if pa and pb and pa != pb:
            deps[pa].add(pb)

    def below(p, seen=None):
        seen = set() if seen is None else seen
        for q in deps[p]:
            if q not in seen:
                seen.add(q)
                below(q, seen)
        return seen

    for p in list(deps):
        if p in below(p):
            sys.exit(f"layers.py: the packages have a cycle through {p}")
    return {p: {q for q in qs if not any(q in below(r) for r in qs - {q})} for p, qs in deps.items()}


def mermaid(graph) -> str:
    nodes = sorted(set(graph) | {q for qs in graph.values() for q in qs})
    lines = ["```mermaid", "flowchart TD"]
    for n in nodes:
        label = SHOWN_OUTSIDE.get(n, n)
        lines.append(f'    {n.replace(".", "_")}{"[(" + label + ")]" if n in SHOWN_OUTSIDE else "[" + label + "]"}')
    for p in sorted(graph):
        for q in sorted(graph[p]):
            lines.append(f"    {p.replace('.', '_')} --> {q.replace('.', '_')}")
    lines.append("```")
    return "\n".join(lines)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--check", action="store_true", help="do not write: fail if the diagram in the doc is stale")
    a = p.parse_args()
    edges = target_edges()
    broken = check_rules(edges)
    block = f"{BEGIN}\n{mermaid(package_graph(edges))}\n{END}"
    text = DOC.read_text()
    current = re.search(re.escape(BEGIN) + ".*?" + re.escape(END), text, re.S)
    if not current:
        sys.exit(f"layers.py: {DOC} has no {BEGIN} ... {END} block")
    if current.group(0) != block:
        if a.check:
            print(f"FAIL  the diagram in {DOC.relative_to(ROOT)} is stale: run scripts/layers.py")
            broken.append("diagram")
        else:
            DOC.write_text(text[:current.start()] + block + text[current.end():])
            print(f"wrote the diagram in {DOC.relative_to(ROOT)}")
    return 1 if broken else 0


if __name__ == "__main__":
    sys.exit(main())
