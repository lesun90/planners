#!/usr/bin/env python3
"""Runs one `./le` command inside the workspace container.

  le_launch.py run  --name N --viz web|save|rerun|none [--no-build] -- <le_demo flags>
  le_launch.py view --name N FILE.rrd

Every run keeps its config, result and command in out/runs/<name>/ (with
--viz, its trace too), for ./le view, ./le again and the gateway's list.

With --viz web, le_demo writes the run's trace (out/runs/<name>/trace.jsonl)
as it plans, and listens on a control socket. The run is registered with the
gateway (scripts/le_gateway.py) while it plans: its page,
http://localhost:9090/<name>/, follows the planner live and can pause and stop
it. Once planning is over, the page shows the saved trace, so the command ends
and the link keeps working. Ctrl-C stops the planner. --viz save writes the
trace without a page.

With --viz rerun, it starts a Rerun viewer server for this run alone instead,
lays it out (scripts/le_blueprint.py), runs le_demo streaming to it, and keeps
the link open after planning until Ctrl-C (a Ctrl-C during the solution
playback skips to its end). Whatever ends this process removes the link and
stops that viewer.

The host side is ./le (and the gateway, for its Run and Open buttons); you do
not call this directly.
"""

import argparse
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

RUNS = Path(os.environ.get("LE_VIZ_RUNS", "/tmp/le_viz/runs"))
LOGS = RUNS.parent / "logs"
CONTROL = RUNS.parent / "control"
SAVED = Path("out/runs")  # the runs kept for ./le view and ./le again (relative to the checkout)
KEEP = 50                 # saved runs kept; older ones are removed
LE_DEMO = "bazel-bin/apps/le_demo/le_demo"
QUIET_BAZEL = ["--config=release", "--ui_event_filters=-info,-debug,-stdout,-stderr", "--noshow_progress",
               "--show_result=0"]
URL_BASE = os.environ.get("LE_VIZ_URL", "http://localhost:9090")
# The viewer's venv (docker/Dockerfile) has rerun-sdk, which le_blueprint.py needs.
RERUN_PYTHON = os.environ.get("LE_RERUN_PYTHON", "/opt/rerun-viewer/bin/python")
BLUEPRINT = Path(__file__).with_name("le_blueprint.py")
APP_ID = "le_planners"  # le_demo's under ./le (LE_RERUN_APP_ID), so the layout applies


class Quit(Exception):
    pass


def free_ports(n: int) -> list:
    socks = [socket.socket() for _ in range(n)]
    for s in socks:
        s.bind(("127.0.0.1", 0))
    ports = [s.getsockname()[1] for s in socks]
    for s in socks:
        s.close()
    return ports


def unique_name(wanted: str) -> str:
    """`wanted`, or wanted-2, wanted-3, ... if a live run has it."""
    base = re.sub(r"[^A-Za-z0-9_.-]", "_", wanted) or "run"
    taken = set()
    for f in RUNS.glob("*.json"):
        try:
            r = json.loads(f.read_text())
            os.kill(r["pid"], 0)
            taken.add(r["name"])
        except (OSError, ValueError, KeyError):
            pass
    name, i = base, 1
    while name in taken:
        i += 1
        name = f"{base}-{i}"
    return name


def wait_for_port(port: int, proc: subprocess.Popen, log: Path, seconds: float = 30):
    deadline = time.time() + seconds
    while time.time() < deadline:
        if proc.poll() is not None:
            sys.exit("le: the viewer did not start:\n" + log.read_text()[-2000:])
        try:
            socket.create_connection(("127.0.0.1", port), timeout=0.5).close()
            return
        except OSError:
            time.sleep(0.1)
    sys.exit(f"le: the viewer did not open port {port} in {seconds:.0f} s; see {log}")


class Viewer:
    """A `rerun --serve-web` server for one run, registered with the gateway."""

    def __init__(self, name: str, title: str, files=(), token: str = ""):
        RUNS.mkdir(parents=True, exist_ok=True)
        LOGS.mkdir(parents=True, exist_ok=True)
        self.name = unique_name(name)
        self.sdk_port, self.http_port, self.ws_port = free_ports(3)
        self.log = LOGS / f"{self.name}.log"
        # Its own session: Ctrl-C in the terminal must not stop the viewer with the planner.
        self.proc = subprocess.Popen(
            ["rerun", "--serve-web", "--bind", "127.0.0.1", "--port", str(self.sdk_port),
             "--web-viewer-port", str(self.http_port), "--ws-server-port", str(self.ws_port),
             "--server-memory-limit", "2GB", *files],
            stdout=self.log.open("w"), stderr=subprocess.STDOUT, start_new_session=True)
        wait_for_port(self.ws_port, self.proc, self.log)
        if not files:
            wait_for_port(self.sdk_port, self.proc, self.log)
        self.entry = RUNS / f"{self.name}.json"
        self.info = {"name": self.name, "pid": os.getpid(), "viewer_pid": self.proc.pid,
                     "http_port": self.http_port, "ws_port": self.ws_port, "title": title,
                     "started": time.time(), "token": token}
        self.register()
        self.url = f"{URL_BASE}/{self.name}/"

    def register(self, **changes):
        """Writes (or updates) this run's entry for the gateway."""
        self.info.update(changes)
        tmp = self.entry.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.info))
        tmp.rename(self.entry)

    def close(self):
        self.entry.unlink(missing_ok=True)
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(timeout=3)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def wait_for_quit():
    """Blocks until Ctrl-C, or until the terminal or the container goes away."""
    try:
        while True:
            signal.pause()
    except Quit:
        pass


def on_signal(*_):
    raise Quit()


def layout(*args, timeout: float = 30) -> str:
    """Runs le_blueprint.py; returns its error, or "" when it worked."""
    try:
        r = subprocess.run([RERUN_PYTHON, str(BLUEPRINT), *args], capture_output=True, text=True, timeout=timeout)
        return r.stderr.strip()[-300:] if r.returncode != 0 else ""
    except (OSError, subprocess.TimeoutExpired) as e:
        return str(e)


def build() -> int:
    code = subprocess.call(["bazel", "build", *QUIET_BAZEL, "//apps/le_demo"])
    if code != 0:
        print("le: the build failed (errors above)", file=sys.stderr)
    return code


def run_dir(name: str) -> Path:
    """A fresh out/runs/<name>/ for this run; removes the oldest saved runs past KEEP."""
    d = SAVED / name
    if d.exists():
        shutil.rmtree(d)
    d.mkdir(parents=True)
    runs = sorted((p for p in SAVED.iterdir() if p.is_dir()), key=lambda p: p.stat().st_mtime)
    for old in runs[:-KEEP]:
        shutil.rmtree(old, ignore_errors=True)
    return d


def register(name: str, info: dict) -> Path:
    """Registers a run with the gateway (RUNS/<name>.json); returns the entry to remove."""
    RUNS.mkdir(parents=True, exist_ok=True)
    entry = RUNS / f"{name}.json"
    tmp = entry.with_suffix(".tmp")
    tmp.write_text(json.dumps({"name": name, "pid": os.getpid(), "started": time.time(), **info}))
    tmp.rename(entry)
    return entry


def run(args) -> int:
    if not args.no_build and (code := build()) != 0:
        return code
    demo = [LE_DEMO, *args.demo]
    if args.print_only:
        return subprocess.call(demo)
    if args.viz == "rerun":
        return run_rerun(args, demo)
    if args.viz != "web":
        saved = run_dir(args.name)
        (saved / "command.txt").write_text(args.title + "\n")
        demo += [f"--save_run={saved}"]
        if args.viz == "save":
            demo += [f"--trace={saved}/trace.jsonl"]
        code = subprocess.call(demo)
        if code in (0, 2):
            print(f"saved:   {saved}/" + (f"  (show it with: ./le view {args.name})" if args.viz == "save" else ""))
        return code

    # The page: registered while le_demo plans; then the gateway shows the saved trace.
    CONTROL.mkdir(parents=True, exist_ok=True)
    name = unique_name(args.name)
    saved = run_dir(name)
    (saved / "command.txt").write_text(args.title + "\n")
    control = CONTROL / f"{name}.sock"
    trace = saved / "trace.jsonl"
    trace.write_bytes(b"")  # the page can open before le_demo writes
    entry = register(name, {"title": args.title, "token": args.token or "", "trace": str(trace.resolve()),
                            "control": str(control), "saved": str(saved)})
    url = f"{URL_BASE}/{name}/"
    child = None
    try:
        print(f"viewer:  {url}", flush=True)
        child = subprocess.Popen(demo + [f"--trace={trace}", f"--save_run={saved}", f"--control={control}"])
        # Ctrl-C reaches le_demo from the terminal and stops the planner; we wait for
        # it to finish. Without a terminal, ./le sends SIGINT to us: pass it on.
        signal.signal(signal.SIGINT, lambda *_: child.send_signal(signal.SIGINT))
        code = child.wait()
        if code in (0, 2):
            print(f"saved:   {saved}/  (./le again {name}; the page stays at {url})")
        return code
    except Quit:
        if child is not None and child.poll() is None:
            child.terminate()
            child.wait()
        return 130
    finally:
        entry.unlink(missing_ok=True)


def run_rerun(args, demo: list) -> int:
    """--viz rerun: a Rerun viewer server for this run, open until Ctrl-C."""
    CONTROL.mkdir(parents=True, exist_ok=True)
    viewer = Viewer(args.name, args.title, token=args.token or "")
    control = CONTROL / f"{viewer.name}.sock"
    saved = run_dir(viewer.name)
    (saved / "command.txt").write_text(args.title + "\n")
    viewer.register(control=str(control), saved=str(saved))
    child = None
    try:
        recording = str(uuid.uuid4())
        if err := layout("send", f"127.0.0.1:{viewer.sdk_port}", APP_ID, recording):
            print(f"le: the viewer keeps its default layout ({err})", file=sys.stderr)
        print(f"viewer:  {viewer.url}", flush=True)
        child = subprocess.Popen(demo + ["--viz=connect", f"--viz_addr=127.0.0.1:{viewer.sdk_port}",
                                         f"--viz_record={saved}/recording.rrd", f"--save_run={saved}",
                                         f"--control={control}"],
                                 env={**os.environ, "LE_RERUN_APP_ID": APP_ID, "LE_RERUN_RECORDING_ID": recording,
                                      "LE_VIZ_PAGE": viewer.url})
        # Ctrl-C reaches le_demo from the terminal and stops the planner; we wait for
        # it to finish. Without a terminal, ./le sends SIGINT to us: pass it on.
        signal.signal(signal.SIGINT, lambda *_: child.send_signal(signal.SIGINT))
        code = child.wait()
        signal.signal(signal.SIGINT, on_signal)
        if code == 1:
            return code  # an error before planning: nothing to look at
        print(f"\nfinished; the viewer stays open at {viewer.url}\nsaved:   {saved}/ (./le view {viewer.name}, "
              f"./le again {viewer.name})\nCtrl-C to quit.", flush=True)
        wait_for_quit()
        return code
    except Quit:
        if child is not None and child.poll() is None:
            child.terminate()
            child.wait()
        return 130
    finally:
        viewer.close()


def view(args) -> int:
    path = Path(args.file)
    if not path.is_file():
        sys.exit(f"le: no file {args.file}")
    rrd = path.suffix == ".rrd"  # sent with the layout; other files (.rbl) the viewer loads
    viewer = Viewer(args.name or path.stem, f"./le view {args.file}", files=[] if rrd else [str(path)],
                    token=args.token or "")
    try:
        if rrd and (err := layout("show", f"127.0.0.1:{viewer.sdk_port}", str(path), timeout=600)):
            print(f"le: could not send {args.file} to the viewer ({err})", file=sys.stderr)
            return 1
        print(f"viewer:  {viewer.url}\nCtrl-C to quit.", flush=True)
        wait_for_quit()
        return 0
    finally:
        viewer.close()


def watch_stdin():
    """./le keeps our stdin open while it lives (LE_WATCH_STDIN): end with it."""
    # os.read, not sys.stdin: a buffered read holds a lock that blocks shutdown.
    while os.read(0, 4096):
        pass
    os.kill(os.getpid(), signal.SIGTERM)


def main() -> int:
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, on_signal)
    if os.environ.get("LE_WATCH_STDIN"):
        threading.Thread(target=watch_stdin, daemon=True).start()
    signal.signal(signal.SIGINT, on_signal)
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = p.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run")
    r.add_argument("--name", required=True)
    r.add_argument("--viz", choices=["web", "save", "rerun", "none"], default="none")
    r.add_argument("--no-build", action="store_true")
    r.add_argument("--token", help="marks this process for ./le, which sends it Ctrl-C when there is no terminal")
    r.add_argument("--title", default="", help="the ./le command, shown in the gateway's list")
    r.add_argument("--print-only", action="store_true", help="le_demo prints and exits (--list, --print_config): "
                                                             "keep no run")
    r.add_argument("demo", nargs=argparse.REMAINDER, help="-- then le_demo flags")
    v = sub.add_parser("view")
    v.add_argument("--name")
    v.add_argument("--token")
    v.add_argument("file")
    args = p.parse_args()
    if args.command == "run":
        if args.demo[:1] == ["--"]:
            args.demo = args.demo[1:]
        return run(args)
    return view(args)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Quit:
        sys.exit(130)
