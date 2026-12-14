#!/usr/bin/env python3
"""Viewer gateway: one web address for every `./le run --viz`, and the scene editor.

  http://localhost:9090/                  the open runs and the saved runs (out/runs/)
  http://localhost:9090/<name>/           run <name> in the viewer (scripts/le_viewer.html)
  http://localhost:9090/<name>/trace      ?from=BYTES: the run's trace from there on, whole lines
  http://localhost:9090/<name>/control    GET: the planner's state; POST ?cmd=pause|step&n=N|continue|stop
  http://localhost:9090/edit/             the scene editor (scripts/le_editor.html)

A run (./le run --viz) registers itself with a file in RUNS while it plans
(scripts/le_launch.py): its trace, out/runs/<name>/trace.jsonl, which le_demo
writes as it goes, and le_demo's control socket. Once it is done, /<name>/
shows the saved trace: the link keeps working.

Runs with --viz=rerun use the Rerun viewer instead: each starts its own Rerun
viewer server (`rerun --serve-web`, on free ports). Then /<name>/ is a control
bar over it, /<name>/viewer/ the Rerun web viewer alone, /<name>/ws its data
stream; such a link lives as long as its run's command.

The Open buttons (a saved run) and the editor's Run button start le_launch.py
here. Nobody holds Ctrl-C for those: such a run ends when no browser has had its
page open for IDLE seconds.

Standard library only. Runs in the `workspace` service (docker/compose.yaml),
in the checkout (/workspace).
"""

import argparse
import asyncio
import html
import json
import os
import re
import signal
import subprocess
import time
import uuid
from pathlib import Path
from urllib.parse import parse_qs, quote, urlsplit

RUNS = Path(os.environ.get("LE_VIZ_RUNS", "/tmp/le_viz/runs"))
LOGS = RUNS.parent / "logs"
SAVED = Path("out/runs")
NAME = re.compile(r"^[A-Za-z0-9_.-]+$")
EDITOR = Path(__file__).with_name("le_editor.html")
VIEWER = Path(__file__).with_name("le_viewer.html")
TRACE = "trace.jsonl"     # in a run's out/runs/<name>/
CHUNK = 4 << 20           # bytes of trace per answer: the page shows its progress
IDLE = 600  # seconds without a browser before a run started here is stopped

SPAWNED = {}  # token -> subprocess.Popen: the runs this gateway started
VIEWERS = {}  # run name -> open WebSocket connections
LAST_SEEN = {}  # run name -> when its last WebSocket closed (or the run started)

# The viewer page loads web fonts from Google. Strip them: the page then makes no
# request outside this machine and works offline. (Its analytics script loads
# only on app.rerun.io, never here.)
STRIP = [re.compile(rb"<link[^>]*fonts\.(?:googleapis|gstatic)\.com[^>]*>", re.I)]


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        pass  # alive, but not ours
    return True


def stop(pid: int):
    """Stops a viewer and its process group (it runs in its own session)."""
    for kill in (os.killpg, os.kill):
        try:
            kill(pid, signal.SIGTERM)
            return
        except (ProcessLookupError, PermissionError):
            continue


def live_runs() -> dict:
    """The registered runs whose launcher is alive. Drops the others."""
    runs = {}
    for f in RUNS.glob("*.json"):
        try:
            r = json.loads(f.read_text())
        except (OSError, ValueError):
            continue
        if alive(r["pid"]):
            runs[r["name"]] = r
        else:
            stop(r.get("viewer_pid", -1))
            f.unlink(missing_ok=True)
    return runs


def reap_idle():
    """Stops the runs this gateway started that no browser has shown for IDLE seconds."""
    runs = {r.get("token"): r for r in live_runs().values()}
    now = time.time()
    for token, proc in list(SPAWNED.items()):
        if proc.poll() is not None:
            SPAWNED.pop(token)
            continue
        run = runs.get(token)
        if run is None:
            continue  # still building, or failed (then it ends by itself)
        name = run["name"]
        LAST_SEEN.setdefault(name, now)
        if VIEWERS.get(name, 0) == 0 and now - LAST_SEEN[name] > IDLE:
            proc.terminate()  # le_launch.py: like Ctrl-C, it closes the viewer and the link


async def sweep():
    """Stops the viewers of runs that were killed, even if nobody visits."""
    while True:
        live_runs()
        reap_idle()
        await asyncio.sleep(2)


def spawn(args: list) -> str:
    """Starts `le_launch.py ARGS` in the background; returns its token (see spawn_state)."""
    token = "gw-" + uuid.uuid4().hex[:12]
    LOGS.mkdir(parents=True, exist_ok=True)
    log = (LOGS / f"{token}.log").open("w")
    SPAWNED[token] = subprocess.Popen(["python3", "scripts/le_launch.py", *args[:1], "--token", token, *args[1:]],
                                      stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True)
    return token


def spawn_state(token: str) -> dict:
    """{"url": "/<name>/"} once the run is open; {"error": ...} if it ended; else {"state": ...}."""
    for r in live_runs().values():
        if r.get("token") == token:
            return {"url": f"/{quote(r['name'])}/"}
    log = LOGS / f"{token}.log"
    text = log.read_text(errors="replace") if log.is_file() else ""
    # A fast run may be over already: its page shows the saved trace.
    if m := re.search(r"^viewer:\s+\S*?/([A-Za-z0-9_.-]+)/$", text, re.M):
        if saved_trace(m.group(1)).is_file():
            return {"url": f"/{quote(m.group(1))}/"}
    proc = SPAWNED.get(token)
    if proc is None or proc.poll() is not None:
        return {"error": text[-3000:] or "the run ended"}
    last = [l for l in text.splitlines() if l.strip()]
    return {"state": last[-1][-200:] if last else "starting"}


def saved_runs() -> list:
    """The saved runs (out/runs/*), the newest first, with their result."""
    out = []
    for d in SAVED.glob("*") if SAVED.is_dir() else []:
        if not (d / "config.conf").is_file():
            continue
        r = {"name": d.name, "time": d.stat().st_mtime, "recording": (d / "recording.rrd").is_file(),
             "trace": (d / TRACE).is_file()}
        if (d / "result.txt").is_file():
            for line in (d / "result.txt").read_text().splitlines():
                m = re.match(r'^(\w+): "?([^"]*)"?$', line.strip())
                if m and m.group(1) in ("status", "seconds", "iterations", "planner"):
                    r[m.group(1)] = m.group(2)
        if (d / "command.txt").is_file():
            r["command"] = (d / "command.txt").read_text().strip()
        out.append(r)
    return sorted(out, key=lambda r: -r["time"])


# ----------------------------------------------------------------- pages ----

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>{title}</title>{head}
<style>
 body {{ font: 15px/1.5 system-ui, sans-serif; margin: 2.5rem auto; max-width: 52rem; padding: 0 1rem; color: #1d1d1f; }}
 h1 {{ font-size: 1.3rem; }} a {{ color: #0b63ce; }} code {{ background: #f2f2f4; padding: .1rem .3rem; border-radius: 3px; }}
 table {{ border-collapse: collapse; width: 100%; }} td, th {{ text-align: left; padding: .45rem .6rem; border-bottom: 1px solid #e5e5ea; }}
 th {{ font-weight: 600; color: #6e6e73; font-size: .85rem; }} .muted {{ color: #6e6e73; }}
 h2 {{ font-size: 1.05rem; margin-top: 2rem; }} .num {{ text-align: right; font-variant-numeric: tabular-nums; }}
 body {{ max-width: 72rem; }} button {{ font: inherit; padding: .15rem .7rem; cursor: pointer; }}
</style></head><body>{body}</body></html>"""


def page(title: str, body: str, refresh: bool = False) -> bytes:
    head = '<meta http-equiv="refresh" content="2">' if refresh else ""
    return PAGE.format(title=html.escape(title), head=head, body=body).encode()


def index_page() -> bytes:
    runs = sorted(live_runs().values(), key=lambda r: r["started"])
    body = ('<h1>le_planners</h1><p><a href="/edit/">Scene editor</a> &middot; draw a scene, then run a planner '
            'on it.</p><h2>Open runs</h2>')
    if not runs:
        body += ('<p class="muted">No run is open. Start one with <code>./le run configs/coop.conf --viz</code>, '
                 'or open a saved run below.</p>')
    else:
        rows = "".join(
            f'<tr><td><a href="/{quote(r["name"])}/">{html.escape(r["name"])}</a></td>'
            f'<td><code>{html.escape(r.get("title", ""))}</code></td>'
            f'<td class="muted">{time.strftime("%H:%M:%S", time.localtime(r["started"]))}</td></tr>'
            for r in runs)
        body += ("<table><tr><th>Run</th><th>Command</th><th>Started</th></tr>"
                 f"{rows}</table><p class=\"muted\">A link lives until its command ends (Ctrl-C).</p>")
    saved = saved_runs()
    body += "<h2>Saved runs</h2>"
    if not saved:
        body += '<p class="muted">No saved run. Every <code>./le run</code> saves one in <code>out/runs/</code>.</p>'
    else:
        rows = "".join(
            f'<tr><td>{html.escape(r["name"])}</td><td>{html.escape(r.get("status", "unfinished"))}</td>'
            f'<td class="num">{float(r.get("seconds", 0)):.2f}</td><td class="num">{html.escape(r.get("iterations", ""))}</td>'
            f'<td><code>{html.escape(r.get("command", ""))}</code></td>'
            f'<td class="muted">{time.strftime("%m-%d %H:%M", time.localtime(r["time"]))}</td>'
            + (f'<td><a href="/{quote(r["name"])}/">Open</a></td>' if r["trace"] else
               f'<td><button onclick="openRun(this, {html.escape(json.dumps(r["name"]))})">Open</button></td>'
               if r["recording"] else '<td class="muted" title="run it with --viz to record it">no recording</td>')
            + "</tr>" for r in saved)
        body += ("<table><tr><th>Run</th><th>Status</th><th>Seconds</th><th>Iterations</th><th>Command</th>"
                 f"<th>When</th><th></th></tr>{rows}</table>"
                 '<p class="muted">Run one again, exactly: <code>./le again NAME</code>.</p>')
    body += """<script>
let busy = false;
setTimeout(function reload() { if (!busy) location.reload(); else setTimeout(reload, 3000); }, 3000);
async function openRun(button, name) {
  busy = true; button.disabled = true; button.textContent = "Opening...";
  const r = await (await fetch("/api/open?run=" + encodeURIComponent(name), {method: "POST"})).json();
  if (r.error) { alert(r.error); busy = false; button.disabled = false; button.textContent = "Open"; return; }
  for (;;) {
    const s = await (await fetch("/api/spawn?token=" + r.token)).json();
    if (s.url) { location.href = s.url; return; }
    if (s.error) { alert(s.error); busy = false; button.disabled = false; button.textContent = "Open"; return; }
    await new Promise(ok => setTimeout(ok, 500));
  }
}
</script>"""
    return page("le_planners", body)


RUN_PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>{name}</title>
<style>
 html, body {{ margin: 0; height: 100%; background: #0d1011; font: 13px system-ui, sans-serif; color: #cad8de; }}
 #bar {{ height: 38px; display: flex; align-items: center; gap: 6px; padding: 0 10px; background: #1c2023;
         border-bottom: 1px solid #2b3135; }}
 #bar.hidden {{ display: none; }}
 button {{ background: #2b3135; color: #e3eef2; border: 1px solid #3c444a; border-radius: 4px; padding: 4px 10px;
          font: inherit; cursor: pointer; }}
 button:hover:enabled {{ background: #38404a; }} button:disabled {{ opacity: .4; cursor: default; }}
 input {{ width: 64px; background: #0d1011; color: #e3eef2; border: 1px solid #3c444a; border-radius: 4px;
         padding: 4px 6px; font: inherit; }}
 #state {{ margin-left: 12px; font-variant-numeric: tabular-nums; }} #name {{ margin-left: auto; color: #7d8a90; }}
 a {{ color: #7d8a90; }}
 iframe {{ border: 0; width: 100%; height: calc(100% - 39px); display: block; }}
 #bar.hidden + iframe {{ height: 100%; }}
</style></head><body>
<div id="bar" class="hidden">
 <button id="pause" title="Pause before the next iteration">&#10074;&#10074; Pause</button>
 <button id="step" title="Run this many iterations, then pause">&#9654;| Step</button>
 <input id="n" type="number" min="1" value="1" title="Iterations per step (Enter: step)">
 <button id="continue" title="Run on">&#9654; Continue</button>
 <button id="stop" title="Stop the planner (as Ctrl-C does)">&#9632; Stop</button>
 <span id="state"></span>
 <span id="name">{name} &middot; <a href="/" target="_top">all runs</a></span>
</div>
<iframe src="/{qname}/viewer/" allow="fullscreen"></iframe>
<script>
const control = "/{qname}/control";
const $ = id => document.getElementById(id);
async function send(cmd) {{
  const n = Math.max(1, parseInt($("n").value) || 1);
  const r = await fetch(control + "?cmd=" + cmd + (cmd == "step" ? "&n=" + n : ""), {{method: "POST"}});
  if (r.ok) show(await r.json());
}}
function show(s) {{
  $("bar").classList.remove("hidden");
  const planning = s.phase == "planning";
  for (const id of ["pause", "step", "n", "continue", "stop"]) $(id).disabled = !planning;
  $("pause").disabled = !planning || s.state != "running";
  $("continue").disabled = !planning || s.state == "running";
  let text;
  if (s.phase == "playing") text = "planning ended; the solution plays";
  else if (s.phase == "finished") text = "finished";
  else if (s.state == "paused") text = "paused before iteration " + s.iteration;
  else if (s.state == "stepping") text = "iteration " + s.iteration + " (stepping, " + s.left + " left)";
  else text = "iteration " + s.iteration;
  $("state").textContent = text;
}}
async function poll() {{
  try {{
    const r = await fetch(control);
    if (r.status == 404) return;  // a recording: nothing to control
    if (r.ok) show(await r.json());
  }} catch (e) {{}}
  setTimeout(poll, 400);
}}
for (const id of ["pause", "step", "continue", "stop"]) $(id).onclick = () => send(id);
$("n").onkeydown = e => {{ if (e.key == "Enter") send("step"); }};
poll();
</script></body></html>"""


def run_page(name: str) -> bytes:
    return RUN_PAGE.format(name=html.escape(name), qname=quote(name)).encode()


async def control(run: dict, line: str) -> tuple:
    """Sends one command to le_demo's control socket; returns (status, JSON body)."""
    path = run.get("control")
    if not path:
        return "404 Not Found", b'{"error": "this run has no planner to control"}'
    try:
        r, w = await asyncio.wait_for(asyncio.open_unix_connection(path), 2)
        w.write((line + "\n").encode())
        await w.drain()
        reply = await asyncio.wait_for(r.readline(), 5)
        w.close()
        return "200 OK", reply.strip() or b'{"phase": "finished"}'
    except (OSError, asyncio.TimeoutError):
        return "200 OK", b'{"phase": "finished", "state": "running", "iteration": 0, "left": 0}'


def saved_trace(name: str) -> Path:
    return SAVED / name / TRACE


async def send_trace(writer, path: Path, start: int, live: bool):
    """The trace from byte `start` on, up to CHUNK bytes and the end of a line."""
    try:
        st = path.stat()
        with path.open("rb") as f:
            f.seek(start)
            data = f.read(CHUNK)
            while b"\n" not in data and len(data) % CHUNK == 0 and data:
                data += f.read(CHUNK)  # one line longer than CHUNK: send it whole
    except OSError:
        return await respond(writer, "404 Not Found", b"no trace", "text/plain")
    if not data.endswith(b"\n"):
        data = data[:data.rfind(b"\n") + 1]  # the planner is writing the rest
    head = ["HTTP/1.1 200 OK", "Content-Type: text/plain; charset=utf-8", f"Content-Length: {len(data)}",
            f"X-Trace-Id: {st.st_dev}-{st.st_ino}", f"X-Trace-Size: {st.st_size}", f"X-Live: {int(live)}",
            "Cache-Control: no-store", "Connection: close"]
    writer.write(("\r\n".join(head) + "\r\n\r\n").encode() + data)
    await writer.drain()


def gone_page(name: str) -> bytes:
    return page(name, f'<h1>{html.escape(name)}</h1><p>This run is not open: it ended, or it never started.</p>'
                      '<p><a href="/">Open runs</a></p>', refresh=True)


# ---------------------------------------------------------------- editor ----
# The scene editor's files: multi-robot scenes (data/multi_robot*/), in the
# format of le_planners/io/loaders.cpp (LoadMultiRobotScene).

def first_word(path: Path) -> str:
    try:
        with path.open() as f:
            return f.read(64).split(maxsplit=1)[0]
    except (OSError, IndexError, UnicodeDecodeError):
        return ""


def scene_files() -> dict:
    """The multi-robot scene files and query files, and the planners."""
    scenes, queries = [], []
    for f in sorted(Path("data").glob("multi_robot*/**/*.txt")):
        word = first_word(f)
        if word == "Grid2":
            scenes.append(str(f))
        elif word == "Robots":
            queries.append(str(f))
    proto = Path("le_planners/proto/run_config.proto").read_text()
    oneof = proto[proto.index("oneof planner"):]
    planners = re.findall(r"^\s+\w+Config (\w+) = \d+;", oneof[:oneof.index("}")], re.M)
    return {"scenes": scenes, "queries": queries, "planners": planners}


def read_scene(scene: str, query: str) -> dict:
    """A scene and query file as the editor's JSON."""
    t = Path(scene).read_text().split()
    i = 0

    def take(n=1):
        nonlocal i
        v = t[i:i + n]
        i += n
        return v
    _, *grid = take(7)
    view = {}
    take()  # SceneView
    for _ in range(4):
        key, *xyz = take(4)
        view[key] = [float(v) for v in xyz]
    take(4)  # GroundFile none ObstaclesFile none
    _, n = take(2)
    obstacles = []
    for _ in range(int(n)):
        k = int(take()[0])
        xy = [float(v) for v in take(2 * k)]
        obstacles.append([[xy[j], xy[j + 1]] for j in range(0, 2 * k, 2)])
        take(int(take()[0]))  # heights
    robots = []
    if query:
        q = Path(query).read_text().split()
        nr = int(q[1])
        body = q[2:]
        if len(body) > 3 * nr and body[3 * nr] == "Goals":
            starts, goals = body[:3 * nr], body[3 * nr + 2:]
            for r in range(nr):
                robots.append({"start": [float(v) for v in starts[3 * r:3 * r + 3]],
                               "goal": [float(v) for v in goals[3 * r:3 * r + 3]]})
        else:
            for r in range(nr):
                v = [float(x) for x in body[6 * r:6 * r + 6]]
                robots.append({"start": v[:3], "goal": v[3:]})
    return {"bounds": [float(v) for v in grid[:4]], "cells": [int(grid[4]), int(grid[5])], "view": view,
            "obstacles": obstacles, "robots": robots}


def f6(v: float) -> str:
    return f"{v:.6f}"


def write_scene(name: str, scene: dict, overwrite: bool) -> dict:
    """Writes data/multi_robot/NAME/NAME.txt, NAMEquery0.txt and configs/scenarios/NAME.conf."""
    if not NAME.match(name):
        return {"error": "use letters, digits, _ . and - in the name"}
    folder = Path("data/multi_robot") / name
    files = [folder / f"{name}.txt", folder / f"{name}query0.txt", Path("configs/scenarios") / f"{name}.conf"]
    if not overwrite and any(f.exists() for f in files):
        return {"exists": [str(f) for f in files if f.exists()]}
    b = [float(v) for v in scene["bounds"]]
    cells = scene.get("cells") or [128, 128]
    view = scene.get("view") or {}
    eye = view.get("eye") or [(b[0] + b[2]) / 2, b[1] - 0.9 * (b[3] - b[1]), 1.8 * (b[2] - b[0])]
    lines = [f"Grid2 {' '.join(f6(v) for v in b)} {int(cells[0])} {int(cells[1])}", "SceneView",
             "eye " + " ".join(f6(v) for v in eye),
             "center " + " ".join(f6(v) for v in view.get("center") or [(b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0]),
             "right " + " ".join(f6(v) for v in view.get("right") or [1, 0, 0]),
             "forward " + " ".join(f6(v) for v in view.get("forward") or [0, 0.358368, -0.93358]),
             "", "GroundFile none", "ObstaclesFile none", f"Obstacles {len(scene['obstacles'])}"]
    for poly in scene["obstacles"]:
        lines += [str(len(poly)), " ".join(f"{f6(x)} {f6(y)}" for x, y in poly), "0"]
    query = [f"Robots {len(scene['robots'])}"]
    query += [" ".join(f6(v) for v in r["start"]) for r in scene["robots"]]
    query += [f"Goals {len(scene['robots'])}"]
    query += [" ".join(f6(v) for v in r["goal"]) for r in scene["robots"]]
    conf = f"""# proto-file: le_planners/proto/run_config.proto
# proto-message: le_planners.config.RunConfig
# A scene, made with the scene editor (http://localhost:9090/edit/). Run any
# planner on it, e.g.
#   ./le run coop configs/scenarios/{name}.conf --viz

name: "{name}"
termination {{ max_seconds: 120 }}

scene {{
  multi_robot {{
    scene_file: "{files[0]}"
    query_file: "{files[1]}"
  }}
}}
"""
    folder.mkdir(parents=True, exist_ok=True)
    files[0].write_text("\n".join(lines) + "\n")
    files[1].write_text("\n".join(query) + "\n")
    files[2].write_text(conf)
    return {"saved": [str(f) for f in files], "conf": str(files[2])}


async def editor(writer, method: str, path: str, query: dict, body: bytes):
    def arg(k, default=""):
        return query.get(k, [default])[0]
    try:
        if path in ("/edit", "/edit/"):
            return await respond(writer, "200 OK", EDITOR.read_bytes())
        if path == "/edit/api/files":
            out = scene_files()
        elif path == "/edit/api/scene":
            scene, q = arg("scene"), arg("query")
            if not scene.startswith("data/") or ".." in scene or (q and (not q.startswith("data/") or ".." in q)):
                return await respond(writer, "400 Bad Request", b'{"error": "not a scene in data/"}', "application/json")
            out = read_scene(scene, q)
        elif path == "/edit/api/save" and method == "POST":
            req = json.loads(body)
            out = write_scene(req["name"], req["scene"], bool(req.get("overwrite")))
        elif path == "/edit/api/run" and method == "POST":
            req = json.loads(body)
            conf, planner = req["conf"], req["planner"]
            if not (conf.startswith("configs/") and ".." not in conf and Path(conf).is_file()
                    and planner in scene_files()["planners"]):
                out = {"error": "save the scene first, and pick a planner"}
            else:
                name = f"{planner}_{Path(conf).stem}"
                out = {"token": spawn(["run", "--name", name, "--viz", "web",
                                       "--title", f"./le run {planner} {conf} --viz  (scene editor)", "--",
                                       f"--config={conf}", f"--planner={planner}"])}
        else:
            return await respond(writer, "404 Not Found", b'{"error": "no such page"}', "application/json")
    except (OSError, ValueError, KeyError, IndexError) as e:
        out = {"error": f"{type(e).__name__}: {e}"}
    await respond(writer, "200 OK", json.dumps(out).encode(), "application/json")


# ------------------------------------------------------------------ http ----

async def respond(writer, status: str, body: bytes, ctype="text/html; charset=utf-8", extra=()):
    head = [f"HTTP/1.1 {status}", f"Content-Type: {ctype}", f"Content-Length: {len(body)}",
            "Cache-Control: no-store", "Connection: close", *extra]
    writer.write(("\r\n".join(head) + "\r\n\r\n").encode() + body)
    await writer.drain()


async def redirect(writer, location: str):
    await respond(writer, "302 Found", b"", extra=[f"Location: {location}"])


def dechunk(body: bytes) -> bytes:
    out, i = b"", 0
    while True:
        j = body.index(b"\r\n", i)
        size = int(body[i:j].split(b";")[0], 16)
        if size == 0:
            return out
        out += body[j + 2:j + 2 + size]
        i = j + 2 + size + 2


async def proxy_asset(writer, port: int, path: str):
    """GET `path` from the run's viewer web server and return it to the browser."""
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write(f"GET {path} HTTP/1.0\r\nHost: 127.0.0.1:{port}\r\nConnection: close\r\n\r\n".encode())
    await w.drain()
    raw = await r.read()
    w.close()
    head, _, body = raw.partition(b"\r\n\r\n")
    lines = head.decode("latin-1").split("\r\n")
    status = lines[0].split(" ", 1)[1] if " " in lines[0] else "502 Bad Gateway"
    headers = [l for l in lines[1:] if l.split(":", 1)[0].strip().lower()
               not in ("content-length", "connection", "transfer-encoding", "cache-control")]
    if any(l.lower().startswith("transfer-encoding:") and "chunked" in l.lower() for l in lines[1:]):
        body = dechunk(body)
    if path in ("/", "/index.html"):
        for pattern in STRIP:
            body = pattern.sub(b"", body)
    out = [f"HTTP/1.1 {status}", *headers, f"Content-Length: {len(body)}", "Cache-Control: no-store",
           "Connection: close"]
    writer.write(("\r\n".join(out) + "\r\n\r\n").encode("latin-1") + body)
    await writer.drain()


async def pipe(reader, writer):
    try:
        while data := await reader.read(65536):
            writer.write(data)
            await writer.drain()
    except (ConnectionError, asyncio.IncompleteReadError):
        pass
    finally:
        writer.close()


async def proxy_websocket(reader, writer, port: int, head_lines: list, name: str):
    """Hands the browser's WebSocket upgrade to the run's viewer, then copies bytes both ways."""
    r, w = await asyncio.open_connection("127.0.0.1", port)
    VIEWERS[name] = VIEWERS.get(name, 0) + 1
    method, _, version = head_lines[0].split(" ", 2)
    lines = [f"{method} / {version}"]
    for l in head_lines[1:]:
        if l.lower().startswith("host:"):
            l = f"Host: 127.0.0.1:{port}"
        elif l.lower().startswith("origin:"):
            continue
        lines.append(l)
    try:
        w.write(("\r\n".join(lines) + "\r\n\r\n").encode("latin-1"))
        await w.drain()
        await asyncio.gather(pipe(r, writer), pipe(reader, w))
    finally:
        VIEWERS[name] -= 1
        LAST_SEEN[name] = time.time()


async def read_body(reader, lines: list) -> bytes:
    length = next((int(l.split(":", 1)[1]) for l in lines[1:] if l.lower().startswith("content-length:")), 0)
    return await reader.readexactly(min(length, 10_000_000)) if length else b""


async def handle(reader, writer):
    try:
        head = await reader.readuntil(b"\r\n\r\n")
        lines = head.decode("latin-1").rstrip("\r\n").split("\r\n")
        method, target = lines[0].split(" ")[:2]
        host = next((l.split(":", 1)[1].strip() for l in lines[1:] if l.lower().startswith("host:")), "localhost")
        url = urlsplit(target)
        path, query = url.path, parse_qs(url.query)
        if path in ("", "/"):
            return await respond(writer, "200 OK", index_page())
        if path == "/api/runs":
            return await respond(writer, "200 OK", json.dumps(list(live_runs().values())).encode(), "application/json")
        if path == "/api/saved":
            return await respond(writer, "200 OK", json.dumps(saved_runs()).encode(), "application/json")
        if path == "/api/open" and method == "POST":
            name = query.get("run", [""])[0]
            rrd = SAVED / name / "recording.rrd"
            out = {"token": spawn(["view", "--name", name, str(rrd)])} if NAME.match(name) and rrd.is_file() \
                else {"error": f"the run {name} has no recording"}
            return await respond(writer, "200 OK", json.dumps(out).encode(), "application/json")
        if path == "/api/spawn":
            out = spawn_state(query.get("token", [""])[0])
            return await respond(writer, "200 OK", json.dumps(out).encode(), "application/json")
        if path == "/edit" or path.startswith("/edit/"):
            return await editor(writer, method, path, query, await read_body(reader, lines))
        name, _, rest = path.lstrip("/").partition("/")
        run = live_runs().get(name) if NAME.match(name) else None
        rest = "/" + rest
        if run is None or "trace" in run:
            # The viewer: of a run that plans (its trace grows), or of a saved run.
            trace = Path(run["trace"]) if run else saved_trace(name)
            if not NAME.match(name) or not trace.is_file():
                return await respond(writer, "404 Not Found", gone_page(name))
            if path == f"/{name}":
                return await redirect(writer, f"/{quote(name)}/")
            if rest == "/":
                return await respond(writer, "200 OK", VIEWER.read_bytes())
            if rest == "/trace":
                LAST_SEEN[name] = time.time()
                start = max(0, int(query.get("from", ["0"])[0] or 0))
                return await send_trace(writer, trace, start, run is not None)
            if rest == "/control" and run is not None:
                cmd = "status"
                if method == "POST":
                    cmd = query.get("cmd", ["status"])[0]
                    if cmd == "step":
                        cmd += " " + str(max(1, int(query.get("n", ["1"])[0] or 1)))
                status, body = await control(run, cmd)
                return await respond(writer, status, body, "application/json")
            return await respond(writer, "404 Not Found", b"{}", "application/json")
        if rest == "/ws":
            return await proxy_websocket(reader, writer, run["ws_port"], lines, name)
        if rest == "/control":
            cmd = "status"
            if method == "POST":
                cmd = query.get("cmd", ["status"])[0]
                if cmd == "step":
                    cmd += " " + str(max(1, int(query.get("n", ["1"])[0] or 1)))
            status, body = await control(run, cmd)
            return await respond(writer, status, body, "application/json")
        if path == f"/{name}":
            return await redirect(writer, f"/{quote(name)}/")
        if rest == "/":
            return await respond(writer, "200 OK", run_page(name))
        if rest == "/viewer/" and "url" not in query:
            # The viewer page reads its data address from ?url=; point it back at us.
            return await redirect(writer, f"/{quote(name)}/viewer/?url=ws://{host}/{quote(name)}/ws")
        if rest.startswith("/viewer/"):
            rest = rest[len("/viewer"):]
        return await proxy_asset(writer, run["http_port"], rest)
    except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, ConnectionError, IndexError, ValueError):
        pass
    except OSError as e:  # the viewer went away mid-request
        try:
            await respond(writer, "502 Bad Gateway", page("viewer", f"<p>The viewer did not answer: {html.escape(str(e))}</p>"))
        except ConnectionError:
            pass
    finally:
        writer.close()


async def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--port", type=int, default=9090)
    args = p.parse_args()
    RUNS.mkdir(parents=True, exist_ok=True)
    server = await asyncio.start_server(handle, "0.0.0.0", args.port)
    print(f"le_gateway: serving http://localhost:{args.port}/ (runs registered in {RUNS})", flush=True)
    sweeper = asyncio.create_task(sweep())  # keep a reference: the loop holds tasks weakly
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: os._exit(0))
    asyncio.run(main())
