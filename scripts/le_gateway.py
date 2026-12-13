#!/usr/bin/env python3
"""Viewer gateway: one web address for every live `./le run --viz`.

  http://localhost:9090/            the runs that are alive, with links
  http://localhost:9090/<name>/     the Rerun web viewer of run <name>

Each run starts its own Rerun viewer server (`rerun --serve-web`, inside this
container, on free ports) and registers it with a file in RUNS (see
scripts/le_launch.py). This gateway forwards /<name>/ to that viewer's web page
and /<name>/ws to its data stream. A run whose launcher has exited is dropped
and its viewer stopped, so a link lives exactly as long as its run's command.

Standard library only. Runs in the `workspace` service (docker/compose.yaml).
"""

import argparse
import asyncio
import html
import json
import os
import re
import signal
import time
from pathlib import Path
from urllib.parse import parse_qs, quote, urlsplit

RUNS = Path(os.environ.get("LE_VIZ_RUNS", "/tmp/le_viz/runs"))
NAME = re.compile(r"^[A-Za-z0-9_.-]+$")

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


async def sweep():
    """Stops the viewers of runs that were killed, even if nobody visits."""
    while True:
        live_runs()
        await asyncio.sleep(2)


# ----------------------------------------------------------------- pages ----

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>{title}</title>{head}
<style>
 body {{ font: 15px/1.5 system-ui, sans-serif; margin: 2.5rem auto; max-width: 52rem; padding: 0 1rem; color: #1d1d1f; }}
 h1 {{ font-size: 1.3rem; }} a {{ color: #0b63ce; }} code {{ background: #f2f2f4; padding: .1rem .3rem; border-radius: 3px; }}
 table {{ border-collapse: collapse; width: 100%; }} td, th {{ text-align: left; padding: .45rem .6rem; border-bottom: 1px solid #e5e5ea; }}
 th {{ font-weight: 600; color: #6e6e73; font-size: .85rem; }} .muted {{ color: #6e6e73; }}
</style></head><body>{body}</body></html>"""


def page(title: str, body: str, refresh: bool = False) -> bytes:
    head = '<meta http-equiv="refresh" content="2">' if refresh else ""
    return PAGE.format(title=html.escape(title), head=head, body=body).encode()


def index_page() -> bytes:
    runs = sorted(live_runs().values(), key=lambda r: r["started"])
    if not runs:
        body = ('<h1>le_planners viewer</h1><p class="muted">No run is open. Start one with '
                "<code>./le run configs/coop.conf --viz</code>.</p>")
    else:
        rows = "".join(
            f'<tr><td><a href="/{quote(r["name"])}/">{html.escape(r["name"])}</a></td>'
            f'<td><code>{html.escape(r.get("title", ""))}</code></td>'
            f'<td class="muted">{time.strftime("%H:%M:%S", time.localtime(r["started"]))}</td></tr>'
            for r in runs)
        body = ("<h1>le_planners viewer</h1><table><tr><th>Run</th><th>Command</th><th>Started</th></tr>"
                f"{rows}</table><p class=\"muted\">A link lives until its command ends (Ctrl-C).</p>")
    return page("le_planners viewer", body, refresh=True)


def gone_page(name: str) -> bytes:
    return page(name, f'<h1>{html.escape(name)}</h1><p>This run is not open: it ended, or it never started.</p>'
                      '<p><a href="/">Open runs</a></p>', refresh=True)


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


async def proxy_websocket(reader, writer, port: int, head_lines: list):
    """Hands the browser's WebSocket upgrade to the run's viewer, then copies bytes both ways."""
    r, w = await asyncio.open_connection("127.0.0.1", port)
    method, _, version = head_lines[0].split(" ", 2)
    lines = [f"{method} / {version}"]
    for l in head_lines[1:]:
        if l.lower().startswith("host:"):
            l = f"Host: 127.0.0.1:{port}"
        elif l.lower().startswith("origin:"):
            continue
        lines.append(l)
    w.write(("\r\n".join(lines) + "\r\n\r\n").encode("latin-1"))
    await w.drain()
    await asyncio.gather(pipe(r, writer), pipe(reader, w))


async def handle(reader, writer):
    try:
        head = await reader.readuntil(b"\r\n\r\n")
        lines = head.decode("latin-1").rstrip("\r\n").split("\r\n")
        target = lines[0].split(" ")[1]
        host = next((l.split(":", 1)[1].strip() for l in lines[1:] if l.lower().startswith("host:")), "localhost")
        url = urlsplit(target)
        path = url.path
        if path in ("", "/"):
            return await respond(writer, "200 OK", index_page())
        if path == "/api/runs":
            return await respond(writer, "200 OK", json.dumps(list(live_runs().values())).encode(), "application/json")
        name, _, rest = path.lstrip("/").partition("/")
        run = live_runs().get(name) if NAME.match(name) else None
        if run is None:
            return await respond(writer, "404 Not Found", gone_page(name))
        rest = "/" + rest
        if rest == "/ws":
            return await proxy_websocket(reader, writer, run["ws_port"], lines)
        if path == f"/{name}" or (rest == "/" and "url" not in parse_qs(url.query)):
            # The viewer page reads its data address from ?url=; point it back at us.
            return await redirect(writer, f"/{quote(name)}/?url=ws://{host}/{quote(name)}/ws")
        return await proxy_asset(writer, run["http_port"], rest)
    except (asyncio.IncompleteReadError, asyncio.LimitOverrunError, ConnectionError, IndexError):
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
