#!/usr/bin/env python3
"""
Greenlight OS — Persistent Bench Flight-Recorder Collector Daemon.

- UDP :5514 — mirrors live CMU flight-recorder JSON lines into <data-dir>/live.ndjson
- TCP :5515 — receives auto-triggered & manually bookmarked incident bundles (incident.json, events.glrec,
              snapshot.txt, video.glvid) from the CMU, immediately runs scripts/glrec-report.py to generate
              the interactive HTML waterfall + touch-overlaid MP4, and updates <data-dir>/index.html.

Configure output root via `GREENLIGHT_RECORDER_DIR` or `--dir` (default: `<repo>/dist/recorder`).
"""

import argparse
import json
import os
import socket
import struct
import subprocess
import threading
import time
from pathlib import Path

REPO_DIR = Path(__file__).resolve().parent.parent
DEFAULT_ROOT = Path(
    os.path.expanduser(
        os.environ.get("GREENLIGHT_RECORDER_DIR", str(REPO_DIR / "dist" / "recorder"))
    )
)
ROOT = DEFAULT_ROOT
INCIDENTS = ROOT / "incidents"
REPORT_SCRIPT = Path(__file__).resolve().parent / "glrec-report.py"
_INDEX_LOCK = threading.Lock()


def rebuild_index():
    with _INDEX_LOCK:
        INCIDENTS.mkdir(parents=True, exist_ok=True)
        rows = []
        dirs = sorted(
            [d for d in INCIDENTS.iterdir() if d.is_dir()],
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        for d in dirs[:100]:
            meta_p = d / "incident.json"
            reason, evs, vframes = "?", 0, 0
            if meta_p.exists():
                try:
                    m = json.loads(meta_p.read_text())
                    reason = m.get("reason", "?")
                    evs = m.get("events_captured", 0)
                    vframes = m.get("video_frames", 0)
                except Exception:
                    pass
            ts_str = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(d.stat().st_mtime))
            rows.append(
                f"<tr><td>{ts_str}</td><td><a href='incidents/{d.name}/'><code>{d.name}</code></a></td>"
                f"<td><code>{reason}</code></td><td>{evs}</td><td>{vframes}</td></tr>"
            )
        html = f"""<!doctype html>
<html><head><meta charset="utf-8"><title>Greenlight Flight Recorder — Bench Collector</title>
<style>
body {{ font-family:-apple-system,BlinkMacSystemFont,sans-serif; background:#0b0d10; color:#e5e7eb; max-width:1050px; margin:24px auto; padding:0 16px; }}
table {{ width:100%; border-collapse:collapse; font-size:14px; }}
th,td {{ border-bottom:1px solid #262b33; padding:8px 10px; text-align:left; }}
th {{ background:#14181f; color:#9ca3af; }}
a {{ color:#60a5fa; }}
</style></head><body>
<h1>Greenlight OS — Flight Recorder Incidents</h1>
<p>Live event stream: <a href="live.ndjson" download>live.ndjson</a> | Total captured incidents: <b>{len(dirs)}</b></p>
<table><tr><th>Captured</th><th>Incident</th><th>Trigger</th><th>Events</th><th>H.264 Frames</th></tr>
{''.join(rows) or '<tr><td colspan="5">No incidents captured yet. Trigger one via <code>glctl mark</code> or hold Favorites/Mute 1.5s!</td></tr>'}
</table></body></html>"""
        tmp_path = ROOT / f"index.html.tmp.{os.getpid()}.{threading.get_ident()}"
        tmp_path.write_text(html)
        os.replace(tmp_path, ROOT / "index.html")


def udp_loop(bind_host: str = "0.0.0.0", udp_port: int = 5514):
    ROOT.mkdir(parents=True, exist_ok=True)
    live_path = ROOT / "live.ndjson"
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((bind_host, udp_port))
    print(f"GLREC_COLLECTOR_UDP_READY: {bind_host}:{udp_port}", flush=True)
    f = open(live_path, "ab", buffering=0)
    written = 0
    while True:
        data, _ = sock.recvfrom(16384)
        if not data:
            continue
        f.write(data)
        if not data.endswith(b"\n"):
            f.write(b"\n")
        written += len(data)
        # Rotate live.ndjson at 32 MiB so disk stays bounded forever
        if written >= 32 * 1024 * 1024:
            f.close()
            try:
                live_path.rename(ROOT / "live.prev.ndjson")
            except OSError:
                pass
            f = open(live_path, "ab", buffering=0)
            written = 0


def recv_line(conn: socket.socket):
    buf = bytearray()
    while len(buf) < 512:
        ch = conn.recv(1)
        if not ch:
            return None
        if ch == b"\n":
            return buf.decode("utf-8", "replace").strip()
        buf.extend(ch)
    return None


def recv_exact(conn: socket.socket, n: int):
    buf = bytearray()
    while len(buf) < n:
        chunk = conn.recv(min(65536, n - len(buf)))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def handle_tcp_client(conn: socket.socket):
    try:
        conn.settimeout(15.0)
        magic = recv_line(conn)
        if magic != "GLINC1":
            return
        inc_id = recv_line(conn)
        if not inc_id or "/" in inc_id or ".." in inc_id:
            return
        inc_dir = INCIDENTS / inc_id
        inc_dir.mkdir(parents=True, exist_ok=True)
        while True:
            fname = recv_line(conn)
            if not fname or fname == "END":
                break
            if "/" in fname or ".." in fname:
                break
            hdr = recv_exact(conn, 8)
            if not hdr:
                break
            flen = struct.unpack("<Q", hdr)[0]
            if flen > 64 * 1024 * 1024:
                break
            payload = recv_exact(conn, flen)
            if payload is None:
                break
            (inc_dir / fname).write_bytes(payload)
        print(f"GLREC_COLLECTOR_RECEIVED: {inc_dir}", flush=True)
        subprocess.run(["python3", str(REPORT_SCRIPT), str(inc_dir)], check=False)
        rebuild_index()
    except Exception as e:
        print(f"GLREC_COLLECTOR_TCP_ERR: {e}", flush=True)
    finally:
        conn.close()


def tcp_loop(bind_host: str = "0.0.0.0", tcp_port: int = 5515):
    INCIDENTS.mkdir(parents=True, exist_ok=True)
    rebuild_index()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((bind_host, tcp_port))
    srv.listen(8)
    print(f"GLREC_COLLECTOR_TCP_READY: {bind_host}:{tcp_port}", flush=True)
    while True:
        conn, _ = srv.accept()
        threading.Thread(target=handle_tcp_client, args=(conn,), daemon=True).start()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Greenlight OS Flight Recorder Collector Daemon")
    ap.add_argument("--dir", type=Path, default=DEFAULT_ROOT, help="Output directory for live.ndjson & incidents/")
    ap.add_argument("--bind", default="0.0.0.0", help="Bind address (default: 0.0.0.0)")
    ap.add_argument("--udp-port", type=int, default=5514, help="UDP telemetry port (default: 5514)")
    ap.add_argument("--tcp-port", type=int, default=5515, help="TCP incident bundle port (default: 5515)")
    args = ap.parse_args()
    ROOT = args.dir.expanduser().resolve()
    INCIDENTS = ROOT / "incidents"
    t = threading.Thread(target=udp_loop, args=(args.bind, args.udp_port), daemon=True)
    t.start()
    tcp_loop(args.bind, args.tcp_port)
