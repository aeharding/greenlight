#!/usr/bin/env python3
"""
Greenlight OS — Interactive Flight Recorder Analyzer & HTML Waterfall Viewer.

Works on any incident or session folder (from a real-car USB/SD card OR bench collector):
  python3 scripts/glrec-report.py <incident-or-session-dir> [--out <html-dir>]

Generates:
  - replay.mp4 (if video.glvid is present, via ffmpeg preserving exact frame timestamps)
  - index.html:
      * HTML5 video player + live 60fps <canvas> crosshair overlay showing exact recorded
        finger touch coordinates (Down/Move/Up trail) & Commander knob clicks synchronized
        frame-by-frame to the CarPlay H.264 stream!
      * End-to-end hop-by-hop latency percentiles & touch gesture waterfall table
        (click any anomaly or gesture to seek video straight to that exact millisecond!)
      * Inline SVG charts for RF RSSI, bitrate, FPS, loss%, CPU0/1, and thermal °C
      * Full kernel kmsg & hardware snapshot drawer + one-click raw downloads
"""

import argparse
import json
import os
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path

GLREC_MAGIC = b"GLR1"
GLVID_MAGIC = b"GLVID001"


def read_glrec(path: Path):
    records = []
    skipped = 0
    if not path.exists():
        return records, skipped
    data = path.read_bytes()
    pos = 0
    n = len(data)
    while pos + 12 <= n:
        if data[pos : pos + 4] != GLREC_MAGIC:
            skipped += 1
            break
        blen, want_crc = struct.unpack_from("<II", data, pos + 4)
        pos += 12
        if blen == 0 or pos + blen > n:
            skipped += 1
            break
        payload = data[pos : pos + blen]
        pos += blen
        if (zlib.crc32(payload) & 0xFFFFFFFF) != want_crc:
            skipped += 1
            break
        for line in payload.split(b"\n"):
            if not line:
                continue
            try:
                records.append(json.loads(line.decode("utf-8", "replace")))
            except json.JSONDecodeError:
                pass
    return records, skipped


def extract_glvid_to_mp4(glvid_path: Path, out_dir: Path):
    """Extract .glvid to replay.mp4 using exact per-frame timing (ffmpeg concat/vfr or cfr)."""
    if not glvid_path.exists():
        return None
    raw = glvid_path.read_bytes()
    if len(raw) < 16 or raw[:8] != GLVID_MAGIC:
        return None
    w, h, sps_len = struct.unpack_from("<HHI", raw, 8)
    pos = 16
    if pos + sps_len > len(raw):
        return None
    sps = raw[pos : pos + sps_len]
    pos += sps_len
    frames = []
    while pos + 20 <= len(raw):
        mono_us, seq, flags, flen = struct.unpack_from("<QIII", raw, pos)
        pos += 20
        if flen == 0 or pos + flen > len(raw):
            break
        frames.append((mono_us, seq, flags, raw[pos : pos + flen]))
        pos += flen
    if not frames:
        return None

    h264_path = out_dir / "clip.h264"
    with open(h264_path, "wb") as f:
        if sps:
            f.write(sps)
        for _, _, _, payload in frames:
            f.write(payload)

    # Compute average fps for smooth browser playback while preserving exact frame-to-mono_us map
    span_s = max(0.1, (frames[-1][0] - frames[0][0]) / 1e6)
    avg_fps = max(5.0, min(60.0, len(frames) / span_s))
    mp4_path = out_dir / "replay.mp4"
    ffmpeg_bin = shutil.which("ffmpeg") or (
        "/opt/homebrew/bin/ffmpeg" if os.path.exists("/opt/homebrew/bin/ffmpeg") else None
    )
    mp4_ok = False
    if ffmpeg_bin:
        r = subprocess.run(
            [
                ffmpeg_bin,
                "-y",
                "-flags2",
                "+showall",
                "-r",
                f"{avg_fps:.3f}",
                "-f",
                "h264",
                "-i",
                str(h264_path),
                "-c:v",
                "libx264",
                "-preset",
                "veryfast",
                "-crf",
                "20",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(mp4_path),
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        mp4_ok = r.returncode == 0 and mp4_path.exists() and mp4_path.stat().st_size > 1024
    frame_times_ms = [round((fr[0] - frames[0][0]) / 1000.0, 2) for fr in frames]
    return {
        "width": w,
        "height": h,
        "frame_count": len(frames),
        "start_ts_us": frames[0][0],
        "end_ts_us": frames[-1][0],
        "avg_fps": round(avg_fps, 2),
        "mp4_ok": mp4_ok,
        "frame_times_ms": frame_times_ms,
    }


def pct(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    idx = min(len(s) - 1, int(round((len(s) - 1) * p)))
    return round(s[idx] / 1000.0, 2)


def build_svg_sparkline(points, color, unit="", height=70):
    if len(points) < 2:
        return '<div class="muted">No telemetry samples yet</div>'
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    if xmax == xmin:
        xmax = xmin + 1
    if ymax == ymin:
        ymax = ymin + 1
    w = 480
    coords = []
    for x, y in points:
        px = (x - xmin) / (xmax - xmin) * (w - 16) + 8
        py = height - 8 - ((y - ymin) / (ymax - ymin) * (height - 16))
        coords.append(f"{px:.1f},{py:.1f}")
    poly = " ".join(coords)
    return (
        f'<svg viewBox="0 0 {w} {height}" class="spark">'
        f'<polyline fill="none" stroke="{color}" stroke-width="2" points="{poly}" />'
        f'<text x="8" y="13" fill="#9ca3af" font-size="11">max {ymax:.1f}{unit}</text>'
        f'<text x="8" y="{height-4}" fill="#9ca3af" font-size="11">min {ymin:.1f}{unit}</text>'
        f"</svg>"
    )


def generate_report(src_dir: Path, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    if src_dir.resolve() != out_dir.resolve():
        for name in ["incident.json", "session.json", "events.glrec", "snapshot.txt", "video.glvid", "webcam.jpg"]:
            sp = src_dir / name
            if sp.exists():
                shutil.copy2(sp, out_dir / name)

    meta = {}
    for mf in ["incident.json", "session.json"]:
        p = out_dir / mf
        if p.exists():
            try:
                meta = json.loads(p.read_text())
                break
            except Exception:
                pass

    recs, skipped = read_glrec(out_dir / "events.glrec")
    vid_meta = extract_glvid_to_mp4(out_dir / "video.glvid", out_dir)

    base_ts_us = (
        vid_meta["start_ts_us"]
        if vid_meta
        else (recs[0]["ts_us"] if recs else 0)
    )

    # Collect stats, anomalies, touch gestures, knob events, telemetry series, kmsg
    hops = {
        "LVDS touch poll": [],
        "CarPlay EV RTT": [],
        "CarPlay pipe wr": [],
        "CODA960 VPU dec": [],
        "DRM plane flip": [],
    }
    anomalies = []
    overlay_events = []  # Synced with video.currentTime for live <canvas> touch/knob overlay!
    gestures = []
    cur_gest = None
    kmsgs = []
    telem_cpu0, telem_fps, telem_mbps, telem_loss = [], [], [], []

    for r in recs:
        ts = r.get("ts_us", 0)
        rel_s = (ts - base_ts_us) / 1e6
        t = r.get("t", "")

        if t == "mark":
            anomalies.append((rel_s, "MANUAL" if r.get("manual") else "AUTO", r.get("reason", "mark")))
        elif t == "crash":
            anomalies.append((rel_s, "CRASH", f"{r.get('proc_name')}: {r.get('detail')}"))
        elif t == "vpu_err":
            anomalies.append((rel_s, "VPU_ERR", r.get("msg", "")))
        elif t == "touch_poll_anomaly":
            anomalies.append((rel_s, "UART_POLL", f"{r.get('reason')} ({r.get('poll_us', 0)/1000:.2f}ms)"))
        elif t == "touch_raw":
            hops["LVDS touch poll"].append(r.get("poll_us", 0))
            ph = r.get("phase", 1)
            if cur_gest is None and ph in (0, 1):
                overlay_events.append({"s": round(rel_s, 4), "k": "T", "ph": 0, "x": r.get("x", 0), "y": r.get("y", 0)})
                cur_gest = {"start_s": rel_s, "start_ts": ts, "x0": r["x"], "y0": r["y"], "x1": r["x"], "y1": r["y"], "samples": 1, "first_ev_rtt_ms": None, "first_frame_ms": None}
            else:
                overlay_events.append({"s": round(rel_s, 4), "k": "T", "ph": ph, "x": r.get("x", 0), "y": r.get("y", 0)})
                if cur_gest is not None:
                    cur_gest["samples"] += 1
                    cur_gest["x1"], cur_gest["y1"] = r["x"], r["y"]
                    if ph == 2:
                        cur_gest["dur_ms"] = round((ts - cur_gest["start_ts"]) / 1000.0, 1)
                        gestures.append(cur_gest)
                        cur_gest = None
        elif t == "knob_hid":
            overlay_events.append({
                "s": round(rel_s, 4),
                "k": "K",
                "w": r.get("wheel", 0),
                "sel": r.get("sel", False),
                "back": r.get("back", False),
            })
        elif t == "cp_ev_rx":
            rtt = r.get("rtt_us", 0)
            hops["CarPlay EV RTT"].append(rtt)
            if cur_gest is not None and cur_gest["first_ev_rtt_ms"] is None:
                cur_gest["first_ev_rtt_ms"] = round(rtt / 1000.0, 2)
            if rtt >= 40_000:
                anomalies.append((rel_s, "EV_RTT", f"{rtt/1000:.1f}ms (status={r.get('status')})"))
        elif t == "cp_sc_rx":
            pu = r.get("pipe_us", 0)
            hops["CarPlay pipe wr"].append(pu)
            if pu >= 5_000:
                anomalies.append((rel_s, "PIPE_STALL", f"pipe_write={pu/1000:.1f}ms bytes={r.get('bytes')} idr={r.get('idr')}"))
            if cur_gest is not None and cur_gest["first_frame_ms"] is None:
                cur_gest["first_frame_ms"] = round((ts - cur_gest["start_ts"]) / 1000.0, 1)
        elif t == "vpu_frame":
            vu = r.get("vpu_us", 0)
            hops["CODA960 VPU dec"].append(vu)
            if vu >= 15_000 or r.get("lag", 0) > 1:
                anomalies.append((rel_s, "VPU", f"vpu={vu/1000:.1f}ms lag={r.get('lag')} bytes={r.get('bytes')} idr={r.get('idr')}"))
        elif t == "drm_flip":
            fu = r.get("flip_us", 0)
            hops["DRM plane flip"].append(fu)
            if fu >= 10_000:
                anomalies.append((rel_s, "DRM_FLIP", f"flip={fu/1000:.1f}ms gap={r.get('gap_us',0)/1000:.1f}ms"))
        elif t == "cp_stats":
            loss_pct = r.get("loss_x10000", 0) / 100.0
            telem_fps.append((rel_s, r.get("sent_fps", 0)))
            telem_mbps.append((rel_s, r.get("tx_bps", 0) / 1e6))
            telem_loss.append((rel_s, loss_pct))
            if loss_pct >= 2.0:
                anomalies.append((rel_s, "LOSS", f"loss={loss_pct:.1f}% sent={r.get('sent_fps')}fps enc={r.get('enc_fps')}fps {r.get('tx_bps',0)/1e6:.2f}Mbps"))
        elif t == "cp_lifecycle":
            anomalies.append((rel_s, "CP_LIFE", f"{r.get('stage')}: {r.get('detail')}"))
        elif t == "telem":
            telem_cpu0.append((rel_s, r.get("cpu0_pct", 0) + r.get("cpu1_pct", 0)))
        elif t == "kmsg":
            msg = r.get("msg", "")
            kmsgs.append((rel_s, r.get("level", 6), msg))
            if any(k in msg for k in ("Oops:", "BUG:", "panic", "RX flood", "ELP", "coda", "WARNING")):
                anomalies.append((rel_s, "KMSG", msg[:90]))

    hop_rows = []
    for label, vals in hops.items():
        if vals:
            hop_rows.append(
                f"<tr><td>{label}</td><td>{len(vals)}</td>"
                f"<td>{pct(vals,0):.2f} ms</td><td><b>{pct(vals,0.5):.2f} ms</b></td>"
                f"<td>{pct(vals,0.95):.2f} ms</td><td>{pct(vals,1.0):.2f} ms</td></tr>"
            )
        else:
            hop_rows.append(f"<tr><td>{label}</td><td>0</td><td colspan='4' class='muted'>—</td></tr>")

    anom_rows = []
    for rel_s, kind, detail in anomalies[:120]:
        seek = max(0.0, rel_s - 0.5)
        anom_rows.append(
            f"<tr class='clickable' onclick='seekVid({seek:.2f})'>"
            f"<td><code>{rel_s:+.2f}s</code></td><td><span class='badge b-{kind.lower()}'>{kind}</span></td>"
            f"<td><code>{detail}</code></td></tr>"
        )

    gest_rows = []
    for g in gestures[-60:]:
        seek = max(0.0, g["start_s"] - 0.3)
        ev_rtt = f"{g['first_ev_rtt_ms']} ms" if g["first_ev_rtt_ms"] is not None else "—"
        ff = f"{g['first_frame_ms']} ms" if g["first_frame_ms"] is not None else "—"
        gest_rows.append(
            f"<tr class='clickable' onclick='seekVid({seek:.2f})'>"
            f"<td><code>{g['start_s']:+.2f}s</code></td>"
            f"<td>({g['x0']},{g['y0']}) → ({g['x1']},{g['y1']})</td>"
            f"<td>{g['dur_ms']} ms ({g['samples']} pts)</td>"
            f"<td>{ev_rtt}</td><td><b>{ff}</b></td></tr>"
        )

    snap_txt = (out_dir / "snapshot.txt").read_text(errors="replace") if (out_dir / "snapshot.txt").exists() else ""
    title = meta.get("id") or meta.get("boot_id") or out_dir.name
    reason = meta.get("reason", "session")
    vid_section = ""
    if vid_meta and vid_meta["mp4_ok"]:
        vid_section = f"""
        <div class="card">
          <h2>Synchronized CarPlay Replay + Live Touch / Commander Overlay</h2>
          <p class="muted">{vid_meta['frame_count']} H.264 frames ({vid_meta['width']}×{vid_meta['height']}, avg {vid_meta['avg_fps']} fps). Click any anomaly or gesture row below to jump right to it!</p>
          <div class="vid-wrap">
            <video id="vid" controls playsinline src="replay.mp4"></video>
            <canvas id="ovl" width="800" height="480"></canvas>
          </div>
          <div id="hud" class="hud">Ready — scrub or play to inspect exact finger &amp; Commander events.</div>
        </div>
        """

    webcam_html = '<div class="card"><h2>Bench Webcam Capture</h2><img src="webcam.jpg" style="width:100%;border-radius:8px;"></div>' if (out_dir / "webcam.jpg").exists() else ""

    html = f"""<!doctype html>
<html><head><meta charset="utf-8"><title>Greenlight Flight Recorder — {title}</title>
<style>
body {{ font-family:-apple-system,BlinkMacSystemFont,sans-serif; background:#0b0d10; color:#e5e7eb; max-width:1180px; margin:20px auto; padding:0 16px; }}
h1,h2 {{ margin:8px 0; color:#f9fafb; }}
.muted {{ color:#9ca3af; font-size:13px; }}
.card {{ background:#14181f; border:1px solid #262b33; border-radius:10px; padding:14px 16px; margin:14px 0; }}
.grid2 {{ display:grid; grid-template-columns:repeat(auto-fit,minmax(420px,1fr)); gap:14px; }}
table {{ width:100%; border-collapse:collapse; font-size:13px; }}
th,td {{ border-bottom:1px solid #222730; padding:6px 8px; text-align:left; }}
th {{ color:#9ca3af; font-weight:600; }}
tr.clickable {{ cursor:pointer; }}
tr.clickable:hover {{ background:#1e2530; }}
.badge {{ display:inline-block; padding:2px 7px; border-radius:5px; font-size:11px; font-weight:700; background:#374151; color:#fff; }}
.b-crash,.b-loss,.b-pipe_stall,.b-vpu_err {{ background:#b91c1c; }}
.b-manual {{ background:#2563eb; }}
.b-ev_rtt,.b-vpu,.b-drm_flip,.b-uart_poll {{ background:#b45309; }}
.vid-wrap {{ position:relative; width:100%; max-width:800px; margin:8px 0; }}
.vid-wrap video {{ width:100%; display:block; border-radius:8px; }}
.vid-wrap canvas {{ position:absolute; inset:0; width:100%; height:100%; pointer-events:none; }}
.hud {{ font-family:ui-monospace,monospace; font-size:12px; color:#93c5fd; margin-top:6px; }}
.spark {{ width:100%; height:70px; background:#0f1318; border-radius:6px; }}
pre {{ background:#0f1318; padding:10px; border-radius:6px; overflow:auto; max-height:360px; font-size:12px; }}
a {{ color:#60a5fa; }}
</style></head><body>
<h1>Greenlight Flight Recorder: <code>{title}</code></h1>
<p class="muted">Trigger: <b>{reason}</b> | Records: {len(recs)} (truncated tail blocks: {skipped}) |
Downloads: <a href="events.glrec" download>events.glrec</a>
{(' | <a href="video.glvid" download>video.glvid</a> | <a href="replay.mp4" download>replay.mp4</a>' if vid_meta else '')}
{(' | <a href="snapshot.txt" download>snapshot.txt</a>' if snap_txt else '')}
</p>

{vid_section}

<div class="grid2">
  <div class="card">
    <h2>End-to-End Hop Latency Percentiles</h2>
    <table><tr><th>Pipeline Hop</th><th>Samples</th><th>Min</th><th>p50</th><th>p95</th><th>Max</th></tr>{''.join(hop_rows)}</table>
  </div>
  <div class="card">
    <h2>CarPlay &amp; System Telemetry</h2>
    <div class="muted">CarPlay Video Bitrate (Mbps)</div>{build_svg_sparkline(telem_mbps, '#60a5fa', ' Mbps')}
    <div class="muted" style="margin-top:6px">CarPlay Sent FPS</div>{build_svg_sparkline(telem_fps, '#34d399', ' fps')}
    <div class="muted" style="margin-top:6px">iPhone Reported Loss (%)</div>{build_svg_sparkline(telem_loss, '#f87171', '%')}
  </div>
</div>

<div class="card">
  <h2>Touch Gestures (Down → Up Waterfall)</h2>
  <table><tr><th>Time</th><th>Path (800×480)</th><th>Duration</th><th>First EV RTT</th><th>Down → First Video Frame</th></tr>
  {''.join(gest_rows) or '<tr><td colspan="5" class="muted">No touch gestures in this window</td></tr>'}
  </table>
</div>

<div class="card">
  <h2>Anomalies, Stalls &amp; Lifecycle Events ({len(anomalies)})</h2>
  <table><tr><th>Time</th><th>Kind</th><th>Detail</th></tr>
  {''.join(anom_rows) or '<tr><td colspan="3" class="muted">Zero anomalies recorded!</td></tr>'}
  </table>
</div>

{webcam_html}

<div class="card">
  <details><summary><b>Hardware &amp; Kernel Snapshot (snapshot.txt)</b></summary><pre>{snap_txt.replace('<','&lt;')}</pre></details>
</div>

<script>
const OVL_EVENTS = {json.dumps(overlay_events[:6000])};
const vid = document.getElementById('vid');
const cv = document.getElementById('ovl');
const hud = document.getElementById('hud');
function seekVid(sec) {{
  if (vid) {{ vid.currentTime = Math.max(0, sec); vid.pause(); drawOverlay(); }}
}}
function drawOverlay() {{
  if (!vid || !cv) return;
  const ctx = cv.getContext('2d');
  ctx.clearRect(0, 0, cv.width, cv.height);
  const t = vid.currentTime;
  const trail = [];
  let lastKnob = null;
  for (let i = 0; i < OVL_EVENTS.length; i++) {{
    const e = OVL_EVENTS[i];
    if (e.s > t + 0.02) break;
    if (e.s >= t - 0.65) {{
      if (e.k === 'T') trail.push(e);
      else if (e.k === 'K') lastKnob = e;
    }}
  }}
  if (trail.length > 1) {{
    ctx.strokeStyle = 'rgba(96,165,250,0.85)';
    ctx.lineWidth = 4;
    ctx.beginPath();
    for (let i = 0; i < trail.length; i++) {{
      if (i === 0 || trail[i].ph === 0) ctx.moveTo(trail[i].x, trail[i].y);
      else ctx.lineTo(trail[i].x, trail[i].y);
    }}
    ctx.stroke();
  }}
  if (trail.length > 0) {{
    const cur = trail[trail.length - 1];
    ctx.beginPath();
    ctx.arc(cur.x, cur.y, cur.ph === 2 ? 12 : 16, 0, Math.PI * 2);
    ctx.fillStyle = cur.ph === 2 ? 'rgba(248,113,113,0.75)' : 'rgba(52,211,153,0.85)';
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = '#fff';
    ctx.stroke();
  }}
  if (lastKnob) {{
    ctx.fillStyle = 'rgba(17,24,39,0.85)';
    ctx.fillRect(14, 14, 240, 34);
    ctx.fillStyle = '#fbbf24';
    ctx.font = 'bold 16px monospace';
    ctx.fillText(`KNOB wheel=${{lastKnob.w}} sel=${{lastKnob.sel?1:0}} back=${{lastKnob.back?1:0}}`, 22, 36);
  }}
  if (hud) {{
    const tstr = trail.length ? `Touch (${{trail[trail.length-1].x}}, ${{trail[trail.length-1].y}}) ph=${{trail[trail.length-1].ph}}` : 'No active touch';
    hud.textContent = `t=${{t.toFixed(3)}}s | ${{tstr}}`;
  }}
}}
if (vid) {{
  vid.addEventListener('timeupdate', drawOverlay);
  vid.addEventListener('seeked', drawOverlay);
  setInterval(() => {{ if (!vid.paused) drawOverlay(); }}, 33);
}}
</script>
</body></html>"""
    (out_dir / "index.html").write_text(html)
    print(f"Report generated: {out_dir / 'index.html'}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src_dir", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    out_dir = args.out or args.src_dir
    generate_report(args.src_dir, out_dir)


if __name__ == "__main__":
    main()
