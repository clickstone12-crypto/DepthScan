"""DepthScan server: receives depth frames from the iPhone app and serves the web viewer.

Run:  python server.py   (or run.bat on Windows)
Then open http://localhost:8765 on this computer and type one of the printed
addresses into the iPhone app.
"""

import asyncio
import io
import json
import os
import shutil
import socket
import struct
import subprocess
import threading
import time
from datetime import datetime

import numpy as np
from aiohttp import WSMsgType, web
from PIL import Image

from recon import Reconstructor

PORT = int(os.environ.get("DEPTHSCAN_PORT", "8765"))
HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "static")
SCANS = os.path.join(HERE, "scans")
os.makedirs(SCANS, exist_ok=True)

recon = Reconstructor()
viewers = set()
phones = set()
loop = None

# Newest frame waiting for the worker. Older ones get dropped so we never lag behind.
latest = {"frame": None}
latest_cv = threading.Condition()


# ---------- helpers ----------

def parse_frame(buf):
    """Packet: b'DSCN' | uint32 LE header length | JSON header | depth uint16 | JPEG."""
    if len(buf) < 8 or buf[:4] != b"DSCN":
        raise ValueError("not a DepthScan frame")
    (hlen,) = struct.unpack_from("<I", buf, 4)
    header = json.loads(buf[8:8 + hlen].decode("utf-8"))
    off = 8 + hlen
    w, h = int(header["width"]), int(header["height"])
    dbytes = int(header.get("depthBytes", w * h * 2))
    depth = np.frombuffer(buf, dtype="<u2", count=w * h, offset=off).reshape(h, w)
    off += dbytes
    jpeg = buf[off:off + int(header.get("jpegBytes", len(buf) - off))]
    if jpeg:
        img = Image.open(io.BytesIO(jpeg)).convert("RGB")
        if img.size != (w, h):
            img = img.resize((w, h), Image.BILINEAR)
        rgb = np.asarray(img, dtype=np.uint8)
    else:
        rgb = np.full((h, w, 3), 180, np.uint8)
    return header, depth.astype(np.uint16), rgb


def _turbo_lut():
    # Polynomial approximation of the Turbo colormap.
    t = np.linspace(0, 1, 256)
    r = 0.13572138 + t * (4.6153926 + t * (-42.66032258 + t * (132.13108234 + t * (-152.94239396 + t * 59.28637943))))
    g = 0.09140261 + t * (2.19418839 + t * (4.84296658 + t * (-14.18503333 + t * (4.27729857 + t * 2.82956604))))
    b = 0.1066733 + t * (12.64194608 + t * (-60.58204836 + t * (110.36276771 + t * (-89.90310912 + t * 27.34824973))))
    return (np.clip(np.stack([r, g, b], 1), 0, 1) * 255).astype(np.uint8)


TURBO = _turbo_lut()


def depth_preview(depth, header, params):
    """Color the depth image: near = red, far = blue, out of range = dark gray, no data = black."""
    scale = float(header.get("depthScale", 10000))
    lo, hi = params["depth_min"] * scale, params["depth_max"] * scale
    d = depth.astype(np.float32)
    t = np.clip((d - lo) / max(hi - lo, 1.0), 0, 1)
    img = TURBO[(255 - t * 255).astype(np.uint8)]
    img[(d < lo) | (d > hi)] = (45, 45, 45)
    img[d == 0] = (0, 0, 0)
    out = io.BytesIO()
    Image.fromarray(img).save(out, "JPEG", quality=70)
    return out.getvalue()


def local_ips():
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            ips.add(ip)
    except OSError:
        pass
    # Tailscale address, if Tailscale is installed (works from anywhere, even off eduroam).
    exe = shutil.which("tailscale")
    if exe:
        try:
            out = subprocess.run([exe, "ip", "-4"], capture_output=True, text=True, timeout=3).stdout
            ips.update(line.strip() for line in out.splitlines() if line.strip())
        except (OSError, subprocess.SubprocessError):
            pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


async def broadcast(msg):
    dead = []
    for ws in list(viewers):
        try:
            if isinstance(msg, (bytes, bytearray)):
                await ws.send_bytes(msg)
            else:
                await ws.send_str(msg)
        except Exception:
            dead.append(ws)
    for ws in dead:
        viewers.discard(ws)


def post(msg):
    """Thread-safe broadcast from the worker thread."""
    if loop is not None:
        asyncio.run_coroutine_threadsafe(broadcast(msg), loop)


def log(text, source="server"):
    print(f"[{source}] {text}", flush=True)
    post(json.dumps({"type": "log", "source": source, "msg": text}))


def status_msg(extra=None):
    s = dict(recon.stats)
    s.update({"type": "status", "phones": len(phones), "paused": recon.paused,
              "settings": {m: recon.params(m) for m in ("truedepth", "lidar")}})
    if extra:
        s.update(extra)
    return json.dumps(s)


# ---------- worker thread ----------

def worker():
    last_points = 0.0
    while True:
        with latest_cv:
            while latest["frame"] is None:
                latest_cv.wait()
            header, depth, rgb = latest["frame"]
            latest["frame"] = None
        try:
            recon.process(header, depth, rgb)
            post(b"IMG0" + depth_preview(depth, header, recon.params(header.get("mode"))))
            post(status_msg())
            now = time.time()
            if now - last_points > 1.0:
                last_points = now
                send_points()
        except Exception as e:  # keep the worker alive no matter what
            log(f"Frame failed: {e!r}")


def send_points():
    pts = recon.points()
    if pts is None:
        return
    pos, col = pts
    cam = recon.camera_position()
    post(b"PTS0" + struct.pack("<I", len(pos)) + cam.tobytes() + pos.tobytes() + col.tobytes())


# ---------- HTTP / websocket handlers ----------

async def index(request):
    return web.FileResponse(os.path.join(STATIC, "index.html"))


async def phone_ws(request):
    ws = web.WebSocketResponse(max_msg_size=32 * 1024 * 1024, heartbeat=10)
    await ws.prepare(request)
    phones.add(ws)
    log(f"Phone connected from {request.remote}")
    await broadcast(status_msg())
    try:
        async for msg in ws:
            if msg.type == WSMsgType.BINARY:
                try:
                    frame = parse_frame(msg.data)
                except Exception as e:
                    log(f"Bad frame: {e!r}")
                    continue
                with latest_cv:
                    latest["frame"] = frame
                    latest_cv.notify()
            elif msg.type == WSMsgType.TEXT:
                try:
                    data = json.loads(msg.data)
                except ValueError:
                    continue
                kind = data.get("type")
                if kind == "log":
                    log(data.get("msg", ""), source="phone")
                elif kind == "start":
                    log(f"Phone started scanning ({data.get('mode')}, {data.get('device', '?')})", source="phone")
                elif kind == "stop":
                    log("Phone stopped scanning", source="phone")
    finally:
        phones.discard(ws)
        log("Phone disconnected")
        await broadcast(status_msg())
    return ws


async def viewer_ws(request):
    ws = web.WebSocketResponse(max_msg_size=4 * 1024 * 1024, heartbeat=20)
    await ws.prepare(request)
    viewers.add(ws)
    await ws.send_str(status_msg())
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            try:
                cmd = json.loads(msg.data)
            except ValueError:
                continue
            await handle_command(ws, cmd)
    finally:
        viewers.discard(ws)
    return ws


async def handle_command(ws, cmd):
    c = cmd.get("cmd")
    if c == "reset":
        recon.reset()
        await broadcast(json.dumps({"type": "cleared"}))
        log("Scan cleared")
    elif c == "pause":
        recon.paused = bool(cmd.get("value", not recon.paused))
        log("Paused, tracking only" if recon.paused else "Resumed")
    elif c == "settings":
        recon.set_settings(cmd.get("mode", "truedepth"), cmd.get("values", {}))
    elif c == "export":
        fmt = cmd.get("fmt", "stl").lower()
        if fmt not in ("stl", "obj", "ply"):
            return
        name = f"scan_{datetime.now():%Y%m%d_%H%M%S}.{fmt}"
        path = os.path.join(SCANS, name)
        log(f"Building mesh for {name}…")
        try:
            info = await asyncio.get_running_loop().run_in_executor(
                None, recon.export, path, bool(cmd.get("keepBiggest", True)))
        except Exception as e:
            log(f"Export failed: {e}")
            return
        log(f"Saved {name}: {info['triangles']:,} triangles, "
            f"{info['size_mm'][0]} × {info['size_mm'][1]} × {info['size_mm'][2]} mm")
        await broadcast(json.dumps({"type": "exported", "name": name, "url": f"/scans/{name}",
                                    "path": path, **info}))
    await broadcast(status_msg())


def main():
    global loop
    app = web.Application(client_max_size=64 * 1024 * 1024)
    app.router.add_get("/", index)
    app.router.add_get("/ws/phone", phone_ws)
    app.router.add_get("/ws/viewer", viewer_ws)
    app.router.add_static("/static", STATIC)
    app.router.add_static("/scans", SCANS, show_index=True)

    async def on_startup(_app):
        global loop
        loop = asyncio.get_running_loop()
        threading.Thread(target=worker, daemon=True).start()

    app.on_startup.append(on_startup)

    print("\nDepthScan server")
    print(f"  Viewer on this computer:  http://localhost:{PORT}")
    ips = local_ips()
    if ips:
        print("  Type one of these into the iPhone app:")
        for ip in ips:
            print(f"      {ip}:{PORT}")
    else:
        print("  Couldn't find this computer's network address. Run 'ipconfig' to look it up.")
    print("  Scans are saved in", SCANS)
    print("  Press Ctrl+C to quit.\n", flush=True)
    web.run_app(app, host="0.0.0.0", port=PORT, print=None)


if __name__ == "__main__":
    main()
