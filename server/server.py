"""DepthScan server: receives depth frames from the iPhone app and serves the web viewer.

Run:  python server.py   (run.bat on Windows, run.sh on Linux)
Then open http://<this computer>:<port> in a browser and type one of the
printed addresses into the iPhone app. For a USB cable, run tether.py on the
computer the phone is plugged into and point it at this server.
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
import zlib
from datetime import datetime

import numpy as np
from aiohttp import WSMsgType, web
from PIL import Image

import mesher
from recon import MANUAL_UP, Reconstructor

PORT = int(os.environ.get("DEPTHSCAN_PORT", "8765"))
HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "static")
SCANS = os.path.join(HERE, "scans")
RECORDINGS = os.path.join(HERE, "recordings")
os.makedirs(SCANS, exist_ok=True)
os.makedirs(RECORDINGS, exist_ok=True)
# Keep the raw frames of the latest sessions so tracking problems can be replayed and debugged.
KEEP_RECORDINGS = 15
MAX_RECORDING_FRAMES = 3000

recon = Reconstructor(os.path.join(HERE, "calib.json"))
viewers = set()
phones = set()
loop = None

# Newest frame waiting for the worker. Older ones get dropped so we never lag behind.
latest = {"frame": None}
latest_cv = threading.Condition()
net = {"times": [], "bytes": [], "dropped": 0, "link": None}


# ---------- helpers ----------

def decode_depth(raw, header, w, h):
    enc = header.get("depthEncoding", "raw")
    if enc == "raw":
        return np.frombuffer(raw, dtype="<u2", count=w * h).reshape(h, w).copy()
    try:
        data = zlib.decompress(raw, -15)      # Apple's "zlib" is raw DEFLATE
    except zlib.error:
        data = zlib.decompress(raw)
    d = np.frombuffer(data, dtype="<u2", count=w * h).reshape(h, w)
    if enc == "delta-deflate":                # each pixel was stored minus its left neighbor
        d = np.cumsum(d, axis=1, dtype=np.uint16)
    return np.ascontiguousarray(d)


def parse_frame(buf):
    """Packet: b'DSCN' | uint32 LE header length | JSON header | depth | JPEG."""
    if len(buf) < 8 or buf[:4] != b"DSCN":
        raise ValueError("not a DepthScan frame")
    (hlen,) = struct.unpack_from("<I", buf, 4)
    header = json.loads(buf[8:8 + hlen].decode("utf-8"))
    off = 8 + hlen
    w, h = int(header["width"]), int(header["height"])
    dbytes = int(header.get("depthBytes", w * h * 2))
    depth = decode_depth(buf[off:off + dbytes], header, w, h)
    off += dbytes
    jpeg = bytes(buf[off:off + int(header.get("jpegBytes", len(buf) - off))])
    if jpeg:
        img = Image.open(io.BytesIO(jpeg)).convert("RGB")
        if img.size != (w, h):
            img = img.resize((w, h), Image.BILINEAR)
        rgb = np.asarray(img, dtype=np.uint8)
    else:
        rgb = np.full((h, w, 3), 180, np.uint8)
    return header, depth, rgb, jpeg


def _turbo_lut():
    # Polynomial approximation of the Turbo colormap.
    t = np.linspace(0, 1, 256)
    r = 0.13572138 + t * (4.6153926 + t * (-42.66032258 + t * (132.13108234 + t * (-152.94239396 + t * 59.28637943))))
    g = 0.09140261 + t * (2.19418839 + t * (4.84296658 + t * (-14.18503333 + t * (4.27729857 + t * 2.82956604))))
    b = 0.1066733 + t * (12.64194608 + t * (-60.58204836 + t * (110.36276771 + t * (-89.90310912 + t * 27.34824973))))
    return (np.clip(np.stack([r, g, b], 1), 0, 1) * 255).astype(np.uint8)


TURBO = _turbo_lut()


def jpeg_bytes(img, quality=70):
    out = io.BytesIO()
    Image.fromarray(img).save(out, "JPEG", quality=quality)
    return out.getvalue()


def depth_preview(depth, header, params):
    """Color the depth image: near = red, far = blue, out of range = dark gray, no data = black."""
    scale = float(header.get("depthScale", 10000))
    lo, hi = params["depth_min"] * scale, params["depth_max"] * scale
    d = depth.astype(np.float32)
    t = np.clip((d - lo) / max(hi - lo, 1.0), 0, 1)
    img = TURBO[(255 - t * 255).astype(np.uint8)]
    img[(d < lo) | (d > hi)] = (45, 45, 45)
    img[d == 0] = (0, 0, 0)
    return jpeg_bytes(img)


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


async def _send_all(targets, msg):
    for ws in list(targets):
        try:
            if isinstance(msg, (bytes, bytearray)):
                await ws.send_bytes(msg)
            else:
                await ws.send_str(msg)
        except Exception:
            targets.discard(ws)


async def broadcast(msg):
    await _send_all(viewers, msg)


def post(msg, to_phones=False):
    """Thread-safe send from the worker thread."""
    if loop is not None:
        asyncio.run_coroutine_threadsafe(_send_all(phones if to_phones else viewers, msg), loop)


def log(text, source="server"):
    print(f"[{source}] {text}", flush=True)
    post(json.dumps({"type": "log", "source": source, "msg": text}))


def net_stats():
    now = time.time()
    keep = [i for i, t in enumerate(net["times"]) if now - t < 2.0]
    net["times"] = [net["times"][i] for i in keep]
    net["bytes"] = [net["bytes"][i] for i in keep]
    n = len(net["times"])
    return {"recvFps": round(n / 2.0, 1),
            "kbPerFrame": int(sum(net["bytes"]) / n / 1024) if n else 0,
            "mbps": round(sum(net["bytes"]) * 8 / 2.0 / 1e6, 1),
            "serverDropped": net["dropped"], "link": net["link"]}


def range_msg():
    """Tells the phone which depths matter, so it can skip sending the rest."""
    return json.dumps({"type": "range", **{m: recon.phone_range(m) for m in ("truedepth", "lidar")}})


def status_msg():
    s = dict(recon.stats)
    T, T_good = recon.poses()
    s.update(net_stats())
    s.update({"type": "status", "phones": len(phones), "paused": recon.paused,
              "upChoice": recon.up_choice, "up": recon.up_vector().round(4).tolist(),
              "pose": T.T.reshape(-1).round(5).tolist(),          # column-major, for three.js
              "K": None if recon.shape is None else [float(recon.K[0, 0]), float(recon.K[1, 1]),
                                                     recon.shape[1], recon.shape[0]],
              "goodPose": T_good.T.reshape(-1).round(5).tolist(),
              "settings": {m: recon.params(m) for m in ("truedepth", "lidar")}})
    s.pop("calibratedNow", None)
    s.pop("restarted", None)
    s.pop("hint", None)
    s.pop("biasLearned", None)
    s["hasClosed"] = recon.closed is not None
    return json.dumps(s)


# ---------- worker thread ----------

def worker():
    last_points = 0.0
    last_state = None
    n = 0
    while True:
        with latest_cv:
            while latest["frame"] is None:
                latest_cv.wait()
            header, depth, rgb, jpeg = latest["frame"]
            latest["frame"] = None
        try:
            stats = recon.process(header, depth, rgb)
            n += 1
            if recon.stats.pop("restarted", False):
                post(json.dumps({"type": "cleared"}))
                log("Lost tracking right at the start, so started over from the current view.")
            if recon.stats.pop("hint", None):
                log(stats["hint"])
            if stats.get("how"):
                how = {"gyro": "using the gyro", "keyframe": "from a saved viewpoint",
                       "search": "by searching the whole model"}[stats["how"]]
                log(f"Tracking back {how}.")
            if recon.stats.pop("biasLearned", False):
                log("Learned this phone's depth error toward the image edges from flat surfaces; "
                    "correcting it from now on (saved).")
            if stats.pop("calibratedNow", False):
                recon.stats.pop("calibratedNow", None)
                log("Gyro calibrated and saved. Tracking will use the gyro from now on.")
            if jpeg:
                post(b"CAM0" + jpeg)
            post(b"IMG0" + depth_preview(depth, header, recon.params(header.get("mode"))))
            ghost = recon.ghost
            if ghost is not None and (stats["tracking"] == "lost" or n % 2 == 0):
                post(b"GHO0" + jpeg_bytes(ghost, 60))
            post(status_msg())
            state = stats["tracking"]
            if state != last_state and state in ("ok", "lost"):
                msg = {"type": "tracking", "state": state}
                if state == "lost" and recon.q_good is not None:
                    # The phone buzzes its way back to this attitude on its own, at full gyro
                    # rate. Pointless when the object is the thing turning.
                    msg["goodQ"] = recon.q_good
                    msg["guide"] = not recon.object_moves
                post(json.dumps(msg), to_phones=True)
                last_state = state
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
    post(b"PTS0" + struct.pack("<I", len(pos)) + pos.tobytes() + col.tobytes())


# ---------- HTTP / websocket handlers ----------

async def index(request):
    return web.FileResponse(os.path.join(STATIC, "index.html"),
                            headers={"Cache-Control": "no-cache"})


class Recorder:
    """Appends each raw frame packet (UInt32 LE length + bytes) to recordings/*.dsrec."""

    def __init__(self):
        self.f = None
        self.count = 0

    def write(self, data):
        if self.count >= MAX_RECORDING_FRAMES:
            return
        if self.f is None:
            old = sorted(n for n in os.listdir(RECORDINGS) if n.endswith(".dsrec"))
            for n in old[:max(0, len(old) - KEEP_RECORDINGS + 1)]:
                try:
                    os.remove(os.path.join(RECORDINGS, n))
                except OSError:
                    pass
            self.f = open(os.path.join(RECORDINGS, f"session_{datetime.now():%Y%m%d_%H%M%S}.dsrec"), "ab")
        self.f.write(struct.pack("<I", len(data)) + data)
        self.count += 1

    def close(self):
        if self.f:
            self.f.close()
        self.f = None
        self.count = 0


async def phone_ws(request):
    ws = web.WebSocketResponse(max_msg_size=32 * 1024 * 1024, heartbeat=10)
    await ws.prepare(request)
    rec = Recorder()
    phones.add(ws)
    link = request.query.get("link", "wifi")
    net["link"] = link
    log(f"Phone connected from {request.remote}" + (" (USB cable via laptop)" if link == "usb" else ""))
    await ws.send_str(range_msg())
    await broadcast(status_msg())
    try:
        async for msg in ws:
            if msg.type == WSMsgType.BINARY:
                try:
                    frame = parse_frame(msg.data)
                except Exception as e:
                    log(f"Bad frame: {e!r}")
                    continue
                rec.write(msg.data)
                net["times"].append(time.time())
                net["bytes"].append(len(msg.data))
                with latest_cv:
                    if latest["frame"] is not None:
                        net["dropped"] += 1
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
                    net["dropped"] = 0
                    rec.close()          # one recording per scan
                    log(f"Phone started scanning ({data.get('mode')}, {data.get('quality', '')})",
                        source="phone")
                elif kind == "stop":
                    log("Phone stopped scanning", source="phone")
    finally:
        rec.close()
        phones.discard(ws)
        if not phones:
            net["link"] = None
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
            await handle_command(cmd)
    finally:
        viewers.discard(ws)
    return ws


async def handle_command(cmd):
    c = cmd.get("cmd")
    if c == "reset":
        recon.reset()
        await broadcast(json.dumps({"type": "cleared"}))
        await broadcast(b"MSH0" + bytes(8))
        log("Scan cleared")
    elif c == "pause":
        recon.paused = bool(cmd.get("value", not recon.paused))
        log("Paused: tracking only, nothing added" if recon.paused else "Resumed")
    elif c == "settings":
        recon.set_settings(cmd.get("mode", "truedepth"), cmd.get("values", {}))
        await _send_all(phones, range_msg())
    elif c == "up":
        choice = cmd.get("value", "auto")
        recon.up_choice = choice if choice in MANUAL_UP else "auto"
    elif c == "recalibrate":
        recon.gyro.forget()
        recon.bias.forget()
        log("Gyro alignment and depth correction cleared. They'll be relearned while you scan.")
    elif c == "close_mesh":
        log("Smoothing and closing the mesh… (can take 10–30 s)")
        try:
            closed, info = await asyncio.get_running_loop().run_in_executor(
                None, lambda: recon.build_closed(bool(cmd.get("cutTable", True)), bool(cmd.get("keepBiggest", True)),
                                                 int(cmd.get("detail", 9))))
        except Exception as e:
            log(f"Couldn't build the closed mesh: {e}")
            return
        print("close_mesh", info, flush=True)
        log(f"Closed mesh ready: {info['triangles']:,} triangles, "
            f"{'watertight' if info['watertight'] else 'not fully watertight'}"
            f"{', table cut off' if info['table_cut'] else ''}. Exports now use it unless you pick Raw.")
        blob = await asyncio.get_running_loop().run_in_executor(None, mesher.preview_bytes, closed)
        await broadcast(blob)
    elif c == "export":
        fmt = cmd.get("fmt", "stl").lower()
        if fmt not in ("stl", "obj", "ply"):
            return
        name = f"scan_{datetime.now():%Y%m%d_%H%M%S}.{fmt}"
        path = os.path.join(SCANS, name)
        log(f"Building mesh for {name}…")
        try:
            want_closed = cmd.get("which", "closed") == "closed" and recon.closed is not None
            info = await asyncio.get_running_loop().run_in_executor(
                None, lambda: recon.export(path, bool(cmd.get("keepBiggest", True)), want_closed))
        except Exception as e:
            log(f"Export failed: {e}")
            return
        log(f"Saved {name} ({'closed' if want_closed else 'raw'}): {info['triangles']:,} triangles, "
            f"{info['size_mm'][0]} × {info['size_mm'][1]} × {info['size_mm'][2]} mm"
            f"{', watertight' if info.get('watertight') else ''}")
        await broadcast(json.dumps({"type": "exported", "name": name, "url": f"/scans/{name}", **info}))
    await broadcast(status_msg())


def main():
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
    print(f"  Viewer:  http://localhost:{PORT}  (or this computer's address below, from another device)")
    ips = local_ips()
    if ips:
        print("  Type one of these into the iPhone app:")
        for ip in ips:
            print(f"      {ip}:{PORT}")
    print("  Gyro:", "calibrated" if recon.gyro.ready else "not calibrated yet (learns during your first TrueDepth scan)")
    print("  Scans are saved in", SCANS)
    print("  Press Ctrl+C to quit.\n", flush=True)
    web.run_app(app, host="0.0.0.0", port=PORT, print=None)


if __name__ == "__main__":
    main()
