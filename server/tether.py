"""DepthScan USB tether: iPhone --USB cable--> this laptop --network--> DepthScan server.

Run tether.bat (Windows) or `python tether.py SERVER` with the phone plugged in,
then pick "USB cable" in the DepthScan app and tap "Start USB mode".

It talks to the phone through Apple's usbmux service, the same USB link
iTunes and Sideloadly use, so no Wi-Fi, hotspot or cellular data is involved
between the phone and the laptop. The laptop then forwards frames to the
server over its own network connection.

Only needs aiohttp:  pip install aiohttp
"""

import asyncio
import json
import os
import plistlib
import socket
import struct
import sys
import time

import aiohttp

PHONE_PORT = 8766
HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "tether.json")


# ---------- usbmux (Apple Mobile Device Service) ----------

class Usbmux:
    async def _open(self):
        if sys.platform == "win32":
            return await asyncio.open_connection("127.0.0.1", 27015)
        return await asyncio.open_unix_connection("/var/run/usbmuxd")

    async def _request(self, reader, writer, msg):
        body = plistlib.dumps({**msg, "ClientVersionString": "depthscan-tether",
                               "ProgName": "depthscan-tether"})
        # header: total length, version 1 (plist), message type 8 (plist), tag
        writer.write(struct.pack("<IIII", 16 + len(body), 1, 8, 1) + body)
        await writer.drain()
        length = struct.unpack("<IIII", await reader.readexactly(16))[0]
        return plistlib.loads(await reader.readexactly(length - 16))

    async def usb_devices(self):
        reader, writer = await self._open()
        try:
            reply = await self._request(reader, writer, {"MessageType": "ListDevices"})
        finally:
            writer.close()
        return [d["DeviceID"] for d in reply.get("DeviceList", [])
                if d.get("Properties", {}).get("ConnectionType") == "USB"]

    async def connect(self, device_id, port):
        """Returns (reader, writer) for a TCP connection to `port` on the phone."""
        reader, writer = await self._open()
        reply = await self._request(reader, writer, {
            "MessageType": "Connect", "DeviceID": device_id, "PortNumber": socket.htons(port)})
        if reply.get("Number", 1) != 0:
            writer.close()
            raise ConnectionRefusedError(f"usbmux result {reply.get('Number')}")
        return reader, writer


# ---------- phone link framing: UInt32 LE length | UInt8 kind | payload ----------

async def read_msg(reader):
    n, kind = struct.unpack("<IB", await reader.readexactly(5))
    return kind, await reader.readexactly(n)


def pack(kind, payload):
    return struct.pack("<IB", len(payload), kind) + payload


# ---------- relay ----------

def server_url(server):
    s = server.strip()
    for prefix in ("ws://", "http://"):
        if s.startswith(prefix):
            s = s[len(prefix):]
    s = s.split("/")[0]
    if ":" not in s:
        s += ":8765"
    return f"ws://{s}/ws/phone?link=usb"


class Status:
    def __init__(self):
        self.last = None

    def say(self, text):
        if text != self.last:
            print("\n" + text, flush=True)
            self.last = text


async def relay(http, url, reader, writer, status):
    ws = await http.ws_connect(url, heartbeat=10, max_msg_size=32 * 1024 * 1024)
    status.say("Relaying phone → laptop → server. Leave this window open. (Ctrl+C to quit)")
    count = {"frames": 0, "bytes": 0}

    async def phone_to_server():
        while True:
            kind, payload = await read_msg(reader)
            if kind == 1:
                await ws.send_bytes(payload)
                count["frames"] += 1
                count["bytes"] += len(payload)
            elif kind == 2:
                await ws.send_str(payload.decode("utf-8", "replace"))

    async def server_to_phone():
        async for m in ws:
            if m.type == aiohttp.WSMsgType.TEXT:
                writer.write(pack(2, m.data.encode("utf-8")))
                await writer.drain()
            elif m.type in (aiohttp.WSMsgType.CLOSED, aiohttp.WSMsgType.ERROR):
                break

    async def meter():
        while True:
            f0, b0, t0 = count["frames"], count["bytes"], time.time()
            await asyncio.sleep(2)
            dt = time.time() - t0
            print(f"\r  {(count['frames'] - f0) / dt:4.1f} frames/s   "
                  f"{(count['bytes'] - b0) / dt / 1e6:5.2f} MB/s   {count['frames']} total   ",
                  end="", flush=True)

    tasks = [asyncio.create_task(c()) for c in (phone_to_server, server_to_phone, meter)]
    try:
        done, _ = await asyncio.wait(tasks[:2], return_when=asyncio.FIRST_COMPLETED)
        for t in done:
            if t.exception():
                raise t.exception()
    finally:
        for t in tasks:
            t.cancel()
        await ws.close()


async def main(server):
    url = server_url(server)
    mux = Usbmux()
    status = Status()
    print(f"DepthScan USB tether → {url.split('/ws/')[0]}")
    async with aiohttp.ClientSession() as http:
        while True:
            try:
                devices = await mux.usb_devices()
            except OSError:
                status.say("Can't reach Apple's USB service. Install iTunes from apple.com "
                           "(not the Microsoft Store) and try again.")
                await asyncio.sleep(3)
                continue
            if not devices:
                status.say("Plug in your iPhone (unlock it and tap Trust if it asks)…")
                await asyncio.sleep(1)
                continue
            try:
                reader, writer = await mux.connect(devices[0], PHONE_PORT)
            except (ConnectionRefusedError, OSError, asyncio.IncompleteReadError):
                status.say("iPhone found. In DepthScan, choose \"USB cable\" and tap \"Start USB mode\".")
                await asyncio.sleep(1)
                continue
            try:
                await relay(http, url, reader, writer, status)
            except (aiohttp.ClientError, OSError) as e:
                status.say(f"Phone is connected, but the server isn't answering ({e.__class__.__name__}). "
                           f"Check that it's running and that this laptop can reach {server}.")
                await asyncio.sleep(2)
            except asyncio.IncompleteReadError:
                status.say("Phone stopped USB mode or was unplugged.")
            finally:
                writer.close()
            await asyncio.sleep(1)


def pick_server():
    if len(sys.argv) > 1:
        server = sys.argv[1]
    else:
        saved = None
        try:
            with open(CONFIG) as f:
                saved = json.load(f).get("server")
        except (OSError, ValueError):
            pass
        prompt = f"Server address [{saved}]: " if saved else "Server address (e.g. 100.126.130.121:8790): "
        server = input(prompt).strip() or saved
        if not server:
            sys.exit("No server address given.")
    try:
        with open(CONFIG, "w") as f:
            json.dump({"server": server}, f)
    except OSError:
        pass
    return server


if __name__ == "__main__":
    try:
        asyncio.run(main(pick_server()))
    except KeyboardInterrupt:
        pass
