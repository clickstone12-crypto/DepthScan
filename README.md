# DepthScan

Turn your iPhone's Face ID (TrueDepth) camera or rear LiDAR into a 3D scanner.
The phone streams depth (over Wi-Fi/Tailscale or a USB cable) to a server, which builds the mesh live
and exports STL/OBJ/PLY in millimeters for Fusion.

```
iPhone app ──Wi-Fi/Tailscale──────────────▶ server ──▶ browser viewer (laptop or iPad)
     └──USB cable──▶ laptop (tether.bat) ──▶   Open3D fusion, gyro-assisted tracking, STL export
```

## 1. Put it on GitHub (builds the iPhone app for you)

1. Open GitHub Desktop → **File → Add local repository** → pick this `DepthScan` folder →
   it'll offer to create a repository here; say yes.
2. **Publish repository**. Untick "Keep this code private" if you want unlimited free
   build minutes (private works too, it just has a monthly cap).
3. On github.com, open the repo → **Actions** tab. The "Build iPhone app" run starts on its own
   (or click it → **Run workflow**). Takes about 5 minutes.
4. When it's green, open the run and download **DepthScan-ipa** at the bottom. Unzip it to get
   `DepthScan.ipa`.

If the build fails, download the **build-log** artifact from that run and send it to Claude.

## 2. Install it on your iPhone (free Apple ID, no Mac)

1. Install iTunes and iCloud **from apple.com** (not the Microsoft Store versions) and
   [Sideloadly](https://sideloadly.io).
2. Plug the iPhone in with a cable and tap **Trust** on the phone.
3. In Sideloadly, drag in `DepthScan.ipa`, type your Apple ID, click **Start**.
4. On the phone:
   - **Settings → Privacy & Security → Developer Mode** → on (the phone restarts; confirm after).
   - **Settings → General → VPN & Device Management** → tap your Apple ID → **Trust**.
5. Every 7 days the app stops opening. Plug in and hit Start in Sideloadly again.

## 3. Run the server

The server does the heavy lifting (fusing depth into a mesh) and hosts the viewer.
Run it on any computer: an always-on Linux box (`run.sh`, or the systemd unit) or
your Windows laptop (`run.bat`). It needs Python 3.10–3.14.

1. Start it. It prints the addresses to use, including its Tailscale address if it has one.
2. Open `http://<server address>:<port>` in a browser on your laptop or iPad. That's the viewer.
3. On Windows, when the firewall asks, allow **both Private and Public** networks.

## 4. Connect the phone (two ways)

**Wi-Fi / Tailscale:** pick that in the app, type the server's address (for example
`100.126.130.121:8790`) and tap **Connect**. With Tailscale on, this works from anywhere.
Use Wi-Fi rather than cellular when you can: a scan uses roughly 1–2 MB/s.

**USB cable:** plug the phone into your laptop and double-click `server/tether.bat`
(first run asks for the server address and remembers it). In the app pick **USB cable** →
**Start USB mode**. The laptop forwards frames to the server over its own network, so the
phone uses no Wi-Fi, hotspot or cellular data. Needs the apple.com iTunes (for Apple's USB
service). Turn off Personal Hotspot's "Allow Others to Join" while plugged in, or Windows may
start using the phone's cellular data for everything.

## 5. Scanning

- **TrueDepth (front):** small objects, 20–40 cm away. The screen faces the object, so watch the
  viewer instead; the phone **buzzes** when tracking is lost and again when it's back. Keep the
  object still and move the phone slowly around it. Don't use a turntable: tracking locks onto
  whatever isn't moving.
- **Gyro:** the first TrueDepth scan teaches the server how the phone's gyro lines up with the
  depth camera (the Gyro line in the viewer counts to 10; tilt up and down as well as side to
  side). It's saved, and after that the gyro predicts motion, recovers lost tracking, and works
  out which way is up.
- **What's moving?** Pick "The phone" when the object sits still and you move around it
  (the gyro and room tracking help here). Pick "The object" for a turntable or for turning your
  own head in front of the phone: then the gyro and background would only confuse tracking, so
  they're switched off. If you turn your head in phone mode, the log suggests switching.
- **Room tracking:** besides the fine object model, the server keeps a coarse model of the desk
  and background (out to "Room reach") and tracks the phone against that, so there's much more
  to lock onto. "Farthest" still decides what ends up in your export. Turn it off if the
  background moves.
- **Getting tracking back:** point the phone at any part you've already scanned and hold it
  steady for a moment. The server tries the gyro's guess, then saved viewpoints facing the same
  way, then searches the whole model. The log says which one worked.
- **Viewfinder:** toggle the camera, the depth (red near, blue far, gray ignored) and the cyan
  model overlay. When tracking is lost, follow the red arrow and line the live view up with the
  cyan model.
- **Phone's view:** makes the 3D view ride along with the phone, so the model moves as you move
  the phone. Turn it off to orbit with the mouse again.
- **LiDAR (back):** bigger things. ARKit tracks the phone, so it's more forgiving, but less detailed.
- Drag **Farthest** until the background turns gray in the depth view.
- Matte surfaces scan best. Glass, mirrors and shiny metal won't show up; a dusting of
  dry shampoo or foot powder fixes that.
- The iPhone 13's TrueDepth sensor is noisier than older models (Apple changed the part),
  so use scans as a reference to model over in Fusion, not as finished parts.

Exports go to `server/scans/` and download from the viewer. They're in millimeters, Z up,
centered with the bottom at Z = 0.

## Layout

```
ios/project.yml              XcodeGen spec (CI generates the Xcode project from it)
ios/DepthScan/*.swift        the iPhone app
.github/workflows/           builds the unsigned .ipa
server/server.py             WebSocket server + web UI host
server/recon.py              Open3D TSDF fusion, frame-to-model tracking, gyro calibration
server/tether.py             USB relay: phone (usbmux) → laptop → server
server/static/index.html     the viewer
```
