# DepthScan

Turn your iPhone's Face ID (TrueDepth) camera or rear LiDAR into a 3D scanner.
The phone streams depth over Wi-Fi to your computer, which builds the mesh live
and exports STL/OBJ/PLY in millimeters for Fusion.

```
iPhone app (ios/)  ──Wi-Fi──▶  server (server/)  ──▶  browser viewer at http://localhost:8765
 depth + color + pose           Open3D fusion           live preview, export STL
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

## 3. Run the computer side

1. Double-click `server/run.bat`. The first run installs Python packages (Open3D is big, so give
   it a minute). Needs Python 3.10–3.14 from python.org.
2. When Windows Firewall asks, allow **both Private and Public** networks (eduroam counts as public).
3. Open **http://localhost:8765** in your browser.
4. The window lists addresses like `192.168.1.20:8765`. Type one into the iPhone app → **Connect**.
   iOS will ask for Local Network access the first time; allow it and tap Connect again.

**On eduroam:** campus Wi-Fi usually blocks phone-to-laptop connections. Turn on your
iPhone's Personal Hotspot, join it from the laptop, restart `run.bat`, and use the
`172.20.10.x` address it prints.

## 4. Scanning

- **TrueDepth (front):** small objects, 20–40 cm away. Turn the screen away from you and watch
  the laptop instead. Keep the object still and move the phone slowly around it. Don't use a
  turntable: tracking locks onto whatever isn't moving.
- **LiDAR (back):** bigger things. ARKit tracks the phone, so it's more forgiving, but less detailed.
- Drag **Farthest** until the background turns gray in the live depth view.
- If tracking says **LOST**, move the phone back to where it last worked and it'll pick up again.
- Matte surfaces scan best. Glass, mirrors and shiny metal won't show up; a dusting of
  dry shampoo or foot powder fixes that.
- Your iPhone 13 Pro's TrueDepth sensor is noisier than older models (Apple changed the part),
  so use the scan as a reference to model over in Fusion, not as a finished part.

Exports go to `server/scans/`. They're in millimeters, Z up, centered with the bottom at Z = 0.

## Layout

```
ios/project.yml              XcodeGen spec (CI generates the Xcode project from it)
ios/DepthScan/*.swift        the iPhone app
.github/workflows/           builds the unsigned .ipa
server/server.py             WebSocket server + web UI host
server/recon.py              Open3D TSDF fusion and frame-to-model tracking
server/static/index.html     the viewer
```
