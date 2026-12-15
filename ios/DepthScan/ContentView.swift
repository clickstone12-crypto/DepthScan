import SwiftUI

struct ContentView: View {
    @StateObject private var scan = ScanController()
    @AppStorage("serverHost") private var host = ""
    @AppStorage("link") private var linkRaw = LinkKind.network.rawValue
    @AppStorage("mode") private var modeRaw = ScanMode.trueDepth.rawValue
    @AppStorage("fps") private var fps = 10.0
    @AppStorage("detail") private var detail = false
    @AppStorage("guideBuzz") private var guideBuzz = true

    private var mode: ScanMode { ScanMode(rawValue: modeRaw) ?? .trueDepth }
    private var link: LinkKind { LinkKind(rawValue: linkRaw) ?? .network }

    var body: some View {
        ZStack {
            LinearGradient(colors: [Color(hex: 0x1d1e18), Color(hex: 0x0d0e0a)], startPoint: .top, endPoint: .bottom)
                .ignoresSafeArea()
            ScrollView {
                VStack(spacing: 24) {
                    header
                    connection
                    scanModule
                    tips
                }
                .padding(.horizontal, 16)
                .padding(.vertical, 14)
                .background(
                    RoundedRectangle(cornerRadius: 14)
                        .fill(LinearGradient(colors: [Theme.panel, Theme.panelDeep], startPoint: .topLeading, endPoint: .bottomTrailing))
                        .overlay(RoundedRectangle(cornerRadius: 14).stroke(Color(hex: 0x2a2b24), lineWidth: 2))
                )
                .padding(10)
            }
            .scrollDismissesKeyboard(.interactively)
        }
        .preferredColorScheme(.dark)
        .tint(Theme.screen)
        .onAppear {
            if !scan.trueDepthAvailable && scan.lidarAvailable { modeRaw = ScanMode.lidar.rawValue }
        }
    }

    // MARK: header

    private var trackingColor: Color {
        scan.tracking == "lost" ? Theme.bad : scan.tracking == "ok" ? Theme.ok : Theme.warn
    }

    private var header: some View {
        VStack(spacing: 12) {
            HStack {
                NamePlate(text: "DepthScan")
                Spacer()
                HStack(spacing: 8) {
                    Lamp(color: Theme.ok, on: scan.connected, label: "Link")
                    Lamp(color: trackingColor, on: scan.scanning && !scan.tracking.isEmpty, label: "Track")
                }
                .padding(6)
                .background(RoundedRectangle(cornerRadius: 4).fill(Color(hex: 0x111113))
                    .overlay(RoundedRectangle(cornerRadius: 4).stroke(Color.black, lineWidth: 1)))
            }
            Stamp("Stonewall · 3D scanner", size: 11)
                .frame(maxWidth: .infinity, alignment: .leading)
        }
    }

    // MARK: connection

    private var connection: some View {
        Module(title: "Connection") {
            HStack(spacing: 8) {
                ForEach(LinkKind.allCases) { k in
                    PushKey(title: k.label, lit: link == k, neon: Theme.screen) {
                        if !scan.scanning { linkRaw = k.rawValue }
                    }
                }
            }

            if link == .network {
                VStack(alignment: .leading, spacing: 4) {
                    Stamp("Server address")
                    TextField("", text: $host, prompt: Text("100.126.130.121:8790").foregroundColor(Theme.screen.opacity(0.35)))
                        .keyboardType(.numbersAndPunctuation)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                        .vfd()
                }
            } else {
                Text("Plug the phone into your laptop and run tether.bat there. No Wi-Fi or hotspot needed.")
                    .font(Theme.mono(12)).foregroundColor(Theme.inkDim)
            }

            Button(scan.connected ? "Reconnect" : (link == .usb ? "Start USB mode" : "Connect")) {
                scan.connect(link, host: host)
            }
            .buttonStyle(KeycapStyle())
            .disabled(scan.scanning)

            Text(scan.status)
                .vfd(scan.connected ? Theme.ok : Theme.screen)
        }
    }

    // MARK: scan

    private var scanModule: some View {
        Module(title: "Scan") {
            HStack(spacing: 8) {
                if scan.trueDepthAvailable {
                    PushKey(title: "TrueDepth\nfront · small", lit: mode == .trueDepth) {
                        if !scan.scanning { modeRaw = ScanMode.trueDepth.rawValue }
                    }
                }
                if scan.lidarAvailable {
                    PushKey(title: "LiDAR\nback · big", lit: mode == .lidar) {
                        if !scan.scanning { modeRaw = ScanMode.lidar.rawValue }
                    }
                }
            }

            if mode == .trueDepth {
                PushKey(title: "Full resolution · 640×480 · 4× data", lit: detail, neon: Theme.warn) {
                    if !scan.scanning { detail.toggle() }
                }
            }

            PushKey(title: "Buzz me back when lost", lit: guideBuzz, neon: Theme.screen) {
                guideBuzz.toggle()
                scan.guideBuzz = guideBuzz
            }

            HStack(spacing: 10) {
                Stamp("Frame rate")
                Spacer()
                Button("−") { fps = max(2, fps - 1) }
                    .buttonStyle(KeycapStyle()).frame(width: 56)
                    .disabled(scan.scanning)
                Text("\(Int(fps)) /s").vfd().frame(width: 84)
                Button("+") { fps = min(30, fps + 1) }
                    .buttonStyle(KeycapStyle()).frame(width: 56)
                    .disabled(scan.scanning)
            }

            Button(scan.scanning ? "Stop scanning" : "Start scanning") {
                if scan.scanning { scan.stop() } else { scan.start(mode: mode, fps: fps, detail: detail) }
            }
            .buttonStyle(KeycapStyle(kind: scan.scanning ? .danger : .primary))
            .disabled(!scan.connected && !scan.scanning)

            if scan.scanning {
                HStack {
                    Text("SENT \(String(format: "%05ld", scan.sentFrames))")
                    Spacer()
                    if scan.tracking == "lost" {
                        Text("TRACKING LOST").foregroundColor(Theme.bad).shadow(color: Theme.bad.opacity(0.6), radius: 4)
                    } else if scan.tracking == "ok" {
                        Text("TRACKING").foregroundColor(Theme.ok).shadow(color: Theme.ok.opacity(0.5), radius: 4)
                    }
                }
                .vfd()
            }
            if !scan.lastMessage.isEmpty {
                Text(scan.lastMessage).font(Theme.mono(12)).foregroundColor(Theme.inkDim)
            }
        }
    }

    private var tips: some View {
        Module(title: "Tips") {
            VStack(alignment: .leading, spacing: 8) {
                Text("Watch the viewer on your laptop or iPad. The phone buzzes when tracking is lost and again when it's back.")
                Text("While lost, it taps like a metal detector: faster and stronger as you turn back toward the last spot that tracked, slow and faint when you're far off. A quick steady tick means you're pointed right; hold there.")
                Text("Keep the object still and move the phone slowly around it, 20–40 cm away. Tilt up and down too.")
                Text("Matte surfaces scan best; glass and shiny metal won't show up.")
            }
            .font(Theme.mono(12))
            .foregroundColor(Theme.inkDim)
        }
    }
}
