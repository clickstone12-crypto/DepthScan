import SwiftUI

struct ContentView: View {
    @StateObject private var scan = ScanController()
    @AppStorage("serverHost") private var host = ""
    @AppStorage("link") private var linkRaw = LinkKind.network.rawValue
    @AppStorage("mode") private var modeRaw = ScanMode.trueDepth.rawValue
    @AppStorage("fps") private var fps = 12.0
    @AppStorage("detail") private var detail = false

    private var mode: ScanMode { ScanMode(rawValue: modeRaw) ?? .trueDepth }
    private var link: LinkKind { LinkKind(rawValue: linkRaw) ?? .network }

    var body: some View {
        NavigationView {
            Form {
                Section(header: Text("Connection")) {
                    Picker("Connection", selection: $linkRaw) {
                        ForEach(LinkKind.allCases) { k in Text(k.label).tag(k.rawValue) }
                    }
                    .pickerStyle(.segmented)
                    .disabled(scan.scanning)

                    if link == .network {
                        TextField("Server, e.g. 100.126.130.121:8790", text: $host)
                            .keyboardType(.numbersAndPunctuation)
                            .textInputAutocapitalization(.never)
                            .autocorrectionDisabled()
                    } else {
                        Text("Plug the phone into your laptop and run tether.bat there. No Wi-Fi or hotspot needed.")
                            .font(.footnote).foregroundColor(.secondary)
                    }
                    Button(scan.connected ? "Reconnect" : (link == .usb ? "Start USB mode" : "Connect")) {
                        scan.connect(link, host: host)
                    }
                    .disabled(scan.scanning)
                    HStack(spacing: 8) {
                        Circle()
                            .fill(scan.connected ? Color.green : Color.gray)
                            .frame(width: 9, height: 9)
                        Text(scan.status).font(.footnote).foregroundColor(.secondary)
                    }
                }

                Section(header: Text("Scan")) {
                    Picker("Sensor", selection: $modeRaw) {
                        if scan.trueDepthAvailable {
                            Text(ScanMode.trueDepth.label).tag(ScanMode.trueDepth.rawValue)
                        }
                        if scan.lidarAvailable {
                            Text(ScanMode.lidar.label).tag(ScanMode.lidar.rawValue)
                        }
                    }
                    .pickerStyle(.inline)
                    .labelsHidden()
                    .disabled(scan.scanning)

                    if mode == .trueDepth {
                        Toggle("Full resolution (640×480, 4× the data)", isOn: $detail)
                            .disabled(scan.scanning)
                    }
                    Stepper("Frame rate: \(Int(fps)) per second", value: $fps, in: 2...30, step: 1)
                        .disabled(scan.scanning)

                    Button {
                        if scan.scanning { scan.stop() } else { scan.start(mode: mode, fps: fps, detail: detail) }
                    } label: {
                        Text(scan.scanning ? "Stop scanning" : "Start scanning")
                            .bold()
                            .frame(maxWidth: .infinity)
                    }
                    .foregroundColor(scan.scanning ? .red : .accentColor)
                    .disabled(!scan.connected && !scan.scanning)

                    if scan.scanning {
                        HStack {
                            Text("Frames sent: \(scan.sentFrames)")
                            Spacer()
                            if scan.tracking == "lost" {
                                Text("TRACKING LOST").bold().foregroundColor(.red)
                            } else if scan.tracking == "ok" {
                                Text("Tracking").foregroundColor(.green)
                            }
                        }
                        .font(.footnote)
                    }
                    if !scan.lastMessage.isEmpty {
                        Text(scan.lastMessage).font(.footnote).foregroundColor(.secondary)
                    }
                }

                Section(header: Text("Tips")) {
                    Text("Watch the viewer on your laptop or iPad. The phone buzzes when tracking is lost and again when it's back.")
                    Text("Keep the object still and move the phone slowly around it, 20–40 cm away. Tilt up and down too, not just side to side.")
                    Text("Matte surfaces scan best; glass and shiny metal won't show up.")
                }
                .font(.footnote)
                .foregroundColor(.secondary)
            }
            .navigationTitle("DepthScan")
        }
        .navigationViewStyle(.stack)
        .onAppear {
            if !scan.trueDepthAvailable && scan.lidarAvailable { modeRaw = ScanMode.lidar.rawValue }
        }
    }
}
