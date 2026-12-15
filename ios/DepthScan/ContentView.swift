import SwiftUI

struct ContentView: View {
    @StateObject private var scan = ScanController()
    @AppStorage("serverHost") private var host = ""
    @AppStorage("mode") private var modeRaw = ScanMode.trueDepth.rawValue
    @AppStorage("fps") private var fps = 10.0

    private var mode: ScanMode { ScanMode(rawValue: modeRaw) ?? .trueDepth }

    var body: some View {
        NavigationView {
            Form {
                Section(header: Text("Computer")) {
                    TextField("e.g. 192.168.1.20:8765", text: $host)
                        .keyboardType(.numbersAndPunctuation)
                        .textInputAutocapitalization(.never)
                        .autocorrectionDisabled()
                    Button(scan.connected ? "Reconnect" : "Connect") {
                        scan.connect(host)
                    }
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

                    Stepper("Frame rate: \(Int(fps)) per second", value: $fps, in: 2...30, step: 1)
                        .disabled(scan.scanning)

                    Button {
                        if scan.scanning { scan.stop() } else { scan.start(mode: mode, fps: fps) }
                    } label: {
                        Text(scan.scanning ? "Stop scanning" : "Start scanning")
                            .bold()
                            .frame(maxWidth: .infinity)
                    }
                    .foregroundColor(scan.scanning ? .red : .accentColor)
                    .disabled(!scan.connected && !scan.scanning)

                    if scan.scanning {
                        Text("Frames sent: \(scan.sentFrames)").font(.footnote)
                    }
                    if !scan.lastMessage.isEmpty {
                        Text(scan.lastMessage).font(.footnote).foregroundColor(.secondary)
                    }
                }

                Section(header: Text("Tips")) {
                    Text("Watch the scan on your computer screen. Keep the object still and move the phone slowly around it.")
                    Text("TrueDepth works best 20–40 cm from the object. Matte surfaces scan best; glass and shiny metal won't show up.")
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
