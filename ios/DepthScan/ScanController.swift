import QuartzCore
import SwiftUI
import UIKit

enum ScanMode: String, CaseIterable, Identifiable {
    case trueDepth = "truedepth"
    case lidar = "lidar"
    var id: String { rawValue }
    var label: String { self == .trueDepth ? "TrueDepth (front, small objects)" : "LiDAR (back, bigger things)" }
}

enum LinkKind: String, CaseIterable, Identifiable {
    case network = "network"
    case usb = "usb"
    var id: String { rawValue }
    var label: String { self == .network ? "Wi-Fi / Tailscale" : "USB cable" }
}

final class ScanController: ObservableObject {
    @Published var connected = false
    @Published var status = "Not connected"
    @Published var scanning = false
    @Published var sentFrames = 0
    @Published var lastMessage = ""
    @Published var tracking = ""      // "ok" / "lost", from the server
    /// Buzz back toward the last tracked view while lost (metal-detector style).
    var guideBuzz = UserDefaults.standard.object(forKey: "guideBuzz") as? Bool ?? true {
        didSet { UserDefaults.standard.set(guideBuzz, forKey: "guideBuzz"); if !guideBuzz { guide.stop() } }
    }

    let trueDepthAvailable = TrueDepthSource.isAvailable
    let lidarAvailable = LidarSource.isAvailable

    private let network = Streamer()
    private let usb = TetherLink()
    private var useUSB = false
    private let trueDepth = TrueDepthSource()
    private let lidar = LidarSource()
    private let lock = NSLock()
    private var lastFrameTime: CFTimeInterval = 0
    private var minInterval: CFTimeInterval = 0.1
    private let haptic = UINotificationFeedbackGenerator()
    private let guide = ReturnGuide()
    /// Depth range per sensor from the server (meters); anything outside isn't sent.
    private var ranges: [String: ClosedRange<Float>] = [:]

    init() {
        for l in [network, usb] as [FrameLink] {
            l.onState = { [weak self, weak l] ok, text in
                guard let self = self, let l = l, l === self.currentLink else { return }
                DispatchQueue.main.async {
                    self.connected = ok
                    self.status = text
                    if !ok { self.tracking = ""; self.guide.stop() }
                }
            }
            l.onText = { [weak self] text in self?.handleServer(text) }
        }
        let should: () -> Bool = { [weak self] in self?.readyForFrame() ?? false }
        let deliver: (Data) -> Void = { [weak self] data in self?.send(data) }
        let message: (String) -> Void = { [weak self] text in
            self?.currentLink.log(text)
            DispatchQueue.main.async { self?.lastMessage = text }
        }
        trueDepth.shouldCapture = should
        trueDepth.deliver = deliver
        trueDepth.onMessage = message
        lidar.shouldCapture = should
        lidar.deliver = deliver
        lidar.onMessage = message
        trueDepth.range = { [weak self] in self?.range(for: "truedepth") }
        lidar.range = { [weak self] in self?.range(for: "lidar") }
    }

    private func range(for mode: String) -> ClosedRange<Float>? {
        lock.lock(); defer { lock.unlock() }
        return ranges[mode]
    }

    private var currentLink: FrameLink {
        lock.lock(); defer { lock.unlock() }
        return useUSB ? usb : network
    }

    func connect(_ kind: LinkKind, host: String) {
        network.close()
        usb.close()
        lock.lock(); useUSB = (kind == .usb); lock.unlock()
        connected = false
        tracking = ""
        if kind == .usb { usb.start() } else { network.connect(host: host) }
    }

    func start(mode: ScanMode, fps: Double, detail: Bool) {
        lock.lock(); minInterval = 1.0 / max(fps, 1); lastFrameTime = 0; lock.unlock()
        sentFrames = 0
        scanning = true
        UIApplication.shared.isIdleTimerDisabled = true
        haptic.prepare()
        Motion.shared.start()
        currentLink.sendJSON(["type": "start", "mode": mode.rawValue,
                              "quality": mode == .lidar ? "256x192" : (detail ? "detail" : "fast")])
        switch mode {
        case .trueDepth: lidar.stop(); trueDepth.start(detail: detail)
        case .lidar: trueDepth.stop(); lidar.start()
        }
    }

    func stop() {
        guide.stop()
        trueDepth.stop()
        lidar.stop()
        Motion.shared.stop()
        scanning = false
        tracking = ""
        UIApplication.shared.isIdleTimerDisabled = false
        currentLink.sendJSON(["type": "stop"])
    }

    /// The server tells us when tracking is lost or found; buzz so you don't
    /// have to look at a screen.
    private func handleServer(_ text: String) {
        guard let d = text.data(using: .utf8),
              let obj = try? JSONSerialization.jsonObject(with: d) as? [String: Any],
              let type = obj["type"] as? String else { return }
        if type == "range" {
            // {"type":"range","truedepth":[min,max],"lidar":[min,max]}, with a little margin
            lock.lock()
            for mode in ["truedepth", "lidar"] {
                if let r = obj[mode] as? [Double], r.count == 2, r[1] > r[0] {
                    ranges[mode] = Float(max(r[0] - 0.02, 0))...Float(r[1] + 0.02)
                }
            }
            lock.unlock()
            return
        }
        guard type == "tracking", let state = obj["state"] as? String else { return }
        DispatchQueue.main.async {
            guard self.scanning, state != self.tracking else { return }
            self.tracking = state
            self.haptic.notificationOccurred(state == "lost" ? .error : .success)
            if state == "lost", self.guideBuzz, obj["guide"] as? Bool ?? false,
               let q = obj["goodQ"] as? [Double] {
                self.guide.start(towards: q)
            } else {
                self.guide.stop()
            }
        }
    }

    /// Frame-rate limit plus backpressure: skip work while the last frame is still sending.
    private func readyForFrame() -> Bool {
        let l = currentLink
        guard l.isConnected, !l.isBusy else { return false }
        let now = CACurrentMediaTime()
        lock.lock(); defer { lock.unlock() }
        guard now - lastFrameTime >= minInterval else { return false }
        lastFrameTime = now
        return true
    }

    private func send(_ data: Data) {
        if currentLink.trySend(data) {
            DispatchQueue.main.async { self.sentFrames += 1 }
        }
    }
}
