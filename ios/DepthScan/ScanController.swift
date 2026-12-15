import QuartzCore
import SwiftUI
import UIKit

enum ScanMode: String, CaseIterable, Identifiable {
    case trueDepth = "truedepth"
    case lidar = "lidar"
    var id: String { rawValue }
    var label: String { self == .trueDepth ? "TrueDepth (front, small objects)" : "LiDAR (back, bigger things)" }
}

final class ScanController: ObservableObject {
    @Published var connected = false
    @Published var status = "Not connected"
    @Published var scanning = false
    @Published var sentFrames = 0
    @Published var lastMessage = ""

    let trueDepthAvailable = TrueDepthSource.isAvailable
    let lidarAvailable = LidarSource.isAvailable

    private let streamer = Streamer()
    private let trueDepth = TrueDepthSource()
    private let lidar = LidarSource()
    private let lock = NSLock()
    private var lastFrameTime: CFTimeInterval = 0
    private var minInterval: CFTimeInterval = 0.1

    init() {
        streamer.onState = { [weak self] ok, text in
            DispatchQueue.main.async {
                self?.connected = ok
                self?.status = text
            }
        }
        let should: () -> Bool = { [weak self] in self?.readyForFrame() ?? false }
        let deliver: (Data) -> Void = { [weak self] data in self?.send(data) }
        let message: (String) -> Void = { [weak self] text in
            self?.streamer.log(text)
            DispatchQueue.main.async { self?.lastMessage = text }
        }
        trueDepth.shouldCapture = should
        trueDepth.deliver = deliver
        trueDepth.onMessage = message
        lidar.shouldCapture = should
        lidar.deliver = deliver
        lidar.onMessage = message
    }

    func connect(_ host: String) {
        streamer.connect(host: host)
    }

    func start(mode: ScanMode, fps: Double) {
        lock.lock(); minInterval = 1.0 / max(fps, 1); lastFrameTime = 0; lock.unlock()
        sentFrames = 0
        scanning = true
        UIApplication.shared.isIdleTimerDisabled = true
        streamer.sendJSON(["type": "start", "mode": mode.rawValue, "device": UIDevice.current.name])
        switch mode {
        case .trueDepth: lidar.stop(); trueDepth.start()
        case .lidar: trueDepth.stop(); lidar.start()
        }
    }

    func stop() {
        trueDepth.stop()
        lidar.stop()
        scanning = false
        UIApplication.shared.isIdleTimerDisabled = false
        streamer.sendJSON(["type": "stop"])
    }

    /// Frame-rate limit plus backpressure: skip work while the last frame is still sending.
    private func readyForFrame() -> Bool {
        guard streamer.isConnected, !streamer.isBusy else { return false }
        let now = CACurrentMediaTime()
        lock.lock(); defer { lock.unlock() }
        guard now - lastFrameTime >= minInterval else { return false }
        lastFrameTime = now
        return true
    }

    private func send(_ data: Data) {
        if streamer.trySend(data) {
            DispatchQueue.main.async { self.sentFrames += 1 }
        }
    }
}
