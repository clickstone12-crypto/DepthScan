import CoreMotion
import Foundation

/// Gyro + accelerometer, read alongside every depth frame. The server uses it to
/// predict where the phone moved, to find which way is down, and to guide you
/// back when tracking is lost.
final class Motion {
    static let shared = Motion()
    private let manager = CMMotionManager()

    var isAvailable: Bool { manager.isDeviceMotionAvailable }

    func start() {
        guard manager.isDeviceMotionAvailable, !manager.isDeviceMotionActive else { return }
        manager.deviceMotionUpdateInterval = 1.0 / 100.0
        manager.startDeviceMotionUpdates(using: .xArbitraryZVertical)
    }

    func stop() {
        manager.stopDeviceMotionUpdates()
    }

    /// Current attitude as (x, y, z, w), for the return-to-tracking buzz.
    func attitude() -> (Double, Double, Double, Double)? {
        guard let q = manager.deviceMotion?.attitude.quaternion else { return nil }
        return (q.x, q.y, q.z, q.w)
    }

    /// Latest reading for the frame header, or nil if the gyro isn't running yet.
    func snapshot() -> [String: Any]? {
        guard let m = manager.deviceMotion else { return nil }
        let q = m.attitude.quaternion
        let r = m.rotationRate
        return [
            "q": [q.x, q.y, q.z, q.w],
            "g": [m.gravity.x, m.gravity.y, m.gravity.z],
            "rate": (r.x * r.x + r.y * r.y + r.z * r.z).squareRoot(),
            "t": m.timestamp,
        ]
    }
}
