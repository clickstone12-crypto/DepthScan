import QuartzCore
import UIKit

/// While tracking is lost, buzzes you back to where it was last working, like a
/// metal detector: the closer the phone points to that last good view, the faster
/// and stronger the taps. Turning toward it speeds them up a bit more; turning away
/// slows them down. Right on target it becomes a quick steady tick.
///
/// It runs on the phone's own gyro at 60 Hz, so it reacts instantly instead of
/// waiting for the server. It only knows which way the phone points, not where it
/// is, so hold the phone about where you were and turn it until the buzz races.
final class ReturnGuide {
    private let tap = UIImpactFeedbackGenerator(style: .heavy)
    private var timer: Timer?
    private var target: (Double, Double, Double, Double)?
    private var lastTap: CFTimeInterval = 0
    private var lastAngle: Double?
    private var lastTime: CFTimeInterval = 0
    private var approach = 0.0          // smoothed degrees per second, negative = getting closer
    private var startAt: CFTimeInterval = 0

    var isRunning: Bool { timer != nil }

    /// q: the attitude (x, y, z, w) the server last tracked at.
    func start(towards q: [Double]) {
        guard q.count == 4 else { return }
        stop()
        target = (q[0], q[1], q[2], q[3])
        lastAngle = nil
        approach = 0
        // Give the "lost" buzz a moment to itself before the guide starts tapping.
        startAt = CACurrentMediaTime() + 0.5
        tap.prepare()
        let t = Timer(timeInterval: 1.0 / 60.0, repeats: true) { [weak self] _ in self?.tick() }
        RunLoop.main.add(t, forMode: .common)
        timer = t
    }

    func stop() {
        timer?.invalidate()
        timer = nil
        target = nil
    }

    private func tick() {
        guard let target = target, let now = Motion.shared.attitude() else { return }
        let t = CACurrentMediaTime()
        // Angle between the two attitudes: 2·acos(|q1·q2|).
        let dot = abs(target.0 * now.0 + target.1 * now.1 + target.2 * now.2 + target.3 * now.3)
        let angle = 2 * acos(min(1, dot)) * 180 / .pi

        if let a = lastAngle, t > lastTime {
            let rate = (angle - a) / (t - lastTime)
            approach += (rate - approach) * 0.15
        }
        lastAngle = angle
        lastTime = t
        guard t >= startAt else { return }

        // Closeness: 1 right on the last good view, 0 at 70° or more away.
        let c = max(0, 1 - angle / 70)
        var interval: Double
        var strength: Double
        if angle < 4 {
            interval = 0.07                       // on target: quick steady tick
            strength = 1.0
        } else {
            interval = 1.1 - 0.95 * c * c         // 1.1 s far away, ~0.15 s close
            strength = 0.2 + 0.7 * c
            if approach < -8 {                    // turning toward it
                interval *= 0.65
                strength += 0.1
            } else if approach > 8 {              // turning away
                interval *= 1.3
                strength -= 0.1
            }
        }
        if t - lastTap >= interval {
            tap.impactOccurred(intensity: CGFloat(min(1, max(0.15, strength))))
            tap.prepare()
            lastTap = t
        }
    }
}
