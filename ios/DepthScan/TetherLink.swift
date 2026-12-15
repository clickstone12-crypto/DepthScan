import Foundation
import Network

/// USB cable mode. The phone listens on a TCP port; tether.py on the laptop
/// reaches it through Apple's USB link (the usbmux service iTunes installs) and
/// forwards everything to the server. No Wi-Fi, hotspot or cellular involved.
///
/// Messages both ways: UInt32 LE payload length | UInt8 kind | payload
///   kind 1 = depth frame packet, kind 2 = JSON text
final class TetherLink: FrameLink {
    static let port: UInt16 = 8766

    private let queue = DispatchQueue(label: "depthscan.tether")
    private var listener: NWListener?
    private var conn: NWConnection?
    private let lock = NSLock()
    private var _connected = false
    private var _inFlight = 0
    /// Two frames in flight hides the network round trip without letting a backlog build up.
    private let maxInFlight = 2

    var onState: ((Bool, String) -> Void)?
    var onText: ((String) -> Void)?

    var isConnected: Bool { lock.lock(); defer { lock.unlock() }; return _connected }
    var isBusy: Bool { lock.lock(); defer { lock.unlock() }; return _inFlight >= maxInFlight }

    func start() {
        close()
        do {
            let params = NWParameters.tcp
            params.allowLocalEndpointReuse = true
            guard let port = NWEndpoint.Port(rawValue: TetherLink.port) else { return }
            let l = try NWListener(using: params, on: port)
            l.newConnectionHandler = { [weak self] c in self?.accept(c) }
            l.stateUpdateHandler = { [weak self] state in
                switch state {
                case .ready:
                    self?.onState?(false, "Waiting for the laptop: plug in the cable and run tether.bat")
                case .failed(let e):
                    self?.onState?(false, "USB mode couldn't start: \(e.localizedDescription)")
                default:
                    break
                }
            }
            listener = l
            l.start(queue: queue)
        } catch {
            onState?(false, "USB mode couldn't start: \(error.localizedDescription)")
        }
    }

    func close() {
        listener?.cancel()
        listener = nil
        dropConnection()
    }

    private func dropConnection() {
        lock.lock()
        let c = conn
        conn = nil
        _connected = false
        _inFlight = 0
        lock.unlock()
        c?.cancel()
    }

    private func accept(_ c: NWConnection) {
        dropConnection()   // one laptop at a time; the newest wins
        lock.lock(); conn = c; lock.unlock()
        c.stateUpdateHandler = { [weak self, weak c] state in
            guard let self = self, let c = c else { return }
            switch state {
            case .ready:
                self.lock.lock(); self._connected = (c === self.conn); self.lock.unlock()
                self.onState?(true, "Connected over USB")
                self.readMessage(c)
            case .failed, .cancelled:
                self.lock.lock()
                let current = (c === self.conn)
                if current { self.conn = nil; self._connected = false; self._inFlight = 0 }
                self.lock.unlock()
                if current { self.onState?(false, "Laptop disconnected. Waiting for it to come back…") }
            default:
                break
            }
        }
        c.start(queue: queue)
    }

    private func readMessage(_ c: NWConnection) {
        c.receive(minimumIncompleteLength: 5, maximumLength: 5) { [weak self] head, _, done, err in
            guard let self = self else { return }
            guard err == nil, let head = head, head.count == 5 else {
                if done || err != nil { c.cancel() }
                return
            }
            let b = [UInt8](head)
            let len = Int(UInt32(b[0]) | UInt32(b[1]) << 8 | UInt32(b[2]) << 16 | UInt32(b[3]) << 24)
            let kind = b[4]
            if len == 0 { self.readMessage(c); return }
            if len > 4 * 1024 * 1024 { c.cancel(); return }   // garbage; start over
            c.receive(minimumIncompleteLength: len, maximumLength: len) { body, _, done2, err2 in
                guard err2 == nil, let body = body, body.count == len else {
                    if done2 || err2 != nil { c.cancel() }
                    return
                }
                if kind == 2, let s = String(data: body, encoding: .utf8) { self.onText?(s) }
                self.readMessage(c)
            }
        }
    }

    private static func frame(_ kind: UInt8, _ payload: Data) -> Data {
        var out = Data(capacity: payload.count + 5)
        var len = UInt32(payload.count).littleEndian
        withUnsafeBytes(of: &len) { out.append(contentsOf: $0) }
        out.append(kind)
        out.append(payload)
        return out
    }

    @discardableResult
    func trySend(_ data: Data) -> Bool {
        lock.lock()
        guard _connected, _inFlight < maxInFlight, let c = conn else { lock.unlock(); return false }
        _inFlight += 1
        lock.unlock()
        c.send(content: TetherLink.frame(1, data), completion: .contentProcessed { [weak self] err in
            guard let self = self else { return }
            self.lock.lock(); self._inFlight = max(0, self._inFlight - 1); self.lock.unlock()
            if let err = err { self.onState?(self.isConnected, "USB send failed: \(err.localizedDescription)") }
        })
        return true
    }

    func sendJSON(_ obj: [String: Any]) {
        lock.lock(); let c = conn; let ok = _connected; lock.unlock()
        guard ok, let c = c, let d = try? JSONSerialization.data(withJSONObject: obj) else { return }
        c.send(content: TetherLink.frame(2, d), completion: .contentProcessed { _ in })
    }
}
