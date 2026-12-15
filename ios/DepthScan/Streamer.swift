import Foundation

/// WebSocket connection to the DepthScan server on the computer.
/// Only one frame is ever in flight; if the network is slower than the camera,
/// new frames are dropped instead of piling up.
final class Streamer: NSObject, URLSessionWebSocketDelegate {
    private var session: URLSession!
    private var task: URLSessionWebSocketTask?
    private let lock = NSLock()
    private var _connected = false
    private var _busy = false

    /// Called with (connected, human-readable status). Not on the main thread.
    var onState: ((Bool, String) -> Void)?

    var isConnected: Bool { lock.lock(); defer { lock.unlock() }; return _connected }
    var isBusy: Bool { lock.lock(); defer { lock.unlock() }; return _busy }

    override init() {
        super.init()
        let cfg = URLSessionConfiguration.default
        cfg.waitsForConnectivity = false
        cfg.timeoutIntervalForRequest = 8
        session = URLSession(configuration: cfg, delegate: self, delegateQueue: nil)
    }

    /// Accepts "192.168.1.20", "192.168.1.20:8765" or a full ws:// URL.
    static func url(for host: String) -> URL? {
        var s = host.trimmingCharacters(in: .whitespacesAndNewlines)
        if s.isEmpty { return nil }
        if s.hasPrefix("http://") { s = "ws://" + String(s.dropFirst(7)) }
        if !s.contains("://") {
            if !s.contains(":") { s += ":8765" }
            s = "ws://" + s
        }
        if !s.contains("/ws/") { s += "/ws/phone" }
        return URL(string: s)
    }

    func connect(host: String) {
        disconnect()
        guard let url = Streamer.url(for: host) else {
            onState?(false, "Type your computer's address first")
            return
        }
        let t = session.webSocketTask(with: url)
        t.maximumMessageSize = 32 * 1024 * 1024
        lock.lock(); task = t; lock.unlock()
        onState?(false, "Connecting to \(url.host ?? "")…")
        t.resume()
        receive(t)
    }

    func disconnect() {
        lock.lock()
        let t = task
        task = nil
        _connected = false
        _busy = false
        lock.unlock()
        t?.cancel(with: .goingAway, reason: nil)
    }

    /// Returns false (and sends nothing) if not connected or a frame is still sending.
    @discardableResult
    func trySend(_ data: Data) -> Bool {
        lock.lock()
        guard _connected, !_busy, let t = task else { lock.unlock(); return false }
        _busy = true
        lock.unlock()
        t.send(.data(data)) { [weak self] err in
            guard let self = self else { return }
            self.lock.lock(); self._busy = false; self.lock.unlock()
            if let err = err { self.onState?(self.isConnected, "Send failed: \(err.localizedDescription)") }
        }
        return true
    }

    func sendJSON(_ obj: [String: Any]) {
        lock.lock(); let t = task; let ok = _connected; lock.unlock()
        guard ok, let t = t,
              let d = try? JSONSerialization.data(withJSONObject: obj),
              let s = String(data: d, encoding: .utf8) else { return }
        t.send(.string(s)) { _ in }
    }

    /// Shows up in the log panel of the web viewer.
    func log(_ msg: String) {
        sendJSON(["type": "log", "msg": msg])
    }

    private func receive(_ t: URLSessionWebSocketTask) {
        t.receive { [weak self] result in
            guard let self = self else { return }
            self.lock.lock(); let current = (t === self.task); self.lock.unlock()
            guard current else { return }
            switch result {
            case .success:
                self.receive(t)  // the server doesn't send the phone anything yet
            case .failure(let e):
                self.lock.lock(); self._connected = false; self._busy = false; self.lock.unlock()
                self.onState?(false, Streamer.explain(e))
            }
        }
    }

    private static func explain(_ e: Error) -> String {
        let ns = e as NSError
        switch ns.code {
        case NSURLErrorTimedOut, NSURLErrorCannotConnectToHost:
            return "Couldn't reach the computer. Same Wi-Fi? Server running? Firewall allowed?"
        case NSURLErrorNotConnectedToInternet:
            return "No network. If iOS asked about Local Network access, allow it and tap Connect again."
        default:
            return "Disconnected: \(e.localizedDescription)"
        }
    }

    // MARK: URLSessionWebSocketDelegate

    func urlSession(_ session: URLSession, webSocketTask: URLSessionWebSocketTask,
                    didOpenWithProtocol proto: String?) {
        lock.lock()
        let current = (webSocketTask === task)
        if current { _connected = true }
        lock.unlock()
        if current { onState?(true, "Connected") }
    }

    func urlSession(_ session: URLSession, webSocketTask: URLSessionWebSocketTask,
                    didCloseWith closeCode: URLSessionWebSocketTask.CloseCode, reason: Data?) {
        lock.lock()
        let current = (webSocketTask === task)
        if current { _connected = false; _busy = false }
        lock.unlock()
        if current { onState?(false, "Server closed the connection") }
    }
}
