import Foundation

/// A way to get frames to the server: Wi-Fi/Tailscale (WebSocket) or USB cable.
/// Only one frame is ever in flight; if the link is slower than the camera,
/// new frames are skipped instead of piling up.
protocol FrameLink: AnyObject {
    var isConnected: Bool { get }
    var isBusy: Bool { get }
    /// (connected, human-readable status). Not called on the main thread.
    var onState: ((Bool, String) -> Void)? { get set }
    /// JSON text messages from the server (tracking state etc.).
    var onText: ((String) -> Void)? { get set }
    @discardableResult func trySend(_ data: Data) -> Bool
    func sendJSON(_ obj: [String: Any])
    func close()
}

extension FrameLink {
    /// Shows up in the log panel of the web viewer.
    func log(_ msg: String) { sendJSON(["type": "log", "msg": msg]) }
}

/// WebSocket straight to the server over Wi-Fi, cellular or Tailscale.
final class Streamer: NSObject, URLSessionWebSocketDelegate, FrameLink {
    private var session: URLSession!
    private var task: URLSessionWebSocketTask?
    private let lock = NSLock()
    private var _connected = false
    private var _inFlight = 0
    /// Two frames in flight hides the network round trip without letting a backlog build up.
    private let maxInFlight = 2

    var onState: ((Bool, String) -> Void)?
    var onText: ((String) -> Void)?

    var isConnected: Bool { lock.lock(); defer { lock.unlock() }; return _connected }
    var isBusy: Bool { lock.lock(); defer { lock.unlock() }; return _inFlight >= maxInFlight }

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
        close()
        guard let url = Streamer.url(for: host) else {
            onState?(false, "Type the server's address first")
            return
        }
        let t = session.webSocketTask(with: url)
        t.maximumMessageSize = 32 * 1024 * 1024
        lock.lock(); task = t; lock.unlock()
        onState?(false, "Connecting to \(url.host ?? "")…")
        t.resume()
        receive(t)
    }

    func close() {
        lock.lock()
        let t = task
        task = nil
        _connected = false
        _inFlight = 0
        lock.unlock()
        t?.cancel(with: .goingAway, reason: nil)
    }

    @discardableResult
    func trySend(_ data: Data) -> Bool {
        lock.lock()
        guard _connected, _inFlight < maxInFlight, let t = task else { lock.unlock(); return false }
        _inFlight += 1
        lock.unlock()
        t.send(.data(data)) { [weak self] err in
            guard let self = self else { return }
            self.lock.lock(); self._inFlight = max(0, self._inFlight - 1); self.lock.unlock()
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

    private func receive(_ t: URLSessionWebSocketTask) {
        t.receive { [weak self] result in
            guard let self = self else { return }
            self.lock.lock(); let current = (t === self.task); self.lock.unlock()
            guard current else { return }
            switch result {
            case .success(let message):
                if case .string(let s) = message { self.onText?(s) }
                self.receive(t)
            case .failure(let e):
                self.lock.lock(); self._connected = false; self._inFlight = 0; self.lock.unlock()
                self.onState?(false, Streamer.explain(e))
            }
        }
    }

    private static func explain(_ e: Error) -> String {
        let ns = e as NSError
        switch ns.code {
        case NSURLErrorTimedOut, NSURLErrorCannotConnectToHost:
            return "Couldn't reach the server. Is Tailscale on? Is the address right?"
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
        if current { onState?(true, "Connected over the network") }
    }

    func urlSession(_ session: URLSession, webSocketTask: URLSessionWebSocketTask,
                    didCloseWith closeCode: URLSessionWebSocketTask.CloseCode, reason: Data?) {
        lock.lock()
        let current = (webSocketTask === task)
        if current { _connected = false; _inFlight = 0 }
        lock.unlock()
        if current { onState?(false, "Server closed the connection") }
    }
}
