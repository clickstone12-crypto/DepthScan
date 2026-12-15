import ARKit

/// Rear LiDAR through ARKit: 256x192 depth, color, and the phone's pose from
/// ARKit's tracking, so the computer doesn't have to guess where the phone is.
final class LidarSource: NSObject, ARSessionDelegate {
    private let session = ARSession()
    private let queue = DispatchQueue(label: "depthscan.lidar", qos: .userInitiated)
    private var frameIndex = 0
    private var lastTrackingNote = ""

    var shouldCapture: (() -> Bool)?
    var deliver: ((Data) -> Void)?
    var onMessage: ((String) -> Void)?
    /// Depth range the server cares about (meters), from the viewer's sliders.
    var range: (() -> ClosedRange<Float>?)?
    /// ARConfidenceLevel raw value: 0 low, 1 medium, 2 high.
    var minConfidence: UInt8 = 2

    static var isAvailable: Bool {
        ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
    }

    func start() {
        guard LidarSource.isAvailable else {
            onMessage?("This phone has no LiDAR sensor")
            return
        }
        frameIndex = 0
        session.delegate = self
        session.delegateQueue = queue
        let cfg = ARWorldTrackingConfiguration()
        cfg.frameSemantics = [.sceneDepth]
        session.run(cfg, options: [.resetTracking, .removeExistingAnchors])
        onMessage?("LiDAR started")
    }

    func stop() {
        session.pause()
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard case .normal = frame.camera.trackingState else { return }
        guard shouldCapture?() == true, let sceneDepth = frame.sceneDepth else { return }

        let depth = DepthConvert.encode(sceneDepth.depthMap, unitsPerMeter: DepthConvert.lidarUnits,
                                        range: range?(),
                                        confidence: sceneDepth.confidenceMap,
                                        minConfidence: minConfidence)
        guard let jpeg = JPEG.encode(frame.capturedImage, width: depth.width, height: depth.height) else { return }

        // ARKit intrinsics are for the full color image; scale them to the depth map.
        let K = frame.camera.intrinsics
        let res = frame.camera.imageResolution
        let sx = Double(depth.width) / Double(res.width)
        let sy = Double(depth.height) / Double(res.height)

        // Camera-to-world transform, column-major. The server converts ARKit's axes.
        let T = frame.camera.transform
        let cols = [T.columns.0, T.columns.1, T.columns.2, T.columns.3]
        let pose: [Double] = cols.flatMap { [Double($0.x), Double($0.y), Double($0.z), Double($0.w)] }

        frameIndex += 1
        var header: [String: Any] = [
            "type": "frame", "mode": "lidar", "index": frameIndex,
            "width": depth.width, "height": depth.height,
            "fx": Double(K.columns.0.x) * sx, "fy": Double(K.columns.1.y) * sy,
            "cx": Double(K.columns.2.x) * sx, "cy": Double(K.columns.2.y) * sy,
            "depthScale": Double(DepthConvert.lidarUnits),
            "depthEncoding": depth.encoding,
            "pose": pose,
            "t": frame.timestamp,
        ]
        if let imu = Motion.shared.snapshot() { header["imu"] = imu }
        if let packet = Packet.make(header: header, depth: depth.data, jpeg: jpeg) {
            deliver?(packet)
        }
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        let note: String
        switch camera.trackingState {
        case .normal: note = "LiDAR tracking OK"
        case .notAvailable: note = "LiDAR tracking not available"
        case .limited(let reason):
            switch reason {
            case .excessiveMotion: note = "LiDAR tracking limited: moving too fast"
            case .insufficientFeatures: note = "LiDAR tracking limited: not enough detail in view"
            case .initializing: note = "LiDAR tracking starting up, move the phone a little"
            case .relocalizing: note = "LiDAR tracking relocalizing"
            @unknown default: note = "LiDAR tracking limited"
            }
        }
        if note != lastTrackingNote {
            lastTrackingNote = note
            onMessage?(note)
        }
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        onMessage?("ARKit error: \(error.localizedDescription)")
    }
}
