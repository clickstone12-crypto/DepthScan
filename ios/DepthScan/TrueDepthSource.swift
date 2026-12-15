import AVFoundation

/// Front-facing TrueDepth (Face ID) camera: depth plus matching color.
/// No pose is available, so the server tracks the phone from the depth itself,
/// helped by the gyro readings sent with each frame.
final class TrueDepthSource: NSObject, AVCaptureDataOutputSynchronizerDelegate {
    private let session = AVCaptureSession()
    private let queue = DispatchQueue(label: "depthscan.truedepth", qos: .userInitiated)
    private let videoOut = AVCaptureVideoDataOutput()
    private let depthOut = AVCaptureDepthDataOutput()
    private var device: AVCaptureDevice?
    private var sync: AVCaptureDataOutputSynchronizer?
    private var frameIndex = 0
    private var warnedNoCalibration = false

    /// Asked before each frame is converted; return false to skip it.
    var shouldCapture: (() -> Bool)?
    var deliver: ((Data) -> Void)?
    var onMessage: ((String) -> Void)?
    /// Depth range the server cares about (meters), from the viewer's sliders.
    var range: (() -> ClosedRange<Float>?)?

    static var isAvailable: Bool {
        AVCaptureDevice.default(.builtInTrueDepthCamera, for: .video, position: .front) != nil
    }

    /// detail = 640x480 depth, otherwise 320x240 (4x less data, tracks more smoothly).
    func start(detail: Bool) {
        AVCaptureDevice.requestAccess(for: .video) { [weak self] granted in
            guard let self = self else { return }
            guard granted else {
                self.onMessage?("Camera access is off. Turn it on in Settings → DepthScan.")
                return
            }
            self.queue.async {
                do {
                    if self.sync == nil { try self.configure() }
                    try self.pickDepthFormat(detail: detail)
                } catch {
                    self.onMessage?("TrueDepth setup failed: \(error.localizedDescription)")
                    return
                }
                self.frameIndex = 0
                if !self.session.isRunning { self.session.startRunning() }
            }
        }
    }

    func stop() {
        queue.async { if self.session.isRunning { self.session.stopRunning() } }
    }

    private func fail(_ msg: String) -> NSError {
        NSError(domain: "DepthScan", code: 1, userInfo: [NSLocalizedDescriptionKey: msg])
    }

    private func configure() throws {
        guard let device = AVCaptureDevice.default(.builtInTrueDepthCamera, for: .video, position: .front) else {
            throw fail("This phone has no TrueDepth camera")
        }
        self.device = device
        session.beginConfiguration()
        defer { session.commitConfiguration() }
        session.sessionPreset = .vga640x480

        let input = try AVCaptureDeviceInput(device: device)
        guard session.canAddInput(input) else { throw fail("Can't use the TrueDepth camera") }
        session.addInput(input)

        videoOut.videoSettings = [kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA]
        videoOut.alwaysDiscardsLateVideoFrames = true
        guard session.canAddOutput(videoOut) else { throw fail("Can't add the color output") }
        session.addOutput(videoOut)

        guard session.canAddOutput(depthOut) else { throw fail("Can't add the depth output") }
        session.addOutput(depthOut)
        depthOut.isFilteringEnabled = false        // raw depth: no hole filling or smoothing
        depthOut.alwaysDiscardsLateDepthData = true
        depthOut.connection(with: .depthData)?.isEnabled = true

        // Keep both streams un-mirrored so depth and color line up with the calibration.
        for c in [videoOut.connection(with: .video), depthOut.connection(with: .depthData)].compactMap({ $0 }) {
            if c.isVideoMirroringSupported {
                c.automaticallyAdjustsVideoMirroring = false
                c.isVideoMirrored = false
            }
        }

        let s = AVCaptureDataOutputSynchronizer(dataOutputs: [videoOut, depthOut])
        s.setDelegate(self, queue: queue)
        sync = s
    }

    private func pickDepthFormat(detail: Bool) throws {
        guard let device = device else { return }
        let formats = device.activeFormat.supportedDepthDataFormats.filter {
            let t = CMFormatDescriptionGetMediaSubType($0.formatDescription)
            return t == kCVPixelFormatType_DepthFloat32 || t == kCVPixelFormatType_DepthFloat16
        }
        func width(_ f: AVCaptureDevice.Format) -> Int32 {
            CMVideoFormatDescriptionGetDimensions(f.formatDescription).width
        }
        let sorted = formats.sorted { width($0) < width($1) }
        // Fast: the smallest format at least 320 wide. Detail: the biggest.
        let pick = detail ? sorted.last : (sorted.first { width($0) >= 320 } ?? sorted.last)
        guard let best = pick else { return }
        try device.lockForConfiguration()
        device.activeDepthDataFormat = best
        device.unlockForConfiguration()
        let dims = CMVideoFormatDescriptionGetDimensions(best.formatDescription)
        onMessage?("TrueDepth ready: \(dims.width)x\(dims.height) depth")
    }

    func dataOutputSynchronizer(_ synchronizer: AVCaptureDataOutputSynchronizer,
                                didOutput collection: AVCaptureSynchronizedDataCollection) {
        guard shouldCapture?() == true else { return }
        guard let sd = collection.synchronizedData(for: depthOut) as? AVCaptureSynchronizedDepthData,
              !sd.depthDataWasDropped,
              let sv = collection.synchronizedData(for: videoOut) as? AVCaptureSynchronizedSampleBufferData,
              !sv.sampleBufferWasDropped,
              let pixels = CMSampleBufferGetImageBuffer(sv.sampleBuffer) else { return }
        let imu = Motion.shared.snapshot()

        var depthData = sd.depthData
        if depthData.depthDataType != kCVPixelFormatType_DepthFloat32 {
            depthData = depthData.converting(toDepthDataType: kCVPixelFormatType_DepthFloat32)
        }
        let depth = DepthConvert.encode(depthData.depthDataMap, unitsPerMeter: DepthConvert.trueDepthUnits,
                                        range: range?())
        guard let jpeg = JPEG.encode(pixels, width: depth.width, height: depth.height) else { return }

        // Intrinsics are given for a reference size; scale them to the depth map.
        let fx, fy, cx, cy: Double
        if let cal = depthData.cameraCalibrationData {
            let K = cal.intrinsicMatrix
            let s = Double(depth.width) / Double(cal.intrinsicMatrixReferenceDimensions.width)
            fx = Double(K.columns.0.x) * s
            fy = Double(K.columns.1.y) * s
            cx = Double(K.columns.2.x) * s
            cy = Double(K.columns.2.y) * s
        } else {
            if !warnedNoCalibration {
                warnedNoCalibration = true
                onMessage?("No camera calibration from iOS, using an estimate. Scans may be slightly off in scale.")
            }
            fx = Double(depth.width) * 0.9; fy = fx
            cx = Double(depth.width) / 2; cy = Double(depth.height) / 2
        }

        frameIndex += 1
        // Every few frames, send iOS's lens-distortion table so the server can straighten
        // the depth map (without it, flat surfaces bow toward the edges).
        var distortion: [String: Any]?
        if frameIndex % 15 == 1, let cal = depthData.cameraCalibrationData,
           let table = cal.lensDistortionLookupTable {
            let values: [Double] = table.withUnsafeBytes { raw in
                raw.bindMemory(to: Float32.self).map { Double($0) }
            }
            let c = cal.lensDistortionCenter
            let ref = cal.intrinsicMatrixReferenceDimensions
            distortion = ["table": values, "center": [Double(c.x), Double(c.y)],
                          "ref": [Double(ref.width), Double(ref.height)]]
        }
        var header: [String: Any] = [
            "type": "frame", "mode": "truedepth", "index": frameIndex,
            "width": depth.width, "height": depth.height,
            "fx": fx, "fy": fy, "cx": cx, "cy": cy,
            "depthScale": Double(DepthConvert.trueDepthUnits),
            "depthEncoding": depth.encoding,
            "t": CMTimeGetSeconds(sd.timestamp),
        ]
        if let imu = imu { header["imu"] = imu }
        if let distortion = distortion { header["distortion"] = distortion }
        if let packet = Packet.make(header: header, depth: depth.data, jpeg: jpeg) {
            deliver?(packet)
        }
    }
}
