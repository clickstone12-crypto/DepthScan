import CoreImage
import CoreVideo
import Foundation
import ImageIO

/// Wire format sent to the server, one message per frame:
///   "DSCN" | UInt32 little-endian header length | JSON header | depth | JPEG color
enum Packet {
    static func make(header: [String: Any], depth: Data, jpeg: Data) -> Data? {
        var h = header
        h["depthBytes"] = depth.count
        h["jpegBytes"] = jpeg.count
        guard let json = try? JSONSerialization.data(withJSONObject: h) else { return nil }
        var out = Data()
        out.reserveCapacity(8 + json.count + depth.count + jpeg.count)
        out.append(contentsOf: Array("DSCN".utf8))
        var len = UInt32(json.count).littleEndian
        withUnsafeBytes(of: &len) { out.append(contentsOf: $0) }
        out.append(json)
        out.append(depth)
        out.append(jpeg)
        return out
    }
}

enum DepthConvert {
    /// Depth is sent as UInt16 in steps of 1/unitsPerMeter meters. 0 means "no data".
    /// TrueDepth uses 0.5 mm steps and LiDAR 1 mm: finer than either sensor's noise,
    /// but coarse enough to compress well.
    static let trueDepthUnits: Float = 2000
    static let lidarUnits: Float = 1000

    struct Encoded {
        let data: Data
        let width: Int
        let height: Int
        let encoding: String
    }

    /// Converts a Float32 depth map in meters to UInt16, stores each pixel as the
    /// difference from its left neighbor (smooth surfaces turn into lots of small
    /// numbers) and DEFLATE-compresses it. Usually 3-5x smaller than raw.
    /// Pixels with confidence below `minConfidence` (LiDAR only) are zeroed, and so is
    /// anything outside `range` (meters): the server would ignore it anyway, and runs of
    /// zeros cost almost nothing to send.
    static func encode(_ buf: CVPixelBuffer,
                       unitsPerMeter: Float,
                       range: ClosedRange<Float>? = nil,
                       confidence: CVPixelBuffer? = nil,
                       minConfidence: UInt8 = 0) -> Encoded {
        let lo = range?.lowerBound ?? 0
        let hi = range?.upperBound ?? .greatestFiniteMagnitude
        CVPixelBufferLockBaseAddress(buf, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buf, .readOnly) }
        if let c = confidence { CVPixelBufferLockBaseAddress(c, .readOnly) }
        defer { if let c = confidence { CVPixelBufferUnlockBaseAddress(c, .readOnly) } }

        let w = CVPixelBufferGetWidth(buf)
        let h = CVPixelBufferGetHeight(buf)
        let rowBytes = CVPixelBufferGetBytesPerRow(buf)
        var raw = Data(count: w * h * 2)
        guard let base = CVPixelBufferGetBaseAddress(buf) else {
            return Encoded(data: raw, width: w, height: h, encoding: "raw")
        }

        var confBase: UnsafeMutableRawPointer?
        var confRow = 0
        if let c = confidence, CVPixelBufferGetWidth(c) == w, CVPixelBufferGetHeight(c) == h {
            confBase = CVPixelBufferGetBaseAddress(c)
            confRow = CVPixelBufferGetBytesPerRow(c)
        }

        raw.withUnsafeMutableBytes { rawBuf in
            let dst = rawBuf.bindMemory(to: UInt16.self)
            for y in 0..<h {
                let row = base.advanced(by: y * rowBytes).assumingMemoryBound(to: Float32.self)
                let crow = confBase?.advanced(by: y * confRow).assumingMemoryBound(to: UInt8.self)
                var prev: UInt16 = 0
                for x in 0..<w {
                    var v: UInt16 = 0
                    let d = row[x]
                    if d.isFinite && d > 0 && d >= lo && d <= hi {
                        let s = d * unitsPerMeter
                        if s < 65535 { v = UInt16(s) }
                    }
                    if let crow = crow, crow[x] < minConfidence { v = 0 }
                    dst[y * w + x] = (v &- prev).littleEndian
                    prev = v
                }
            }
        }
        if let packed = try? (raw as NSData).compressed(using: .zlib) as Data {
            return Encoded(data: packed, width: w, height: h, encoding: "delta-deflate")
        }
        // Compression failed (shouldn't happen): undo the delta step and send raw.
        raw.withUnsafeMutableBytes { rawBuf in
            let p = rawBuf.bindMemory(to: UInt16.self)
            for y in 0..<h {
                var acc: UInt16 = 0
                for x in 0..<w {
                    acc = acc &+ UInt16(littleEndian: p[y * w + x])
                    p[y * w + x] = acc.littleEndian
                }
            }
        }
        return Encoded(data: raw, width: w, height: h, encoding: "raw")
    }
}

enum JPEG {
    private static let context = CIContext()
    private static let srgb = CGColorSpace(name: CGColorSpace.sRGB)!

    /// Scales a camera frame to fit `width` x `height`, at most 320 wide (it's only
    /// for the viewfinder and coloring the scan), and JPEG-encodes it.
    static func encode(_ pb: CVPixelBuffer, width: Int, height: Int, quality: CGFloat = 0.5) -> Data? {
        var width = width, height = height
        if width > 320 { height = height * 320 / width; width = 320 }
        let img = CIImage(cvPixelBuffer: pb)
        let sx = CGFloat(width) / img.extent.width
        let sy = CGFloat(height) / img.extent.height
        let scaled = img.transformed(by: CGAffineTransform(scaleX: sx, y: sy))
            .cropped(to: CGRect(x: 0, y: 0, width: width, height: height))
        let key = CIImageRepresentationOption(rawValue: kCGImageDestinationLossyCompressionQuality as String)
        return context.jpegRepresentation(of: scaled, colorSpace: srgb, options: [key: quality])
    }
}
