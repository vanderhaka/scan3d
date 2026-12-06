import Accelerate
import CoreGraphics
import Foundation
import ImageIO
import simd
#if !targetEnvironment(simulator)
import RealityKit
#endif

/// Pre-reconstruction algorithmic frame curator.
///
/// Photogrammetry feature matching scales as O(N^2) in `.unordered` mode, and motion-blurred or
/// near-duplicate frames both slow down reconstruction and smear multi-view stereo depth maps.
/// `FrameCurator` scores every captured frame's true focus sharpness (3x3 Accelerate `vImage`
/// Laplacian variance on the central object ROI + exposure penalty), clusters near-identical
/// camera angles via iOS 18 `PhotogrammetrySample` poses, and creates a zero-copy APFS hard-link
/// directory containing the sharpest well-distributed angles (keeping all sidecar depth/gravity files intact).
enum FrameCurator {
    struct FrameCandidate: Sendable, Equatable {
        let id: Int
        let stem: String
        /// Laplacian variance sharpness score (higher = sharper edges/texture).
        let sharpness: Double
        /// Exposure health in [0, 1] (penalizes severely under/over-exposed frames).
        let exposureScore: Double
        /// Normalized camera look direction (or unit position relative to object center) when known.
        let viewDirection: SIMD3<Float>?
        let scanPassID: Int

        var compositeScore: Double {
            sharpness * (0.35 + 0.65 * exposureScore)
        }
    }

    struct CurationDecision: Sendable, Equatable {
        let keptIDs: Set<Int>
        let droppedBlurryCount: Int
        let droppedRedundantCount: Int
        let totalCount: Int

        var keptCount: Int { keptIDs.count }
        var droppedTotal: Int { droppedBlurryCount + droppedRedundantCount }
    }

    struct DirectoryCurationResult: Sendable {
        let inputDirectory: URL
        let didPrune: Bool
        let totalFrames: Int
        let keptFrames: Int
        let droppedBlurry: Int
        let droppedRedundant: Int

        var summaryBadge: String? {
            guard didPrune, droppedTotal > 0 else { return nil }
            return "Kept \(keptFrames) sharpest angles (pruned \(droppedTotal) blurry/duplicate)"
        }

        private var droppedTotal: Int { droppedBlurry + droppedRedundant }
    }

    // MARK: - Pure Image Sharpness & Exposure Scoring (vImage Laplacian Variance)

    /// Computes Laplacian variance sharpness and exposure health on the central 60% ROI of a `CGImage`.
    static func scoreImage(_ image: CGImage) -> (sharpness: Double, exposure: Double) {
        let fullW = image.width
        let fullH = image.height
        guard fullW >= 16, fullH >= 16 else { return (0, 0) }

        // Crop to central 60% ROI where the scanned object sits (ignoring background bokeh).
        let roiW = max(16, Int(Double(fullW) * 0.60))
        let roiH = max(16, Int(Double(fullH) * 0.60))
        let roiX = (fullW - roiW) / 2
        let roiY = (fullH - roiH) / 2
        let cropped = image.cropping(to: CGRect(x: roiX, y: roiY, width: roiW, height: roiH)) ?? image

        let w = cropped.width
        let h = cropped.height
        let pixelCount = w * h
        guard pixelCount >= 64 else { return (0, 0) }

        var luma = [UInt8](repeating: 0, count: pixelCount)
        let colorSpace = CGColorSpaceCreateDeviceGray()
        let rendered = luma.withUnsafeMutableBytes { ptr -> Bool in
            guard let base = ptr.baseAddress,
                  let ctx = CGContext(
                      data: base,
                      width: w,
                      height: h,
                      bitsPerComponent: 8,
                      bytesPerRow: w,
                      space: colorSpace,
                      bitmapInfo: CGImageAlphaInfo.none.rawValue
                  ) else { return false }
            ctx.interpolationQuality = .low
            ctx.draw(cropped, in: CGRect(x: 0, y: 0, width: w, height: h))
            return true
        }
        guard rendered else { return (0, 0) }

        // Exposure health: penalize frames with >35% clipped pure black (<8) or blown white (>247).
        var clippedDark = 0
        var clippedBright = 0
        for px in luma {
            if px < 8 { clippedDark += 1 }
            else if px > 247 { clippedBright += 1 }
        }
        let clippedFraction = Double(clippedDark + clippedBright) / Double(pixelCount)
        let exposureScore = max(0.1, min(1.0, 1.0 - max(0.0, clippedFraction - 0.12) * 1.6))

        // Convert UInt8 luma -> Float for exact Accelerate vImage 3x3 Laplacian convolution.
        var lumaFloat = [Float](repeating: 0, count: pixelCount)
        vDSP_vfltu8(luma, 1, &lumaFloat, 1, vDSP_Length(pixelCount))

        var laplacian = [Float](repeating: 0, count: pixelCount)
        var kernel: [Float] = [
            0,  1, 0,
            1, -4, 1,
            0,  1, 0,
        ]
        lumaFloat.withUnsafeMutableBufferPointer { srcPtr in
            laplacian.withUnsafeMutableBufferPointer { dstPtr in
                var srcBuf = vImage_Buffer(
                    data: srcPtr.baseAddress,
                    height: vImagePixelCount(h),
                    width: vImagePixelCount(w),
                    rowBytes: w * MemoryLayout<Float>.size
                )
                var dstBuf = vImage_Buffer(
                    data: dstPtr.baseAddress,
                    height: vImagePixelCount(h),
                    width: vImagePixelCount(w),
                    rowBytes: w * MemoryLayout<Float>.size
                )
                vImageConvolve_PlanarF(
                    &srcBuf,
                    &dstBuf,
                    nil,
                    0,
                    0,
                    &kernel,
                    3,
                    3,
                    0,
                    vImage_Flags(kvImageEdgeExtend)
                )
            }
        }

        // Compute variance of interior Laplacian pixels (skip 1px border).
        var mean: Float = 0
        var meanSq: Float = 0
        vDSP_meanv(laplacian, 1, &mean, vDSP_Length(pixelCount))
        vDSP_measqv(laplacian, 1, &meanSq, vDSP_Length(pixelCount))
        let variance = max(0.0, Double(meanSq - mean * mean))
        return (variance, exposureScore)
    }

    /// Hardware-accelerated downsampled thumbnail decode + Laplacian sharpness scoring from disk.
    static func scoreImageFile(at url: URL, maxDimension: Int = 512) -> (sharpness: Double, exposure: Double) {
        let sourceOpts: [CFString: Any] = [kCGImageSourceShouldCache: false]
        guard let src = CGImageSourceCreateWithURL(url as CFURL, sourceOpts as CFDictionary) else {
            return (0, 0)
        }
        let thumbOpts: [CFString: Any] = [
            kCGImageSourceCreateThumbnailFromImageAlways: true,
            kCGImageSourceCreateThumbnailWithTransform: false,
            kCGImageSourceShouldCacheImmediately: false,
            kCGImageSourceThumbnailMaxPixelSize: maxDimension,
        ]
        guard let cgImage = CGImageSourceCreateThumbnailAtIndex(src, 0, thumbOpts as CFDictionary) else {
            return (0, 0)
        }
        return scoreImage(cgImage)
    }

    // MARK: - Pure Selection Algorithm (Blur Outliers + Angular Deduplication)

    /// Selects the sharpest, best-distributed frames while guaranteeing minimum coverage safety.
    static func selectBestFrames(
        from candidates: [FrameCandidate],
        minAngleDegrees: Float,
        minimumProtectedCount: Int = 22
    ) -> CurationDecision {
        let total = candidates.count
        guard total > minimumProtectedCount else {
            return CurationDecision(
                keptIDs: Set(candidates.map(\.id)),
                droppedBlurryCount: 0,
                droppedRedundantCount: 0,
                totalCount: total
            )
        }

        // 1. Identify severe blur outliers relative to median sharpness (capped at 20% of shots).
        let sortedScores = candidates.map(\.compositeScore).sorted()
        let medianScore = sortedScores[sortedScores.count / 2]
        let blurCutoff = medianScore * 0.32
        let maxBlurDrops = max(0, min(total - minimumProtectedCount, Int(Double(total) * 0.20)))

        var droppedBlurry = Set<Int>()
        if medianScore > 1e-3, maxBlurDrops > 0 {
            let blurryCandidates = candidates
                .filter { $0.compositeScore < blurCutoff }
                .sorted { $0.compositeScore < $1.compositeScore }
            for item in blurryCandidates.prefix(maxBlurDrops) {
                droppedBlurry.insert(item.id)
            }
        }

        // 2. Angular pose deduplication: sort remaining frames sharpest-first so greedy suppression
        // always preserves the crispest shot inside each `minAngleDegrees` cone!
        let remaining = candidates
            .filter { !droppedBlurry.contains($0.id) }
            .sorted { $0.compositeScore > $1.compositeScore }

        let cosThreshold = cos(minAngleDegrees * (.pi / 180.0))
        var kept: [FrameCandidate] = []
        var redundant: [FrameCandidate] = []

        for cand in remaining {
            if let dir = cand.viewDirection, simd_length_squared(dir) > 0.5 {
                let nDir = simd_normalize(dir)
                let tooClose = kept.contains { existing in
                    guard existing.scanPassID == cand.scanPassID,
                          let eDir = existing.viewDirection,
                          simd_length_squared(eDir) > 0.5 else { return false }
                    return simd_dot(nDir, simd_normalize(eDir)) > cosThreshold
                }
                if tooClose {
                    redundant.append(cand)
                    continue
                }
            }
            kept.append(cand)
        }

        // Safety floor: if aggressive angular pruning dipped below `minimumProtectedCount`, restore
        // the sharpest redundant frames until the floor is met.
        if kept.count < minimumProtectedCount {
            let needed = minimumProtectedCount - kept.count
            kept.append(contentsOf: redundant.prefix(needed))
            redundant = Array(redundant.dropFirst(min(needed, redundant.count)))
        }

        return CurationDecision(
            keptIDs: Set(kept.map(\.id)),
            droppedBlurryCount: droppedBlurry.count,
            droppedRedundantCount: redundant.count,
            totalCount: total
        )
    }

    // MARK: - Directory Curation Pipeline (Zero-Copy APFS Hard-Links + Sidecar Integrity)

    /// Curates an `ObjectCaptureSession` images directory into a sibling `CuratedImages/` folder
    /// using instant APFS hard-links (preserving every companion depth/gravity/mask sidecar file).
    static func curateCaptureDirectory(
        imagesDirectory: URL,
        detail: CaptureDetail
    ) -> DirectoryCurationResult {
        let manager = FileManager.default
        guard let allURLs = try? manager.contentsOfDirectory(
            at: imagesDirectory,
            includingPropertiesForKeys: [.isRegularFileKey],
            options: [.skipsHiddenFiles]
        ) else {
            return DirectoryCurationResult(
                inputDirectory: imagesDirectory,
                didPrune: false,
                totalFrames: 0,
                keptFrames: 0,
                droppedBlurry: 0,
                droppedRedundant: 0
            )
        }

        let imageExts: Set<String> = ["heic", "jpg", "jpeg", "png"]
        let primaryImages = allURLs
            .filter { imageExts.contains($0.pathExtension.lowercased()) }
            .sorted { $0.lastPathComponent < $1.lastPathComponent }

        let minProtected = max(detail.minimumShots + 4, 22)
        guard primaryImages.count > minProtected else {
            return DirectoryCurationResult(
                inputDirectory: imagesDirectory,
                didPrune: false,
                totalFrames: primaryImages.count,
                keptFrames: primaryImages.count,
                droppedBlurry: 0,
                droppedRedundant: 0
            )
        }

        // Score all primary frames in parallel across performance cores.
        let count = primaryImages.count
        var scored = [FrameCandidate?](repeating: nil, count: count)
        scored.withUnsafeMutableBufferPointer { buffer in
            nonisolated(unsafe) let ptr = buffer.baseAddress!
            DispatchQueue.concurrentPerform(iterations: count) { i in
                let url = primaryImages[i]
                let stem = url.deletingPathExtension().lastPathComponent
                let (sharp, exp) = scoreImageFile(at: url, maxDimension: 512)
                let (viewDir, passID) = extractPoseInfo(from: url)
                ptr[i] = FrameCandidate(
                    id: i,
                    stem: stem,
                    sharpness: sharp,
                    exposureScore: exp,
                    viewDirection: viewDir,
                    scanPassID: passID
                )
            }
        }

        let candidates = scored.compactMap { $0 }
        let minAngle: Float = switch detail {
        case .fast: 4.5
        case .standard: 3.0
        case .high: 2.0
        }

        let decision = selectBestFrames(
            from: candidates,
            minAngleDegrees: minAngle,
            minimumProtectedCount: minProtected
        )

        guard decision.droppedTotal > 0 else {
            return DirectoryCurationResult(
                inputDirectory: imagesDirectory,
                didPrune: false,
                totalFrames: count,
                keptFrames: count,
                droppedBlurry: 0,
                droppedRedundant: 0
            )
        }

        // Build zero-copy APFS hard-linked `CuratedImages/` directory, grouping all sidecars by shot stem
        // (e.g. `IMG_0001.HEIC`, `IMG_0001_depth.TIF`, `IMG_0001_gravity.TXT`) so metadata stays intact!
        let keptStems = Set(candidates.filter { decision.keptIDs.contains($0.id) }.map(\.stem))
        let allStems = Set(candidates.map(\.stem))

        let curatedDir = imagesDirectory
            .deletingLastPathComponent()
            .appending(path: "CuratedImages", directoryHint: .isDirectory)
        try? manager.removeItem(at: curatedDir)
        do {
            try manager.createDirectory(at: curatedDir, withIntermediateDirectories: true)
            for fileURL in allURLs {
                let name = fileURL.lastPathComponent
                let baseStem = shotStem(forFilename: name, knownStems: allStems)
                // Always copy non-shot global metadata files; only link kept shots & their sidecars.
                if let baseStem, !keptStems.contains(baseStem) {
                    continue
                }
                let dst = curatedDir.appending(path: name)
                do {
                    try manager.linkItem(at: fileURL, to: dst)
                } catch {
                    try manager.copyItem(at: fileURL, to: dst)
                }
            }
            return DirectoryCurationResult(
                inputDirectory: curatedDir,
                didPrune: true,
                totalFrames: count,
                keptFrames: decision.keptCount,
                droppedBlurry: decision.droppedBlurryCount,
                droppedRedundant: decision.droppedRedundantCount
            )
        } catch {
            try? manager.removeItem(at: curatedDir)
            return DirectoryCurationResult(
                inputDirectory: imagesDirectory,
                didPrune: false,
                totalFrames: count,
                keptFrames: count,
                droppedBlurry: 0,
                droppedRedundant: 0
            )
        }
    }

    private static func shotStem(forFilename filename: String, knownStems: Set<String>) -> String? {
        let stem = (filename as NSString).deletingPathExtension
        if knownStems.contains(stem) { return stem }
        // Sidecars like `IMG_0001_depth.TIF` or `IMG_0001_gravity.TXT` start with `<stem>_`.
        if let idx = stem.lastIndex(of: "_") {
            let prefix = String(stem[..<idx])
            if knownStems.contains(prefix) { return prefix }
        }
        return nil
    }

    private static func extractPoseInfo(from url: URL) -> (viewDirection: SIMD3<Float>?, scanPassID: Int) {
        #if !targetEnvironment(simulator)
        if let sample = try? PhotogrammetrySample(contentsOf: url) {
            let passID = sample.scanPassID ?? 0
            if let cam = sample.camera {
                // Camera forward direction (-Z column) in world space gives exact viewing angle on unit sphere.
                let forward = -SIMD3<Float>(cam.transform.columns.2.x, cam.transform.columns.2.y, cam.transform.columns.2.z)
                if simd_length_squared(forward) > 1e-4 {
                    return (simd_normalize(forward), passID)
                }
            }
            return (nil, passID)
        }
        #endif
        return (nil, 0)
    }
}
