import CoreGraphics
import Foundation
import ModelIO
import simd

struct FilamentColor: Equatable, Hashable, Sendable, Identifiable {
    let id: Int
    let r: UInt8
    let g: UInt8
    let b: UInt8

    var hexRGBA: String {
        String(format: "#%02X%02X%02XFF", r, g, b)
    }

    var simdRGB: SIMD3<Float> {
        SIMD3(Float(r) / 255.0, Float(g) / 255.0, Float(b) / 255.0)
    }
}

struct MultiColorAssignment: Equatable, Sendable {
    let palette: [FilamentColor]
    /// Color index (`0..<palette.count`) per triangle in the target mesh.
    let triangleColorIndices: [Int]
}

/// Compact Sendable RGBA8 image extracted from a USDZ's diffuse baseColor texture,
/// plus a spatial RGB lookup cloud so colors transfer seamlessly even after QEM,
/// Loop subdivision, or SDF hollowing changes mesh topology.
struct TextureColorSource: Sendable {
    let width: Int
    let height: Int
    let rgba: [UInt8]
    /// Sampled world-space millimeter points and their RGB colors (0...1) from the source scan.
    let samplePointsMM: [SIMD3<Float>]
    let sampleColors: [SIMD3<Float>]
    let isZUp: Bool

    var hasTexture: Bool {
        width > 0 && height > 0 && rgba.count >= width * height * 4
    }

    /// Bilinearly samples RGB (0...1) at UV `(u, v)` with wrap/clamp.
    func sampleRGB(uv: SIMD2<Float>) -> SIMD3<Float> {
        guard hasTexture, uv.x.isFinite, uv.y.isFinite else { return SIMD3(0.75, 0.78, 0.80) }
        let u = uv.x - floor(uv.x)
        let v = 1.0 - (uv.y - floor(uv.y)) // Flip V for CoreGraphics top-left origin
        let px = min(width - 1, max(0, Int((u * Float(width - 1)).rounded())))
        let py = min(height - 1, max(0, Int((v * Float(height - 1)).rounded())))
        let off = (py * width + px) * 4
        return SIMD3(
            Float(rgba[off]) / 255.0,
            Float(rgba[off + 1]) / 255.0,
            Float(rgba[off + 2]) / 255.0
        )
    }

    /// Local luminance contrast (`-1...1`) around `(u, v)` used for physical relief embossing.
    func reliefHeight(uv: SIMD2<Float>) -> Float {
        guard hasTexture, uv.x.isFinite, uv.y.isFinite else { return 0 }
        let u = uv.x - floor(uv.x)
        let v = 1.0 - (uv.y - floor(uv.y))
        let cx = min(width - 1, max(0, Int((u * Float(width - 1)).rounded())))
        let cy = min(height - 1, max(0, Int((v * Float(height - 1)).rounded())))

        func luma(_ x: Int, _ y: Int) -> Float {
            let xx = min(width - 1, max(0, x))
            let yy = min(height - 1, max(0, y))
            let o = (yy * width + xx) * 4
            return (0.299 * Float(rgba[o]) + 0.587 * Float(rgba[o + 1]) + 0.114 * Float(rgba[o + 2])) / 255.0
        }

        let center = luma(cx, cy)
        let radius = max(2, width / 64)
        let avg = (
            luma(cx - radius, cy) + luma(cx + radius, cy) +
            luma(cx, cy - radius) + luma(cx, cy + radius) +
            luma(cx - radius, cy - radius) + luma(cx + radius, cy + radius) +
            luma(cx - radius, cy + radius) + luma(cx + radius, cy - radius)
        ) * 0.125
        return max(-1.0, min(1.0, (center - avg) * 2.5))
    }

    /// Loads diffuse texture + spatially indexed RGB samples from a USDZ file.
    static func load(from url: URL, referenceExtentMeters: Float? = nil) -> TextureColorSource? {
        let asset = MDLAsset(url: url)
        guard asset.count > 0 else { return nil }
        asset.loadTextures()

        var extractedImage: CGImage?
        var rawPoints: [SIMD3<Float>] = []
        var rawUVs: [SIMD2<Float>] = []

        func visit(_ obj: MDLObject, parent: simd_float4x4) {
            let local = obj.transform?.matrix ?? matrix_identity_float4x4
            let world = simd_mul(parent, local)

            if let mesh = obj as? MDLMesh {
                if extractedImage == nil, let submeshes = mesh.submeshes as? [MDLSubmesh] {
                    for sub in submeshes {
                        if let prop = sub.material?.property(with: .baseColor),
                           let texture = prop.textureSamplerValue?.texture,
                           let cg = texture.imageFromTexture()?.takeUnretainedValue() {
                            extractedImage = cg
                            break
                        }
                    }
                }

                if let posData = mesh.vertexAttributeData(forAttributeNamed: MDLVertexAttributePosition, as: .float3),
                   let uvData = mesh.vertexAttributeData(forAttributeNamed: MDLVertexAttributeTextureCoordinate, as: .float2) {
                    let count = mesh.vertexCount
                    let step = max(1, count / 12_000) // Cap sample cloud to ~12k points for fast O(1) lookup
                    for i in Swift.stride(from: 0, to: count, by: step) {
                        let po = i * posData.stride
                        let uo = i * uvData.stride
                        let x = posData.dataStart.loadUnaligned(fromByteOffset: po, as: Float.self)
                        let y = posData.dataStart.loadUnaligned(fromByteOffset: po + 4, as: Float.self)
                        let z = posData.dataStart.loadUnaligned(fromByteOffset: po + 8, as: Float.self)
                        let u = uvData.dataStart.loadUnaligned(fromByteOffset: uo, as: Float.self)
                        let v = uvData.dataStart.loadUnaligned(fromByteOffset: uo + 4, as: Float.self)
                        let w4 = simd_mul(world, SIMD4(x, y, z, 1.0))
                        let p = SIMD3(w4.x, w4.y, w4.z)
                        if p.x.isFinite && p.y.isFinite && p.z.isFinite && u.isFinite && v.isFinite {
                            rawPoints.append(p)
                            rawUVs.append(SIMD2(u, v))
                        }
                    }
                }
            }

            for child in obj.children.objects {
                visit(child, parent: world)
            }
        }

        for i in 0..<asset.count {
            visit(asset.object(at: i), parent: matrix_identity_float4x4)
        }

        guard let cgImage = extractedImage, !rawPoints.isEmpty else { return nil }

        // Render texture into a clean 512×512 RGBA8 bitmap.
        let targetW = min(512, max(64, cgImage.width))
        let targetH = min(512, max(64, cgImage.height))
        var rgba = [UInt8](repeating: 255, count: targetW * targetH * 4)
        let colorSpace = CGColorSpaceCreateDeviceRGB()
        guard let ctx = CGContext(
            data: &rgba,
            width: targetW,
            height: targetH,
            bitsPerComponent: 8,
            bytesPerRow: targetW * 4,
            space: colorSpace,
            bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue
        ) else { return nil }
        ctx.interpolationQuality = .high
        ctx.draw(cgImage, in: CGRect(x: 0, y: 0, width: targetW, height: targetH))

        let upAxis = asset.upAxis
        let assetIsZUp = abs(upAxis.z) > abs(upAxis.y) && abs(upAxis.z) > abs(upAxis.x)

        var minP = rawPoints[0], maxP = rawPoints[0]
        for p in rawPoints.dropFirst() {
            minP = simd_min(minP, p)
            maxP = simd_max(maxP, p)
        }
        let ext = maxP - minP
        let rawMax = max(ext.x, ext.y, ext.z)
        let scaleToMM: Float = if let ref = referenceExtentMeters, ref.isFinite, ref > 0, rawMax > 0 {
            (ref * 1000.0) / rawMax
        } else {
            1000.0
        }

        let tempSource = TextureColorSource(
            width: targetW,
            height: targetH,
            rgba: rgba,
            samplePointsMM: [],
            sampleColors: [],
            isZUp: assetIsZUp
        )

        var scaledPts: [SIMD3<Float>] = []
        var colors: [SIMD3<Float>] = []
        scaledPts.reserveCapacity(rawPoints.count)
        colors.reserveCapacity(rawPoints.count)
        for i in rawPoints.indices {
            let p = rawPoints[i] * scaleToMM
            let zUpPt = assetIsZUp ? p : SIMD3(p.x, -p.z, p.y)
            scaledPts.append(zUpPt)
            colors.append(tempSource.sampleRGB(uv: rawUVs[i]))
        }

        return TextureColorSource(
            width: targetW,
            height: targetH,
            rgba: rgba,
            samplePointsMM: scaledPts,
            sampleColors: colors,
            isZUp: true
        )
    }

    /// Assigns each triangle in `mesh` to one of `colorCount` quantized filament colors (2...8)
    /// using deterministic k-means++ over sampled RGB texture colors.
    func quantizeColors(for mesh: PrintMesh, colorCount: Int, scale: Float = 1.0) -> MultiColorAssignment? {
        guard !mesh.isEmpty, !samplePointsMM.isEmpty else { return nil }
        let k = max(2, min(colorCount, 8))

        // Normalize both the source color cloud and target mesh to [0, 1] bounding-box space
        // so spatial lookup works regardless of scaling, base cuts, or centering!
        var srcMin = samplePointsMM[0], srcMax = samplePointsMM[0]
        for p in samplePointsMM.dropFirst() {
            srcMin = simd_min(srcMin, p)
            srcMax = simd_max(srcMax, p)
        }
        let srcCenterXY = SIMD2((srcMin.x + srcMax.x) * 0.5, (srcMin.y + srcMax.y) * 0.5)
        let srcTopZ = srcMax.z

        let dstBounds = mesh.boundingBox
        let dstCenterXY = SIMD2((dstBounds.min.x + dstBounds.max.x) * 0.5, (dstBounds.min.y + dstBounds.max.y) * 0.5)
        let dstTopZ = dstBounds.max.z
        let invScale = 1.0 / max(0.05, scale)

        // Spatial voxel hash for O(1) nearest color lookup (cell size = 3 mm in source space).
        struct CellKey: Hashable { let x: Int32; let y: Int32; let z: Int32 }
        let cellMM: Float = max(2.0, (srcMax.z - srcMin.z) / 36.0)
        let invCell = 1.0 / cellMM

        var colorSum: [CellKey: SIMD3<Float>] = [:]
        var colorCnt: [CellKey: Int] = [:]
        colorSum.reserveCapacity(samplePointsMM.count / 2)

        for i in samplePointsMM.indices {
            let rel = SIMD3(
                samplePointsMM[i].x - srcCenterXY.x,
                samplePointsMM[i].y - srcCenterXY.y,
                samplePointsMM[i].z - srcTopZ
            )
            let key = CellKey(
                x: Int32(floor(rel.x * invCell)),
                y: Int32(floor(rel.y * invCell)),
                z: Int32(floor(rel.z * invCell))
            )
            colorSum[key, default: .zero] += sampleColors[i]
            colorCnt[key, default: 0] += 1
        }

        var cellAvg: [CellKey: SIMD3<Float>] = [:]
        cellAvg.reserveCapacity(colorSum.count)
        for (key, sum) in colorSum {
            cellAvg[key] = sum / Float(max(1, colorCnt[key] ?? 1))
        }

        // Compute average RGB for every triangle centroid in the target mesh.
        var triColors = [SIMD3<Float>](repeating: SIMD3(0.75, 0.75, 0.75), count: mesh.triangles.count)
        for (ti, tri) in mesh.triangles.enumerated() {
            let c = (mesh.vertices[Int(tri.x)] + mesh.vertices[Int(tri.y)] + mesh.vertices[Int(tri.z)]) * (1.0 / 3.0)
            let rel = SIMD3(
                (c.x - dstCenterXY.x) * invScale,
                (c.y - dstCenterXY.y) * invScale,
                (c.z - dstTopZ) * invScale
            )
            let gx = Int32(floor(rel.x * invCell))
            let gy = Int32(floor(rel.y * invCell))
            let gz = Int32(floor(rel.z * invCell))

            if let exact = cellAvg[CellKey(x: gx, y: gy, z: gz)] {
                triColors[ti] = exact
            } else {
                // Search 3×3×3 neighborhood for closest populated cell.
                var found: SIMD3<Float>?
                outer: for dz in Int32(-1)...1 {
                    for dy in Int32(-1)...1 {
                        for dx in Int32(-1)...1 {
                            if let hit = cellAvg[CellKey(x: gx + dx, y: gy + dy, z: gz + dz)] {
                                found = hit
                                break outer
                            }
                        }
                    }
                }
                if let found {
                    triColors[ti] = found
                }
            }
        }

        // Deterministic k-means++ palette extraction on a subsample (up to 4,000 triangles).
        let strideStep = max(1, triColors.count / 4000)
        var samples: [SIMD3<Float>] = []
        samples.reserveCapacity(min(triColors.count, 4000))
        for i in Swift.stride(from: 0, to: triColors.count, by: strideStep) {
            samples.append(triColors[i])
        }
        guard !samples.isEmpty else { return nil }

        // Seed 1: average color; subsequent seeds: farthest-point (deterministic k-means++).
        var centers: [SIMD3<Float>] = [samples[0]]
        while centers.count < k {
            var bestDist: Float = -1
            var bestColor = samples[0]
            for s in samples {
                var minD = Float.greatestFiniteMagnitude
                for c in centers {
                    let d = simd_distance_squared(s, c)
                    if d < minD { minD = d }
                }
                if minD > bestDist {
                    bestDist = minD
                    bestColor = s
                }
            }
            centers.append(bestColor)
        }

        // 10 iterations of k-means refinement.
        for _ in 0..<10 {
            var sums = [SIMD3<Float>](repeating: .zero, count: k)
            var counts = [Int](repeating: 0, count: k)
            for s in samples {
                var best = 0
                var bestD = Float.greatestFiniteMagnitude
                for ci in 0..<k {
                    let d = simd_distance_squared(s, centers[ci])
                    if d < bestD { bestD = d; best = ci }
                }
                sums[best] += s
                counts[best] += 1
            }
            for ci in 0..<k where counts[ci] > 0 {
                centers[ci] = sums[ci] / Float(counts[ci])
            }
        }

        let palette = centers.enumerated().map { idx, c in
            FilamentColor(
                id: idx,
                r: UInt8(max(0, min(255, Int((c.x * 255.0).rounded())))),
                g: UInt8(max(0, min(255, Int((c.y * 255.0).rounded())))),
                b: UInt8(max(0, min(255, Int((c.z * 255.0).rounded()))))
            )
        }

        // Assign every triangle in the mesh to its nearest palette color.
        var assignments = [Int](repeating: 0, count: triColors.count)
        for (ti, color) in triColors.enumerated() {
            var best = 0
            var bestD = Float.greatestFiniteMagnitude
            for ci in 0..<k {
                let d = simd_distance_squared(color, centers[ci])
                if d < bestD { bestD = d; best = ci }
            }
            assignments[ti] = best
        }

        return MultiColorAssignment(palette: palette, triangleColorIndices: assignments)
    }
}
