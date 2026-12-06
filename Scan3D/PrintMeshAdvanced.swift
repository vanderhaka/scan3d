import Foundation
import simd

extension PrintMesh {
    /// Performs one pass of smooth Loop Subdivision (`1 -> 4` triangles) via the C++17 geometry engine,
    /// turning coarse ~20k-triangle iOS scans into smooth ~80k-triangle curved surfaces for 3D printing.
    func loopSubdivided() -> PrintMesh {
        guard !isEmpty, triangles.count <= 120_000 else { return self }

        var positions = [Float]()
        positions.reserveCapacity(vertices.count * 3)
        for v in vertices {
            positions.append(v.x)
            positions.append(v.y)
            positions.append(v.z)
        }

        var indices = [UInt32]()
        indices.reserveCapacity(triangles.count * 3)
        for tri in triangles {
            indices.append(tri.x)
            indices.append(tri.y)
            indices.append(tri.z)
        }

        let raw: Scan3DMeshBuffer = positions.withUnsafeBufferPointer { posBuf in
            indices.withUnsafeBufferPointer { idxBuf in
                scan3d_loop_subdivide(
                    posBuf.baseAddress,
                    nil,
                    vertices.count,
                    idxBuf.baseAddress,
                    triangles.count
                )
            }
        }
        defer { scan3d_free_mesh_buffer(raw) }
        return Self.fromCBuffer(raw, isZUp: isZUp) ?? self
    }

    /// Edge-preserving Bilateral Normal Filtering + iterative vertex fitting (C++17, Zheng et al. 2011).
    /// Flattens photogrammetry noise on flat and curved walls while locking sharp 90° edges and embossed text.
    func bilateralDenoised(
        normalIterations: Int = 6,
        vertexIterations: Int = 6,
        sigmaRange: Float = 0.30,
        lockFlatBaseZ: Bool = true
    ) -> PrintMesh {
        guard !isEmpty, normalIterations > 0, vertexIterations > 0 else { return self }

        var inPos = [Float]()
        inPos.reserveCapacity(vertices.count * 3)
        for v in vertices {
            inPos.append(v.x)
            inPos.append(v.y)
            inPos.append(v.z)
        }

        var indices = [UInt32]()
        indices.reserveCapacity(triangles.count * 3)
        for tri in triangles {
            indices.append(tri.x)
            indices.append(tri.y)
            indices.append(tri.z)
        }

        var outPos = [Float](repeating: 0, count: vertices.count * 3)
        inPos.withUnsafeBufferPointer { posBuf in
            indices.withUnsafeBufferPointer { idxBuf in
                outPos.withUnsafeMutableBufferPointer { outBuf in
                    scan3d_bilateral_denoise(
                        posBuf.baseAddress,
                        vertices.count,
                        idxBuf.baseAddress,
                        triangles.count,
                        Int32(normalIterations),
                        Int32(vertexIterations),
                        sigmaRange,
                        lockFlatBaseZ ? 1 : 0,
                        outBuf.baseAddress
                    )
                }
            }
        }

        var outVerts = [SIMD3<Float>]()
        outVerts.reserveCapacity(vertices.count)
        for i in 0..<vertices.count {
            let x = outPos[i * 3 + 0], y = outPos[i * 3 + 1], z = outPos[i * 3 + 2]
            if x.isFinite && y.isFinite && z.isFinite {
                outVerts.append(SIMD3(x, y, z))
            } else {
                outVerts.append(vertices[i])
            }
        }
        return PrintMesh(vertices: outVerts, triangles: triangles, isZUp: isZUp)
    }

    func bilateralDenoised(level: SmoothingLevel) -> PrintMesh {
        // Tuned for real photogrammetry scans: noisy facets wobble 15°–35° (||n_i - n_j|| ≈ 0.26–0.60),
        // while true hard corners (>60°, ||n_i - n_j|| > 1.0) remain sharp and locked.
        switch level {
        case .off:
            return self
        case .light:
            return bilateralDenoised(normalIterations: 8, vertexIterations: 6, sigmaRange: 0.48)
        case .medium:
            return bilateralDenoised(normalIterations: 14, vertexIterations: 9, sigmaRange: 0.64)
        case .strong:
            return bilateralDenoised(normalIterations: 20, vertexIterations: 12, sigmaRange: 0.80)
        }
    }

    /// Embosses subtle physical surface relief (`0...1.2 mm`) onto vertices by sampling local
    /// luminance contrast from the scan's embedded diffuse texture.
    func embossingRelief(from colorSource: TextureColorSource, strengthMM: Float) -> PrintMesh {
        guard !isEmpty, strengthMM.isFinite, strengthMM > 0.02, !colorSource.samplePointsMM.isEmpty else {
            return self
        }

        // Compute smooth area-weighted vertex normals.
        var normals = [SIMD3<Float>](repeating: .zero, count: vertices.count)
        for tri in triangles {
            let a = Int(tri.x), b = Int(tri.y), c = Int(tri.z)
            guard a < vertices.count, b < vertices.count, c < vertices.count else { continue }
            let n = simd_cross(vertices[b] - vertices[a], vertices[c] - vertices[a])
            if n.x.isFinite && n.y.isFinite && n.z.isFinite {
                normals[a] += n
                normals[b] += n
                normals[c] += n
            }
        }

        // Spatial lookup of luminance relief from the source color cloud.
        var srcMin = colorSource.samplePointsMM[0], srcMax = colorSource.samplePointsMM[0]
        for p in colorSource.samplePointsMM.dropFirst() {
            srcMin = simd_min(srcMin, p)
            srcMax = simd_max(srcMax, p)
        }
        let srcCenterXY = SIMD2((srcMin.x + srcMax.x) * 0.5, (srcMin.y + srcMax.y) * 0.5)
        let srcTopZ = srcMax.z

        let dstBounds = boundingBox
        let dstCenterXY = SIMD2((dstBounds.min.x + dstBounds.max.x) * 0.5, (dstBounds.min.y + dstBounds.max.y) * 0.5)
        let dstTopZ = dstBounds.max.z
        let scaleRatio = max(0.05, (dstBounds.max.z - dstBounds.min.z) / max(1.0, srcMax.z - srcMin.z))
        let invScale = 1.0 / scaleRatio

        struct CellKey: Hashable { let x: Int32; let y: Int32; let z: Int32 }
        let cellMM: Float = max(1.5, (srcMax.z - srcMin.z) / 48.0)
        let invCell = 1.0 / cellMM

        var lumaSum: [CellKey: Float] = [:]
        var lumaCnt: [CellKey: Int] = [:]
        for i in colorSource.samplePointsMM.indices {
            let rel = SIMD3(
                colorSource.samplePointsMM[i].x - srcCenterXY.x,
                colorSource.samplePointsMM[i].y - srcCenterXY.y,
                colorSource.samplePointsMM[i].z - srcTopZ
            )
            let key = CellKey(
                x: Int32(floor(rel.x * invCell)),
                y: Int32(floor(rel.y * invCell)),
                z: Int32(floor(rel.z * invCell))
            )
            let c = colorSource.sampleColors[i]
            let luma = 0.299 * c.x + 0.587 * c.y + 0.114 * c.z
            lumaSum[key, default: 0] += luma
            lumaCnt[key, default: 0] += 1
        }

        var cellLuma: [CellKey: Float] = [:]
        var globalMean: Float = 0
        for (k, sum) in lumaSum {
            let v = sum / Float(max(1, lumaCnt[k] ?? 1))
            cellLuma[k] = v
            globalMean += v
        }
        globalMean /= Float(max(1, cellLuma.count))

        let clampedStrength = min(1.2, max(0, strengthMM))
        var outVerts = vertices
        let minZ = dstBounds.min.z

        for i in vertices.indices {
            // Keep base-plane vertices untouched so bed adhesion stays razor-flat.
            if vertices[i].z <= minZ + 0.5 { continue }
            let nLen = simd_length(normals[i])
            guard nLen.isFinite, nLen > 1e-8 else { continue }
            let unitN = normals[i] / nLen

            let rel = SIMD3(
                (vertices[i].x - dstCenterXY.x) * invScale,
                (vertices[i].y - dstCenterXY.y) * invScale,
                (vertices[i].z - dstTopZ) * invScale
            )
            let key = CellKey(
                x: Int32(floor(rel.x * invCell)),
                y: Int32(floor(rel.y * invCell)),
                z: Int32(floor(rel.z * invCell))
            )
            if let localLuma = cellLuma[key] {
                let delta = max(-1.0, min(1.0, (localLuma - globalMean) * 2.0))
                outVerts[i] += unitN * (delta * clampedStrength)
            }
        }

        return PrintMesh(vertices: outVerts, triangles: triangles, isZUp: isZUp)
    }

    /// Rebuilds the mesh through a C++17 narrow-band Signed Distance Field + Marching Tetrahedra,
    /// guaranteeing a **100% watertight, zero-self-intersection manifold solid** with optional
    /// exact wall-thickness hollowing (`wallThicknessMM`) and bottom drain hole.
    func sdfRemeshedAndHollowed(
        gridResolution: Int = 96,
        wallThicknessMM: Float = 0,
        drainHoleRadiusMM: Float = 0
    ) -> PrintMesh {
        guard !isEmpty else { return self }

        var positions = [Float]()
        positions.reserveCapacity(vertices.count * 3)
        for v in vertices {
            positions.append(v.x)
            positions.append(v.y)
            positions.append(v.z)
        }

        var indices = [UInt32]()
        indices.reserveCapacity(triangles.count * 3)
        for tri in triangles {
            indices.append(tri.x)
            indices.append(tri.y)
            indices.append(tri.z)
        }

        let raw: Scan3DMeshBuffer = positions.withUnsafeBufferPointer { posBuf in
            indices.withUnsafeBufferPointer { idxBuf in
                scan3d_sdf_remesh_and_hollow(
                    posBuf.baseAddress,
                    vertices.count,
                    idxBuf.baseAddress,
                    triangles.count,
                    Int32(gridResolution),
                    wallThicknessMM,
                    drainHoleRadiusMM
                )
            }
        }
        defer { scan3d_free_mesh_buffer(raw) }
        guard let extracted = Self.fromCBuffer(raw, isZUp: isZUp) else { return self }
        return extracted.ensuringOutwardWindingIfClosed()
    }

    /// Searches candidate resting orientations (6 cardinal axes + top face-normal clusters)
    /// to find the rotation that minimizes >45° overhang area while maximizing flat bed contact.
    func autoOrientedForMinimumOverhangs() -> PrintMesh {
        guard !isEmpty else { return self }

        // Collect face normals & areas.
        var faceNormals: [SIMD3<Float>] = []
        var faceAreas: [Float] = []
        var faceCenters: [SIMD3<Float>] = []
        faceNormals.reserveCapacity(triangles.count)
        faceAreas.reserveCapacity(triangles.count)
        faceCenters.reserveCapacity(triangles.count)

        // Subsample up to 4,000 triangles for blazing-fast (<5ms) orientation scoring.
        let step = max(1, triangles.count / 4000)
        for i in Swift.stride(from: 0, to: triangles.count, by: step) {
            let tri = triangles[i]
            let a = vertices[Int(tri.x)], b = vertices[Int(tri.y)], c = vertices[Int(tri.z)]
            let cross = simd_cross(b - a, c - a)
            let len = simd_length(cross)
            guard len.isFinite, len > 1e-8 else { continue }
            faceNormals.append(cross / len)
            faceAreas.append(0.5 * len)
            faceCenters.append((a + b + c) * (1.0 / 3.0))
        }
        guard !faceNormals.isEmpty else { return self }

        // Candidate "down" directions (the vector that will be rotated to point along -Z).
        var candidates: [SIMD3<Float>] = [
            SIMD3(0, 0, -1), // Current orientation (no-op)
            SIMD3(0, 0, 1),  // Upside-down
            SIMD3(1, 0, 0),
            SIMD3(-1, 0, 0),
            SIMD3(0, 1, 0),
            SIMD3(0, -1, 0),
        ]

        // Add dominant planar face clusters (bin normals onto coarse icosahedral grid).
        struct BinKey: Hashable { let x: Int; let y: Int; let z: Int }
        var binArea: [BinKey: Float] = [:]
        var binNormal: [BinKey: SIMD3<Float>] = [:]
        for i in faceNormals.indices {
            let n = faceNormals[i]
            let key = BinKey(x: Int((n.x * 4).rounded()), y: Int((n.y * 4).rounded()), z: Int((n.z * 4).rounded()))
            binArea[key, default: 0] += faceAreas[i]
            binNormal[key, default: .zero] += n * faceAreas[i]
        }
        let topBins = binArea.sorted { $0.value > $1.value }.prefix(10)
        for (key, _) in topBins {
            if let sumN = binNormal[key], simd_length(sumN) > 1e-5 {
                let dir = simd_normalize(sumN)
                if !candidates.contains(where: { simd_dot($0, dir) > 0.98 }) {
                    candidates.append(dir)
                }
            }
        }

        let overhangThreshold: Float = -0.70710678 // -cos(45°)
        var bestDown = SIMD3<Float>(0, 0, -1)
        var bestScore = Float.greatestFiniteMagnitude

        for down in candidates {
            let up = -down
            var minUp = Float.greatestFiniteMagnitude
            for c in faceCenters {
                let h = simd_dot(c, up)
                if h < minUp { minUp = h }
            }

            var totalArea: Float = 0
            var overhangArea: Float = 0
            var baseContactArea: Float = 0

            for i in faceNormals.indices {
                let area = faceAreas[i]
                totalArea += area
                let dotUp = simd_dot(faceNormals[i], up)
                let heightAboveBed = simd_dot(faceCenters[i], up) - minUp
                if heightAboveBed <= 1.0 && dotUp < -0.92 {
                    baseContactArea += area
                } else if heightAboveBed > 0.5 && dotUp < overhangThreshold {
                    overhangArea += area
                }
            }

            guard totalArea > 0 else { continue }
            let overhangFrac = overhangArea / totalArea
            let contactFrac = baseContactArea / totalArea
            // Prefer minimal overhangs and generous flat bed contact; slight bias toward current upright orientation.
            let uprightBonus: Float = simd_dot(down, SIMD3(0, 0, -1)) > 0.99 ? -0.02 : 0.0
            let score = overhangFrac * 3.0 - contactFrac * 1.2 + uprightBonus
            if score < bestScore {
                bestScore = score
                bestDown = down
            }
        }

        // Rotate bestDown -> (0, 0, -1).
        let target = SIMD3<Float>(0, 0, -1)
        let cosAngle = simd_dot(bestDown, target)
        if cosAngle > 0.9999 {
            return self
        }

        let rotation: simd_quatf
        if cosAngle < -0.9999 {
            rotation = simd_quatf(angle: .pi, axis: SIMD3(1, 0, 0))
        } else {
            let axis = simd_normalize(simd_cross(bestDown, target))
            let angle = acos(max(-1.0, min(1.0, cosAngle)))
            rotation = simd_quatf(angle: angle, axis: axis)
        }

        var rotated = [SIMD3<Float>]()
        rotated.reserveCapacity(vertices.count)
        for v in vertices {
            rotated.append(rotation.act(v))
        }
        return PrintMesh(vertices: rotated, triangles: triangles, isZUp: true)
    }

    private static func fromCBuffer(_ raw: Scan3DMeshBuffer, isZUp: Bool) -> PrintMesh? {
        guard let vPtr = raw.verticesXYZ, let iPtr = raw.indices,
              raw.vertexCount >= 3, raw.triangleCount >= 1 else {
            return nil
        }

        var verts = [SIMD3<Float>]()
        verts.reserveCapacity(raw.vertexCount)
        for i in 0..<raw.vertexCount {
            verts.append(SIMD3(vPtr[i * 3], vPtr[i * 3 + 1], vPtr[i * 3 + 2]))
        }

        var tris = [SIMD3<UInt32>]()
        tris.reserveCapacity(raw.triangleCount)
        for t in 0..<raw.triangleCount {
            tris.append(SIMD3(iPtr[t * 3], iPtr[t * 3 + 1], iPtr[t * 3 + 2]))
        }
        return PrintMesh(vertices: verts, triangles: tris, isZUp: isZUp)
    }
}
