import Foundation
import ModelIO
import RealityKit
import simd

struct PrintMeshDiagnostics: Equatable, Sendable {
    /// Physical bounding-box size in millimeters (X width, Y depth, Z height in print orientation).
    let dimensionsMM: SIMD3<Float>
    let vertexCount: Int
    let triangleCount: Int
    /// Undirected edges belonging to only one triangle (open holes/borders).
    let boundaryEdgeCount: Int
    /// Edges shared by >2 triangles OR sharing conflicting half-edge winding.
    let nonManifoldEdgeCount: Int
    /// Enclosed volume in cubic centimeters (cm³), computed via origin-shifted signed tetrahedral volume.
    let volumeCM3: Double
    /// Fraction (0...1) of non-base triangles whose downward slope exceeds 45° (may need supports).
    let overhangFraction: Double

    var isWatertight: Bool {
        triangleCount > 0 && boundaryEdgeCount == 0 && nonManifoldEdgeCount == 0
    }

    /// Rough PLA print weight estimate assuming typical 2 walls + 15% infill (~35% effective density of 1.24 g/cm³).
    var estimatedPLAWeightGrams: Double {
        max(0, volumeCM3 * 1.24 * 0.35)
    }

    /// Rough FDM print time estimate in minutes (modern Bambu/Prusa 0.2mm layer height, ~10 mm³/s avg volumetric flow + layer overhead).
    var estimatedPrintMinutes: Int {
        let effectiveVolumeCM3 = volumeCM3 * 0.35
        let extrusionMins = effectiveVolumeCM3 * 1.6
        let layerOverheadMins = Double(dimensionsMM.z) * 0.18
        return max(5, Int((extrusionMins + layerOverheadMins).rounded()))
    }

    var formattedPrintTime: String {
        let mins = estimatedPrintMinutes
        if mins < 60 { return "~\(mins)m" }
        let h = mins / 60
        let m = mins % 60
        return m >= 5 ? "~\(h)h \(m)m" : "~\(h)h"
    }

    /// Rough PLA material cost estimate assuming $22/kg filament.
    var estimatedPLACostUSD: Double {
        (estimatedPLAWeightGrams / 1000.0) * 22.0
    }

    var statusSummary: String {
        if isWatertight {
            return "Watertight manifold"
        }
        var issues: [String] = []
        if boundaryEdgeCount > 0 {
            issues.append("\(boundaryEdgeCount) open \(boundaryEdgeCount == 1 ? "edge" : "edges")")
        }
        if nonManifoldEdgeCount > 0 {
            issues.append("\(nonManifoldEdgeCount) non-manifold \(nonManifoldEdgeCount == 1 ? "edge" : "edges")")
        }
        return issues.joined(separator: ", ") + " · Slicers can auto-repair"
    }

    var estimatedBinarySTLBytes: Int64 {
        84 + Int64(triangleCount) * 50
    }

    /// Rough estimate of compressed 3MF archive size (~22% of binary STL).
    var estimatedThreeMFBytes: Int64 {
        max(1024, Int64(Double(estimatedBinarySTLBytes) * 0.22))
    }

    /// Rough estimate of uncompressed Wavefront OBJ size (~65% of binary STL).
    var estimatedOBJBytes: Int64 {
        max(512, Int64(vertexCount) * 28 + Int64(triangleCount) * 18)
    }

    func estimatedBytes(for format: PrintExportFormat, originalUSDZBytes: Int64) -> Int64 {
        switch format {
        case .threeMF: estimatedThreeMFBytes
        case .stl: estimatedBinarySTLBytes
        case .obj: estimatedOBJBytes
        case .usdz: originalUSDZBytes
        }
    }
}

enum PrintMeshError: LocalizedError {
    case unreadableAsset
    case emptyMesh
    case compressionFailed

    var errorDescription: String? {
        switch self {
        case .unreadableAsset:
            "Couldn’t read 3D geometry from this scan."
        case .emptyMesh:
            "This model doesn’t contain any printable triangles."
        case .compressionFailed:
            "Couldn’t compress the 3MF archive."
        }
    }
}

/// Precomputed CPU buffers ready to hand to RealityKit's `MeshResource.generate` on `@MainActor`.
struct PreviewMeshBuffers: Sendable {
    let positions: [SIMD3<Float>]
    let normals: [SIMD3<Float>]
    let indices: [UInt32]
    /// Material index per triangle: `0` = printable surface, `1` = steep overhang (>45°).
    let faceMaterials: [UInt32]

    @MainActor
    func makeRealityKitMesh(highlightOverhangs: Bool) throws -> MeshResource {
        guard !positions.isEmpty, !indices.isEmpty else { throw PrintMeshError.emptyMesh }
        var descriptor = MeshDescriptor(name: "PrintPreviewMesh")
        descriptor.positions = MeshBuffer(positions)
        descriptor.normals = MeshBuffer(normals)
        descriptor.primitives = .triangles(indices)
        descriptor.materials = highlightOverhangs ? .perFace(faceMaterials) : .allFaces(0)
        return try MeshResource.generate(from: [descriptor])
    }
}

/// Pure-Swift triangle mesh representation used for adjustable-resolution 3D printing prep,
/// repair, diagnostics, live preview rendering, and 3MF / Binary STL / OBJ export.
struct PrintMesh: Equatable, Sendable {
    var vertices: [SIMD3<Float>]
    var triangles: [SIMD3<UInt32>]
    var isZUp: Bool = false

    var isEmpty: Bool {
        vertices.isEmpty || triangles.isEmpty
    }

    var boundingBox: (min: SIMD3<Float>, max: SIMD3<Float>) {
        guard let first = vertices.first else { return (.zero, .zero) }
        var minPoint = first
        var maxPoint = first
        for v in vertices.dropFirst() {
            guard Self.isFinite(v) else { continue }
            minPoint = simd_min(minPoint, v)
            maxPoint = simd_max(maxPoint, v)
        }
        return (minPoint, maxPoint)
    }

    var dimensionsMM: SIMD3<Float> {
        let bounds = boundingBox
        return bounds.max - bounds.min
    }

    var maxExtentMM: Float {
        let d = dimensionsMM
        return max(d.x, d.y, d.z)
    }

    /// Rescales vertices in-memory to match RealityKit's true meter extent without re-parsing disk.
    func calibrated(toReferenceExtentMeters refMeters: Float) -> PrintMesh {
        guard refMeters.isFinite, refMeters > 0 else { return self }
        let currentMax = maxExtentMM
        guard currentMax.isFinite, currentMax > 0 else { return self }
        let factor = (refMeters * 1000.0) / currentMax
        guard factor.isFinite, factor > 0, abs(factor - 1.0) > 1e-4 else { return self }

        var copy = self
        for i in copy.vertices.indices {
            copy.vertices[i] *= factor
        }
        return copy
    }

    /// Loads all triangles from a USDZ (or any ModelIO-supported file), baking node transforms
    /// into world-space millimeters, validating buffers safely, and honoring `MDLAsset.upAxis`.
    static func load(from url: URL, referenceExtentMeters: Float? = nil) throws -> PrintMesh {
        let asset = MDLAsset(url: url)
        guard asset.count > 0 else { throw PrintMeshError.unreadableAsset }

        var rawVertices: [SIMD3<Float>] = []
        var rawTriangles: [SIMD3<UInt32>] = []

        for index in 0..<asset.count {
            collectMeshes(
                from: asset.object(at: index),
                parentTransform: matrix_identity_float4x4,
                vertices: &rawVertices,
                triangles: &rawTriangles
            )
        }

        guard !rawVertices.isEmpty, !rawTriangles.isEmpty else {
            throw PrintMeshError.emptyMesh
        }

        let upAxis = asset.upAxis
        let assetIsZUp = abs(upAxis.z) > abs(upAxis.y) && abs(upAxis.z) > abs(upAxis.x)
        if assetIsZUp && upAxis.z < 0 {
            // Flip -Z up -> +Z up via rigid 180° rotation around X (preserves winding).
            for i in rawVertices.indices {
                rawVertices[i] = SIMD3(rawVertices[i].x, -rawVertices[i].y, -rawVertices[i].z)
            }
        }

        var mesh = PrintMesh(vertices: rawVertices, triangles: rawTriangles, isZUp: assetIsZUp)
        let rawMaxExtent = mesh.maxExtentMM
        guard rawMaxExtent.isFinite, rawMaxExtent > 0 else {
            throw PrintMeshError.emptyMesh
        }

        let scaleToMM: Float
        if let refMeters = referenceExtentMeters, refMeters.isFinite, refMeters > 0 {
            scaleToMM = (refMeters * 1000.0) / rawMaxExtent
        } else {
            scaleToMM = 1000.0
        }

        if abs(scaleToMM - 1.0) > 1e-4 {
            for i in mesh.vertices.indices {
                mesh.vertices[i] *= scaleToMM
            }
        }

        return mesh
    }

    /// Runs the full 3D-printing preparation pipeline in optimal topological order.
    func preparedForPrinting(
        options: PrintPrepOptions,
        colorSource: TextureColorSource? = nil
    ) -> PrintMesh {
        guard !isEmpty else { return self }

        let safeScale = max(0.05, min(options.scale.isFinite ? options.scale : 1.0, 20.0))

        var transformed = [SIMD3<Float>]()
        transformed.reserveCapacity(vertices.count)
        if isZUp {
            for v in vertices {
                transformed.append(v * safeScale)
            }
        } else {
            for v in vertices {
                transformed.append(SIMD3<Float>(v.x, -v.z, v.y) * safeScale)
            }
        }

        // Always weld so diagnostics and exported 3MF/STL/OBJ share identical manifold connectivity.
        var working = PrintMesh(vertices: transformed, triangles: triangles, isZUp: true)
            .welded(toleranceMM: 0.01)
            .ensuringOutwardWindingIfClosed()

        if options.removeFloatingDebris {
            working = working
                .removingSpikesAndThinFins()
                .removingFloatingIslands(minAreaFraction: 0.05)
        }

        if options.autoOrient {
            working = working.autoOrientedForMinimumOverhangs()
        }

        switch options.symmetry {
        case .none:
            break
        case .mirrorX:
            working = working.mirroredX()
        case .symmetrizeRight:
            working = working.symmetrized(keepPositiveX: true)
        case .symmetrizeLeft:
            working = working.symmetrized(keepPositiveX: false)
        }

        if abs(options.xyFitOffsetMM) > 0.005 {
            working = working.applyingXYFitOffset(mm: options.xyFitOffsetMM)
        }

        if options.fillOpenHoles {
            working = working.fillingHoles()
        }

        // Edge-preserving Bilateral Denoise BEFORE Loop Subdivision so bumps are flattened
        // before 4× curved subdivision locks in silky-smooth organic surfaces.
        if options.smoothing != .off {
            working = working.bilateralDenoised(level: options.smoothing)
        }

        // Smooth Loop Subdivision + optional physical texture relief embossing.
        if options.subdivideSmooth {
            working = working.loopSubdivided()
        }
        if options.embossReliefMM > 0.02, let colorSource {
            working = working.embossingRelief(from: colorSource, strengthMM: options.embossReliefMM)
        }

        // Guaranteed 100% watertight Marching Tetrahedra SDF remesh & optional wall-thickness hollowing.
        if options.sdfWatertightRemesh || options.hollowWallMM > 0.2 {
            let wallMM = options.hollowWallMM > 0.2 ? options.hollowWallMM : 0
            let drainRadius: Float = (wallMM > 0.2 && options.hollowDrainHole) ? 3.5 : 0
            working = working.sdfRemeshedAndHollowed(
                gridResolution: 88,
                wallThicknessMM: wallMM,
                drainHoleRadiusMM: drainRadius
            )
        }

        var lockedBaseZ: Float? = nil
        if options.flatBaseCutMM > 0.05 {
            working = working.trimmingBottom(byMM: options.flatBaseCutMM)
            if !working.isEmpty {
                lockedBaseZ = working.boundingBox.min.z
            }
        }

        if let maxErrorMM = options.resolution.maxErrorMM {
            working = working.simplifiedQEM(
                maxErrorMM: maxErrorMM,
                minTriangles: 64,
                lockBorder: true,
                lockBasePlaneZ: lockedBaseZ
            )
        }

        guard !working.isEmpty else { return working }

        if options.seatOnBuildPlate {
            let bounds = working.boundingBox
            let centerX = (bounds.min.x + bounds.max.x) * 0.5
            let centerY = (bounds.min.y + bounds.max.y) * 0.5
            let offset = SIMD3<Float>(centerX, centerY, bounds.min.z)
            for i in working.vertices.indices {
                working.vertices[i] -= offset
            }
        }

        return working
    }

    /// Convenience overload for basic print preparation.
    func preparedForPrinting(
        resolution: PrintResolution,
        scale: Float = 1.0,
        seatOnBuildPlate: Bool = true
    ) -> PrintMesh {
        preparedForPrinting(
            options: PrintPrepOptions(
                resolution: resolution,
                scale: scale,
                removeFloatingDebris: false,
                fillOpenHoles: false,
                flatBaseCutMM: 0,
                smoothing: .off,
                subdivideSmooth: false,
                seatOnBuildPlate: seatOnBuildPlate
            )
        )
    }

    /// Computes physical dimensions, triangle count, directed manifold watertightness,
    /// origin-shifted volume (cm³), and overhang fraction (>45° above build plate).
    func diagnostics() -> PrintMeshDiagnostics {
        guard !isEmpty else {
            return PrintMeshDiagnostics(
                dimensionsMM: .zero,
                vertexCount: 0,
                triangleCount: 0,
                boundaryEdgeCount: 0,
                nonManifoldEdgeCount: 0,
                volumeCM3: 0,
                overhangFraction: 0
            )
        }

        struct QuantizedPoint: Hashable {
            let x: Int64
            let y: Int64
            let z: Int64
        }

        struct UndirectedEdge: Hashable {
            let low: Int
            let high: Int

            init(_ a: Int, _ b: Int) {
                if a < b { self.low = a; self.high = b }
                else { self.low = b; self.high = a }
            }
        }

        struct DirectedEdge: Hashable {
            let from: Int
            let to: Int
        }

        let extent = maxExtentMM
        let tol = extent.isFinite && extent > 0 ? min(0.01, max(1e-4, extent * 1e-4)) : 0.01
        let weldScale = 1.0 / Double(tol)

        var pointToWelded: [QuantizedPoint: Int] = [:]
        pointToWelded.reserveCapacity(vertices.count)
        var weldedIndex = [Int](repeating: -1, count: vertices.count)

        for (i, v) in vertices.enumerated() {
            guard Self.isFinite(v) else { continue }
            let sx = Double(v.x) * weldScale
            let sy = Double(v.y) * weldScale
            let sz = Double(v.z) * weldScale
            guard sx.isFinite, sy.isFinite, sz.isFinite else { continue }

            let key = QuantizedPoint(
                x: Self.clampedInt64(sx.rounded()),
                y: Self.clampedInt64(sy.rounded()),
                z: Self.clampedInt64(sz.rounded())
            )
            if let existing = pointToWelded[key] {
                weldedIndex[i] = existing
            } else {
                let next = pointToWelded.count
                pointToWelded[key] = next
                weldedIndex[i] = next
            }
        }

        let bounds = boundingBox
        let minUp = isZUp ? bounds.min.z : bounds.min.y
        let baseToleranceUp = minUp + 0.25 // Only faces resting directly on first print layer.
        let overhangNormalThreshold: Float = -0.70710678 // -cos(45°)

        let refOrigin = SIMD3<Double>(Double(bounds.min.x), Double(bounds.min.y), Double(bounds.min.z))

        var undirectedCounts: [UndirectedEdge: Int] = [:]
        var directedCounts: [DirectedEdge: Int] = [:]
        undirectedCounts.reserveCapacity(triangles.count * 2)
        directedCounts.reserveCapacity(triangles.count * 3)

        var signedVolume6MM3: Double = 0
        var totalNonBaseArea: Double = 0
        var overhangArea: Double = 0

        for tri in triangles {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertices.count, i1 < vertices.count, i2 < vertices.count else { continue }
            let a = weldedIndex[i0], b = weldedIndex[i1], c = weldedIndex[i2]
            guard a >= 0, b >= 0, c >= 0, a != b, b != c, a != c else { continue }

            undirectedCounts[UndirectedEdge(a, b), default: 0] += 1
            undirectedCounts[UndirectedEdge(b, c), default: 0] += 1
            undirectedCounts[UndirectedEdge(c, a), default: 0] += 1

            directedCounts[DirectedEdge(from: a, to: b), default: 0] += 1
            directedCounts[DirectedEdge(from: b, to: c), default: 0] += 1
            directedCounts[DirectedEdge(from: c, to: a), default: 0] += 1

            let v0 = vertices[i0]
            let v1 = vertices[i1]
            let v2 = vertices[i2]

            let p0 = SIMD3<Double>(Double(v0.x), Double(v0.y), Double(v0.z)) - refOrigin
            let p1 = SIMD3<Double>(Double(v1.x), Double(v1.y), Double(v1.z)) - refOrigin
            let p2 = SIMD3<Double>(Double(v2.x), Double(v2.y), Double(v2.z)) - refOrigin
            signedVolume6MM3 += simd_dot(p0, simd_cross(p1, p2))

            let cross = simd_cross(v1 - v0, v2 - v0)
            let len = simd_length(cross)
            if len.isFinite && len > 1e-8 {
                let area = Double(0.5 * len)
                let avgUp = isZUp ? (v0.z + v1.z + v2.z) / 3.0 : (v0.y + v1.y + v2.y) / 3.0
                if avgUp > baseToleranceUp {
                    totalNonBaseArea += area
                    let normalUp = isZUp ? (cross.z / len) : (cross.y / len)
                    if normalUp < overhangNormalThreshold {
                        overhangArea += area
                    }
                }
            }
        }

        var boundaryEdges = 0
        var nonManifoldEdges = 0
        for (edge, count) in undirectedCounts {
            if count == 1 {
                boundaryEdges += 1
            } else if count > 2 {
                nonManifoldEdges += 1
            } else {
                // Two faces share this edge: check that their half-edges run in opposite directions.
                let fwd = directedCounts[DirectedEdge(from: edge.low, to: edge.high)] ?? 0
                let rev = directedCounts[DirectedEdge(from: edge.high, to: edge.low)] ?? 0
                if fwd != 1 || rev != 1 {
                    nonManifoldEdges += 1
                }
            }
        }

        let volumeCM3 = abs(signedVolume6MM3) / 6000.0
        let overhangFraction = totalNonBaseArea > 0 ? min(1.0, overhangArea / totalNonBaseArea) : 0

        return PrintMeshDiagnostics(
            dimensionsMM: dimensionsMM,
            vertexCount: vertices.count,
            triangleCount: triangles.count,
            boundaryEdgeCount: boundaryEdges,
            nonManifoldEdgeCount: nonManifoldEdges,
            volumeCM3: volumeCM3.isFinite ? volumeCM3 : 0,
            overhangFraction: overhangFraction
        )
    }

    /// Encodes the mesh as a standard little-endian Binary STL file (84 + 50 × N bytes).
    func encodeBinarySTL() throws -> Data {
        guard !isEmpty else { throw PrintMeshError.emptyMesh }

        let vertexCount = vertices.count
        var validTriangles: [SIMD3<UInt32>] = []
        validTriangles.reserveCapacity(triangles.count)
        for tri in triangles {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertexCount, i1 < vertexCount, i2 < vertexCount,
                  i0 != i1, i1 != i2, i0 != i2,
                  Self.isFinite(vertices[i0]), Self.isFinite(vertices[i1]), Self.isFinite(vertices[i2]) else {
                continue
            }
            validTriangles.append(tri)
        }
        guard !validTriangles.isEmpty, validTriangles.count <= Int(UInt32.max) else {
            throw PrintMeshError.emptyMesh
        }

        let totalBytes = 84 + validTriangles.count * 50
        var data = Data(count: totalBytes)

        data.withUnsafeMutableBytes { rawBuffer in
            guard let base = rawBuffer.baseAddress else { return }

            let axisNote = isZUp ? "Z-up" : "Y-up"
            let header = Array("3D Scan Binary STL - Units: mm, \(axisNote)".utf8)
            header.withUnsafeBytes { headerBytes in
                if let src = headerBytes.baseAddress {
                    memcpy(base, src, min(header.count, 80))
                }
            }

            var countLE = UInt32(validTriangles.count).littleEndian
            memcpy(base.advanced(by: 80), &countLE, 4)

            func writeFloat3(_ v: SIMD3<Float>, at offset: Int) {
                var words: [UInt32] = [
                    v.x.bitPattern.littleEndian,
                    v.y.bitPattern.littleEndian,
                    v.z.bitPattern.littleEndian,
                ]
                words.withUnsafeBytes { src in
                    if let srcPtr = src.baseAddress {
                        memcpy(base.advanced(by: offset), srcPtr, 12)
                    }
                }
            }

            var offset = 84
            for tri in validTriangles {
                let v0 = vertices[Int(tri.x)]
                let v1 = vertices[Int(tri.y)]
                let v2 = vertices[Int(tri.z)]
                let rawNormal = simd_cross(v1 - v0, v2 - v0)
                let len = simd_length(rawNormal)
                let normal = (len.isFinite && len > 1e-12) ? (rawNormal / len) : .zero

                writeFloat3(normal, at: offset)
                writeFloat3(v0, at: offset + 12)
                writeFloat3(v1, at: offset + 24)
                writeFloat3(v2, at: offset + 36)
                offset += 50
            }
        }

        return data
    }

    /// Encodes the mesh as a Wavefront OBJ file in millimeters (safe bounds & finite filtering).
    func encodeOBJ() throws -> Data {
        guard !isEmpty else { throw PrintMeshError.emptyMesh }

        let vertexCount = vertices.count
        var remap = [Int](repeating: -1, count: vertexCount)
        var nextIndex = 1

        var data = Data()
        data.reserveCapacity(vertexCount * 32 + triangles.count * 20)
        let axisNote = isZUp ? "Z-up" : "Y-up"
        data.append(contentsOf: "# 3D Scan OBJ Export - Units: mm, \(axisNote)\no Scan3DPrint\n".utf8)

        for i in 0..<vertexCount {
            let v = vertices[i]
            guard Self.isFinite(v) else { continue }
            remap[i] = nextIndex
            nextIndex += 1
            data.append(contentsOf: String(format: "v %.4f %.4f %.4f\n", v.x, v.y, v.z).utf8)
        }

        var emittedTris = 0
        for tri in triangles {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertexCount, i1 < vertexCount, i2 < vertexCount else { continue }
            let a = remap[i0], b = remap[i1], c = remap[i2]
            guard a > 0, b > 0, c > 0, a != b, b != c, a != c else { continue }
            emittedTris += 1
            data.append(contentsOf: "f \(a) \(b) \(c)\n".utf8)
        }
        guard emittedTris > 0 else { throw PrintMeshError.emptyMesh }

        return data
    }

    /// Encodes the mesh as a compressed 3MF archive with embedded millimeter units (`unit="millimeter"`),
    /// optionally including multi-color filament assignments for Bambu Studio / OrcaSlicer / PrusaSlicer.
    func encode3MF(modelName: String = "3D Scan", multiColor: MultiColorAssignment? = nil) throws -> Data {
        try ThreeMFEncoder.encode(mesh: self, modelName: modelName, multiColor: multiColor)
    }

    /// Builds crease-aware smooth-shaded Y-up meter preview geometry buffers (plus per-face overhang
    /// material tags) off `@MainActor` so curved surfaces look silky-smooth while >48° edges stay crisp.
    func makePreviewMeshBuffers() throws -> PreviewMeshBuffers {
        guard !isEmpty else { throw PrintMeshError.emptyMesh }

        let bounds = boundingBox
        let minUp = isZUp ? bounds.min.z : bounds.min.y
        let baseToleranceUp = minUp + 0.25
        let overhangThreshold: Float = -0.70710678 // -cos(45°)
        let creaseCosThreshold: Float = 0.6691306  // cos(48°)

        let vertexCount = vertices.count
        var yUpPositions = [SIMD3<Float>](repeating: .zero, count: vertexCount)
        for i in 0..<vertexCount {
            let v = vertices[i]
            if Self.isFinite(v) {
                yUpPositions[i] = isZUp ? SIMD3<Float>(v.x, v.z, -v.y) * 0.001 : v * 0.001
            }
        }

        // Precompute face normals and vertex -> incident faces for crease-aware smooth normals.
        var faceNormals = [SIMD3<Float>](repeating: SIMD3(0, 1, 0), count: triangles.count)
        var faceAreas = [Float](repeating: 0, count: triangles.count)
        var vertIncident = [[Int]](repeating: [], count: vertexCount)

        for (fi, tri) in triangles.enumerated() {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertexCount, i1 < vertexCount, i2 < vertexCount else { continue }
            let p0 = yUpPositions[i0], p1 = yUpPositions[i1], p2 = yUpPositions[i2]
            let cr = simd_cross(p1 - p0, p2 - p0)
            let len = simd_length(cr)
            if len.isFinite && len > 1e-12 {
                faceNormals[fi] = cr / len
                faceAreas[fi] = len
            }
            vertIncident[i0].append(fi)
            vertIncident[i1].append(fi)
            vertIncident[i2].append(fi)
        }

        func smoothNormal(vertexIdx: Int, faceIdx: Int) -> SIMD3<Float> {
            let fn = faceNormals[faceIdx]
            var acc = fn * max(faceAreas[faceIdx], 1e-9)
            for otherFace in vertIncident[vertexIdx] where otherFace != faceIdx {
                let on = faceNormals[otherFace]
                if simd_dot(fn, on) >= creaseCosThreshold {
                    acc += on * max(faceAreas[otherFace], 1e-9)
                }
            }
            let len = simd_length(acc)
            return (len.isFinite && len > 1e-12) ? (acc / len) : fn
        }

        var positions: [SIMD3<Float>] = []
        var normals: [SIMD3<Float>] = []
        var indices: [UInt32] = []
        var faceMaterials: [UInt32] = []
        positions.reserveCapacity(triangles.count * 3)
        normals.reserveCapacity(triangles.count * 3)
        indices.reserveCapacity(triangles.count * 3)
        faceMaterials.reserveCapacity(triangles.count)

        for (fi, tri) in triangles.enumerated() {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertexCount, i1 < vertexCount, i2 < vertexCount else { continue }
            let a = vertices[i0], b = vertices[i1], c = vertices[i2]
            guard Self.isFinite(a), Self.isFinite(b), Self.isFinite(c) else { continue }

            let p0 = yUpPositions[i0], p1 = yUpPositions[i1], p2 = yUpPositions[i2]
            let fn = faceNormals[fi]

            let avgUp = isZUp ? (a.z + b.z + c.z) / 3.0 : (a.y + b.y + c.y) / 3.0
            let isOverhang = (avgUp > baseToleranceUp) && (fn.y < overhangThreshold)

            let base = UInt32(positions.count)
            positions.append(p0)
            positions.append(p1)
            positions.append(p2)
            normals.append(smoothNormal(vertexIdx: i0, faceIdx: fi))
            normals.append(smoothNormal(vertexIdx: i1, faceIdx: fi))
            normals.append(smoothNormal(vertexIdx: i2, faceIdx: fi))
            indices.append(base)
            indices.append(base + 1)
            indices.append(base + 2)
            faceMaterials.append(isOverhang ? 1 : 0)
        }

        guard !indices.isEmpty else { throw PrintMeshError.emptyMesh }

        return PreviewMeshBuffers(
            positions: positions,
            normals: normals,
            indices: indices,
            faceMaterials: faceMaterials
        )
    }

    // MARK: - ModelIO Traversal

    private static func collectMeshes(
        from object: MDLObject,
        parentTransform: simd_float4x4,
        vertices: inout [SIMD3<Float>],
        triangles: inout [SIMD3<UInt32>]
    ) {
        let localTransform = object.transform?.matrix ?? matrix_identity_float4x4
        let worldTransform = simd_mul(parentTransform, localTransform)

        if let mdlMesh = object as? MDLMesh {
            extractGeometry(from: mdlMesh, transform: worldTransform, vertices: &vertices, triangles: &triangles)
        }

        for child in object.children.objects {
            collectMeshes(from: child, parentTransform: worldTransform, vertices: &vertices, triangles: &triangles)
        }
    }

    private static func extractGeometry(
        from mesh: MDLMesh,
        transform: simd_float4x4,
        vertices: inout [SIMD3<Float>],
        triangles: inout [SIMD3<UInt32>]
    ) {
        guard let positionData = mesh.vertexAttributeData(
            forAttributeNamed: MDLVertexAttributePosition,
            as: .float3
        ) else { return }

        let stride = positionData.stride
        let vertexCount = mesh.vertexCount
        guard stride >= MemoryLayout<Float>.size * 3, vertexCount > 0 else { return }
        let requiredBytes = (vertexCount - 1) * stride + MemoryLayout<Float>.size * 3
        guard positionData.bufferSize == 0 || positionData.bufferSize >= requiredBytes else { return }

        let linear = simd_float3x3(
            SIMD3<Float>(transform.columns.0.x, transform.columns.0.y, transform.columns.0.z),
            SIMD3<Float>(transform.columns.1.x, transform.columns.1.y, transform.columns.1.z),
            SIMD3<Float>(transform.columns.2.x, transform.columns.2.y, transform.columns.2.z)
        )
        let isMirrored = simd_determinant(linear) < 0

        let start = positionData.dataStart
        var localToGlobal = [Int32](repeating: -1, count: vertexCount)
        vertices.reserveCapacity(vertices.count + vertexCount)
        for i in 0..<vertexCount {
            let offset = i * stride
            let x = start.loadUnaligned(fromByteOffset: offset, as: Float.self)
            let y = start.loadUnaligned(fromByteOffset: offset + 4, as: Float.self)
            let z = start.loadUnaligned(fromByteOffset: offset + 8, as: Float.self)
            let world4 = simd_mul(transform, SIMD4<Float>(x, y, z, 1.0))
            let world = SIMD3<Float>(world4.x, world4.y, world4.z)
            guard isFinite(world) else { continue }
            localToGlobal[i] = Int32(vertices.count)
            vertices.append(world)
        }

        func appendTriangle(_ a: UInt32, _ b: UInt32, _ c: UInt32) {
            let ia = Int(a), ib = Int(b), ic = Int(c)
            guard ia < vertexCount, ib < vertexCount, ic < vertexCount else { return }
            let ga = localToGlobal[ia], gb = localToGlobal[ib], gc = localToGlobal[ic]
            guard ga >= 0, gb >= 0, gc >= 0, ga != gb, gb != gc, ga != gc else { return }
            if isMirrored {
                triangles.append(SIMD3<UInt32>(UInt32(ga), UInt32(gc), UInt32(gb)))
            } else {
                triangles.append(SIMD3<UInt32>(UInt32(ga), UInt32(gb), UInt32(gc)))
            }
        }

        guard let submeshes = mesh.submeshes as? [MDLSubmesh] else { return }

        for submesh in submeshes {
            let indexCount = submesh.indexCount
            guard indexCount >= 3 else { continue }
            let rawIndices = readIndices(
                from: submesh.indexBuffer.map().bytes,
                byteLength: submesh.indexBuffer.length,
                count: indexCount,
                bitDepth: submesh.indexType
            )

            switch submesh.geometryType {
            case .triangles:
                var i = 0
                while i + 2 < rawIndices.count {
                    appendTriangle(rawIndices[i], rawIndices[i + 1], rawIndices[i + 2])
                    i += 3
                }

            case .quads:
                var i = 0
                while i + 3 < rawIndices.count {
                    let a = rawIndices[i], b = rawIndices[i + 1], c = rawIndices[i + 2], d = rawIndices[i + 3]
                    appendTriangle(a, b, c)
                    appendTriangle(a, c, d)
                    i += 4
                }

            case .triangleStrips:
                var i = 0
                while i + 2 < rawIndices.count {
                    if i.isMultiple(of: 2) {
                        appendTriangle(rawIndices[i], rawIndices[i + 1], rawIndices[i + 2])
                    } else {
                        appendTriangle(rawIndices[i + 1], rawIndices[i], rawIndices[i + 2])
                    }
                    i += 1
                }

            case .variableTopology:
                guard let topology = submesh.topology,
                      let faceCountsBuffer = topology.faceTopology else { continue }
                let faceCount = min(topology.faceCount, faceCountsBuffer.length)
                let faceCountsPtr = faceCountsBuffer.map().bytes.assumingMemoryBound(to: UInt8.self)
                var offset = 0
                for face in 0..<faceCount {
                    let sides = Int(faceCountsPtr[face])
                    guard sides >= 3, offset + sides <= rawIndices.count else {
                        offset += sides
                        continue
                    }
                    let a = rawIndices[offset]
                    for k in 1..<(sides - 1) {
                        appendTriangle(a, rawIndices[offset + k], rawIndices[offset + k + 1])
                    }
                    offset += sides
                }

            default:
                break
            }
        }
    }

    private static func readIndices(
        from bytes: UnsafeRawPointer,
        byteLength: Int,
        count: Int,
        bitDepth: MDLIndexBitDepth
    ) -> [UInt32] {
        var result: [UInt32] = []
        switch bitDepth {
        case .uInt8:
            let safeCount = min(count, byteLength)
            result.reserveCapacity(safeCount)
            for i in 0..<safeCount {
                result.append(UInt32(bytes.loadUnaligned(fromByteOffset: i, as: UInt8.self)))
            }
        case .uInt16:
            let safeCount = min(count, byteLength / 2)
            result.reserveCapacity(safeCount)
            for i in 0..<safeCount {
                result.append(UInt32(bytes.loadUnaligned(fromByteOffset: i * 2, as: UInt16.self)))
            }
        case .uInt32:
            let safeCount = min(count, byteLength / 4)
            result.reserveCapacity(safeCount)
            for i in 0..<safeCount {
                result.append(bytes.loadUnaligned(fromByteOffset: i * 4, as: UInt32.self))
            }
        default:
            break
        }
        return result
    }

    private static func isFinite(_ v: SIMD3<Float>) -> Bool {
        v.x.isFinite && v.y.isFinite && v.z.isFinite
    }

    private static func clampedInt64(_ value: Double) -> Int64 {
        guard value.isFinite else { return 0 }
        let limit = Double(1 << 60)
        if value >= limit { return Int64(limit) }
        if value <= -limit { return -Int64(limit) }
        return Int64(value)
    }
}
