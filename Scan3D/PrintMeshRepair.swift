import Foundation
import simd

extension PrintMesh {
    /// Welds coincident vertices within a scale-safe tolerance (stitching USDZ UV seams into
    /// manifold connectivity) and removes degenerate, duplicate, and back-to-back opposing faces.
    func welded(toleranceMM: Float = 0.01) -> PrintMesh {
        guard !isEmpty, toleranceMM.isFinite, toleranceMM > 0 else { return self }

        let extent = maxExtentMM
        let safeTol = extent.isFinite && extent > 0
            ? min(toleranceMM, max(1e-4, extent * 1e-4))
            : toleranceMM

        struct QuantizedKey: Hashable {
            let x: Int64
            let y: Int64
            let z: Int64
        }

        let invTol = 1.0 / Double(safeTol)
        var map: [QuantizedKey: Int] = [:]
        map.reserveCapacity(vertices.count)

        var sums: [SIMD3<Double>] = []
        var counts: [Int] = []
        sums.reserveCapacity(vertices.count)
        counts.reserveCapacity(vertices.count)

        var remap = [Int](repeating: -1, count: vertices.count)
        let limit = Double(1 << 60)

        for (i, v) in vertices.enumerated() {
            guard v.x.isFinite, v.y.isFinite, v.z.isFinite else { continue }
            let kx = (Double(v.x) * invTol).rounded()
            let ky = (Double(v.y) * invTol).rounded()
            let kz = (Double(v.z) * invTol).rounded()
            guard kx.isFinite, ky.isFinite, kz.isFinite else { continue }
            let key = QuantizedKey(
                x: Int64(max(-limit, min(limit, kx))),
                y: Int64(max(-limit, min(limit, ky))),
                z: Int64(max(-limit, min(limit, kz)))
            )

            let idx: Int
            if let existing = map[key] {
                idx = existing
            } else {
                idx = sums.count
                map[key] = idx
                sums.append(.zero)
                counts.append(0)
            }
            sums[idx] += SIMD3<Double>(Double(v.x), Double(v.y), Double(v.z))
            counts[idx] += 1
            remap[i] = idx
        }

        var weldedVerts: [SIMD3<Float>] = []
        weldedVerts.reserveCapacity(sums.count)
        for i in sums.indices {
            let avg = sums[i] / Double(max(counts[i], 1))
            weldedVerts.append(SIMD3<Float>(Float(avg.x), Float(avg.y), Float(avg.z)))
        }

        var newTris = deduplicatedTriangles(from: triangles, remap: remap, vertexCount: vertices.count)
        if newTris.isEmpty {
            return self
        }
        return PrintMesh(vertices: weldedVerts, triangles: newTris, isZUp: isZUp).compacted()
    }

    /// Removes unreferenced vertices and remaps triangle indices densely to `0..<vertices.count`.
    func compacted() -> PrintMesh {
        guard !isEmpty else { return self }
        var remap = [Int32](repeating: -1, count: vertices.count)
        var outVerts: [SIMD3<Float>] = []
        outVerts.reserveCapacity(vertices.count)
        var outTris: [SIMD3<UInt32>] = []
        outTris.reserveCapacity(triangles.count)

        @inline(__always)
        func mapVertex(_ idx: Int) -> UInt32 {
            let existing = remap[idx]
            if existing >= 0 { return UInt32(existing) }
            let next = Int32(outVerts.count)
            remap[idx] = next
            outVerts.append(vertices[idx])
            return UInt32(next)
        }

        for tri in triangles {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertices.count, i1 < vertices.count, i2 < vertices.count else { continue }
            guard i0 != i1, i1 != i2, i0 != i2 else { continue }
            outTris.append(SIMD3<UInt32>(mapVertex(i0), mapVertex(i1), mapVertex(i2)))
        }

        return PrintMesh(vertices: outVerts, triangles: outTris, isZUp: isZUp)
    }

    /// Removes photogrammetry spikes, stretched table-shadow webs, and razor-thin double-sided fins
    /// (like dark underside skirts under arched parts), then clamps protruding spike outlier vertices.
    func removingSpikesAndThinFins() -> PrintMesh {
        // Skip synthetic/low-poly CAD primitives (e.g. 12-triangle test cubes).
        guard triangles.count >= 120, !vertices.isEmpty else { return self }

        // 1. Estimate median edge length across the mesh.
        var edgeLengths: [Float] = []
        edgeLengths.reserveCapacity(min(triangles.count * 3, 60_000))
        let step = max(1, triangles.count / 20_000)
        for ti in Swift.stride(from: 0, to: triangles.count, by: step) {
            let tri = triangles[ti]
            let a = vertices[Int(tri.x)], b = vertices[Int(tri.y)], c = vertices[Int(tri.z)]
            edgeLengths.append(simd_distance(a, b))
            edgeLengths.append(simd_distance(b, c))
            edgeLengths.append(simd_distance(c, a))
        }
        guard !edgeLengths.isEmpty else { return self }
        edgeLengths.sort()
        let medEdge = max(0.25, edgeLengths[edgeLengths.count / 2])

        // 2. Compute face normals & edge-to-face adjacency to detect boundary edges and >138° razor fins.
        var faceNormals = [SIMD3<Float>](repeating: SIMD3(0, 0, 1), count: triangles.count)
        var edgeFaces: [UInt64: [Int]] = [:]
        edgeFaces.reserveCapacity(triangles.count * 2)

        @inline(__always)
        func eKey(_ u: UInt32, _ v: UInt32) -> UInt64 {
            let lo = min(u, v), hi = max(u, v)
            return (UInt64(lo) << 32) | UInt64(hi)
        }

        for (fi, tri) in triangles.enumerated() {
            let a = vertices[Int(tri.x)], b = vertices[Int(tri.y)], c = vertices[Int(tri.z)]
            let cr = simd_cross(b - a, c - a)
            let len = simd_length(cr)
            if len.isFinite && len > 1e-10 {
                faceNormals[fi] = cr / len
            }
            edgeFaces[eKey(tri.x, tri.y), default: []].append(fi)
            edgeFaces[eKey(tri.y, tri.z), default: []].append(fi)
            edgeFaces[eKey(tri.z, tri.x), default: []].append(fi)
        }

        // 3. Strip stretched sliver triangles and razor-thin double-sided fins.
        let longEdgeCutoff = medEdge * 4.5
        var keepTri = [Bool](repeating: true, count: triangles.count)
        var strippedCount = 0

        for (fi, tri) in triangles.enumerated() {
            let a = vertices[Int(tri.x)], b = vertices[Int(tri.y)], c = vertices[Int(tri.z)]
            let e0 = simd_distance(a, b), e1 = simd_distance(b, c), e2 = simd_distance(c, a)
            let maxE = max(e0, max(e1, e2))
            let area2 = simd_length(simd_cross(b - a, c - a))
            let altitude = maxE > 1e-7 ? (area2 / maxE) : 0
            let aspect = altitude > 1e-7 ? (maxE / altitude) : 999.0

            // Check whether this triangle touches an open boundary or a folded (>138°) razor-thin fin edge.
            let keys = [eKey(tri.x, tri.y), eKey(tri.y, tri.z), eKey(tri.z, tri.x)]
            var isBoundaryOrRazorFin = false
            let nSelf = faceNormals[fi]
            for k in keys {
                guard let nbrs = edgeFaces[k] else { continue }
                if nbrs.count == 1 || nbrs.count > 2 {
                    isBoundaryOrRazorFin = true
                    break
                }
                for nf in nbrs where nf != fi {
                    if simd_dot(nSelf, faceNormals[nf]) < -0.75 {
                        isBoundaryOrRazorFin = true
                        break
                    }
                }
                if isBoundaryOrRazorFin { break }
            }

            let isExtremeNeedle = maxE > medEdge * 7.5 && aspect > 10.0
            let isFinSliver = isBoundaryOrRazorFin && (maxE > longEdgeCutoff || aspect > 11.0)
            if isExtremeNeedle || isFinSliver {
                keepTri[fi] = false
                strippedCount += 1
            }
        }

        var workingVerts = vertices
        var workingTris: [SIMD3<UInt32>]
        if strippedCount > 0 && strippedCount < triangles.count / 3 {
            workingTris = []
            workingTris.reserveCapacity(triangles.count - strippedCount)
            for (fi, tri) in triangles.enumerated() where keepTri[fi] {
                workingTris.append(tri)
            }
        } else {
            workingTris = triangles
        }

        // 4. Clamp isolated protruding spike outlier vertices smoothly onto their 1-ring centroid.
        var ringSum = [SIMD3<Float>](repeating: .zero, count: workingVerts.count)
        var ringCount = [Int](repeating: 0, count: workingVerts.count)
        var ringEdgeSum = [Float](repeating: 0, count: workingVerts.count)
        for tri in workingTris {
            let ia = Int(tri.x), ib = Int(tri.y), ic = Int(tri.z)
            let va = workingVerts[ia], vb = workingVerts[ib], vc = workingVerts[ic]
            let dab = simd_distance(va, vb), dbc = simd_distance(vb, vc), dca = simd_distance(vc, va)
            ringSum[ia] += vb + vc; ringCount[ia] += 2; ringEdgeSum[ia] += dab + dca
            ringSum[ib] += vc + va; ringCount[ib] += 2; ringEdgeSum[ib] += dab + dbc
            ringSum[ic] += va + vb; ringCount[ic] += 2; ringEdgeSum[ic] += dbc + dca
        }

        var despikedVerts = workingVerts
        for i in workingVerts.indices {
            let cnt = ringCount[i]
            guard cnt >= 4 else { continue }
            let centroid = ringSum[i] / Float(cnt)
            let avgEdge = ringEdgeSum[i] / Float(cnt)
            let dist = simd_distance(workingVerts[i], centroid)
            // A true narrow spike sticks far out from its neighbors (> 0.85 * avgEdge AND > 2.2 * medEdge).
            if dist > max(medEdge * 2.2, avgEdge * 0.85) {
                despikedVerts[i] = centroid
            }
        }

        return PrintMesh(vertices: despikedVerts, triangles: workingTris, isZUp: isZUp).compacted()
    }

    /// Ensures closed shells have positive (outward) signed volume by flipping triangle winding if inverted.
    func ensuringOutwardWindingIfClosed() -> PrintMesh {
        guard !isEmpty else { return self }
        let origin = vertices[0]
        let o = SIMD3<Double>(Double(origin.x), Double(origin.y), Double(origin.z))
        var signedVol6: Double = 0
        var edgeCounts: [UInt64: Int] = [:]
        edgeCounts.reserveCapacity(triangles.count * 2)

        for tri in triangles {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertices.count, i1 < vertices.count, i2 < vertices.count else { continue }
            let p0 = SIMD3<Double>(Double(vertices[i0].x), Double(vertices[i0].y), Double(vertices[i0].z)) - o
            let p1 = SIMD3<Double>(Double(vertices[i1].x), Double(vertices[i1].y), Double(vertices[i1].z)) - o
            let p2 = SIMD3<Double>(Double(vertices[i2].x), Double(vertices[i2].y), Double(vertices[i2].z)) - o
            signedVol6 += simd_dot(p0, simd_cross(p1, p2))

            let k0 = (UInt64(min(i0, i1)) << 32) | UInt64(max(i0, i1))
            let k1 = (UInt64(min(i1, i2)) << 32) | UInt64(max(i1, i2))
            let k2 = (UInt64(min(i2, i0)) << 32) | UInt64(max(i2, i0))
            edgeCounts[k0, default: 0] += 1
            edgeCounts[k1, default: 0] += 1
            edgeCounts[k2, default: 0] += 1
        }

        let isClosed = !edgeCounts.values.contains(1)
        guard isClosed, signedVol6 < 0 else { return self }

        var flipped = triangles
        for i in flipped.indices {
            flipped[i] = SIMD3(flipped[i].x, flipped[i].z, flipped[i].y)
        }
        return PrintMesh(vertices: vertices, triangles: flipped, isZUp: isZUp)
    }

    /// Removes disconnected floating noise islands (tabletop crumbs, background photogrammetry dust)
    /// whose surface area is smaller than `minAreaFraction` of the largest connected component.
    func removingFloatingIslands(minAreaFraction: Float = 0.05) -> PrintMesh {
        guard !isEmpty else { return self }

        var parent = Array(0..<vertices.count)
        func find(_ x: Int) -> Int {
            var cur = x
            while parent[cur] != cur {
                parent[cur] = parent[parent[cur]]
                cur = parent[cur]
            }
            return cur
        }
        func union(_ a: Int, _ b: Int) {
            let ra = find(a), rb = find(b)
            if ra != rb { parent[rb] = ra }
        }

        for tri in triangles {
            let a = Int(tri.x), b = Int(tri.y), c = Int(tri.z)
            guard a < vertices.count, b < vertices.count, c < vertices.count else { continue }
            union(a, b)
            union(b, c)
        }

        var componentArea: [Int: Double] = [:]
        var maxArea: Double = 0
        for tri in triangles {
            let a = Int(tri.x), b = Int(tri.y), c = Int(tri.z)
            guard a < vertices.count, b < vertices.count, c < vertices.count else { continue }
            let root = find(a)
            let area = Double(0.5 * simd_length(simd_cross(vertices[b] - vertices[a], vertices[c] - vertices[a])))
            let updated = (componentArea[root] ?? 0) + (area.isFinite ? area : 0)
            componentArea[root] = updated
            if updated > maxArea { maxArea = updated }
        }

        guard maxArea > 0, componentArea.count > 1 else { return self }
        let threshold = maxArea * Double(max(0, minAreaFraction))

        var keptTris: [SIMD3<UInt32>] = []
        keptTris.reserveCapacity(triangles.count)
        for tri in triangles {
            let a = Int(tri.x)
            guard a < vertices.count else { continue }
            if (componentArea[find(a)] ?? 0) >= threshold {
                keptTris.append(tri)
            }
        }

        guard !keptTris.isEmpty else { return self }
        return PrintMesh(vertices: vertices, triangles: keptTris, isZUp: isZUp).compacted()
    }

    /// Slices the bottom `cutHeightMM` off a Z-up mesh along a clean horizontal plane
    /// (`Z = minZ + cutHeightMM`) using 3-state vertex classification (reusing on-plane vertices),
    /// clips all straddling triangles without duplicate slivers, and caps nested/hollow cross-sections
    /// with hole-aware downward-facing (`-Z`) ear-clipped triangles.
    func trimmingBottom(byMM cutHeightMM: Float) -> PrintMesh {
        guard !isEmpty, cutHeightMM.isFinite, cutHeightMM > 0.05 else { return self }

        let bounds = boundingBox
        let totalHeight = bounds.max.z - bounds.min.z
        let clampedCut = min(cutHeightMM, totalHeight * 0.75)
        guard clampedCut > 0.05 else { return self }
        let cutZ = bounds.min.z + clampedCut
        let eps: Float = 1e-3

        // 3-state classification: -1 = below, 0 = on plane (snapped cleanly to cutZ), +1 = above.
        var outVerts = vertices
        var side = [Int8](repeating: 0, count: outVerts.count)
        for i in outVerts.indices {
            let dz = outVerts[i].z - cutZ
            if dz > eps {
                side[i] = 1
            } else if dz < -eps {
                side[i] = -1
            } else {
                side[i] = 0
                outVerts[i].z = cutZ
            }
        }

        var outTris: [SIMD3<UInt32>] = []
        outTris.reserveCapacity(triangles.count)

        struct EdgePair: Hashable {
            let a: Int
            let b: Int
        }
        var edgeSplitCache: [EdgePair: UInt32] = [:]

        func splitEdge(_ i0: UInt32, _ i1: UInt32) -> UInt32 {
            let a = Int(i0), b = Int(i1)
            let key = a < b ? EdgePair(a: a, b: b) : EdgePair(a: b, b: a)
            if let cached = edgeSplitCache[key] { return cached }
            let p0 = outVerts[a]
            let p1 = outVerts[b]
            let dz = p1.z - p0.z
            let t = abs(dz) > 1e-9 ? max(0, min(1, (cutZ - p0.z) / dz)) : 0.5
            let p = SIMD3<Float>(
                p0.x + (p1.x - p0.x) * t,
                p0.y + (p1.y - p0.y) * t,
                cutZ
            )
            let idx = UInt32(outVerts.count)
            outVerts.append(p)
            edgeSplitCache[key] = idx
            return idx
        }

        // Directed boundary edges on Z = cutZ with orientation matching the downward (-Z) cap.
        var cutNext: [UInt32: [UInt32]] = [:]

        @inline(__always)
        func recordCapEdge(_ from: UInt32, _ to: UInt32) {
            if from != to {
                cutNext[from, default: []].append(to)
            }
        }

        for tri in triangles {
            let i0 = tri.x, i1 = tri.y, i2 = tri.z
            let s0 = side[Int(i0)], s1 = side[Int(i1)], s2 = side[Int(i2)]

            // Discard triangles completely below or lying flat on the cut plane.
            if s0 <= 0 && s1 <= 0 && s2 <= 0 {
                continue
            }

            // Keep triangles with no vertex strictly below cutZ.
            if s0 >= 0 && s1 >= 0 && s2 >= 0 {
                outTris.append(tri)
                // If an edge lies right on Z = cutZ (two vertices have side == 0 and the 3rd is +1),
                // record the reversed edge so the bottom cap stitches seamlessly onto it.
                if s0 == 0 && s1 == 0 {
                    recordCapEdge(i1, i0)
                } else if s1 == 0 && s2 == 0 {
                    recordCapEdge(i2, i1)
                } else if s2 == 0 && s0 == 0 {
                    recordCapEdge(i0, i2)
                }
                continue
            }

            let aboveCount = (s0 > 0 ? 1 : 0) + (s1 > 0 ? 1 : 0) + (s2 > 0 ? 1 : 0)
            let belowCount = (s0 < 0 ? 1 : 0) + (s1 < 0 ? 1 : 0) + (s2 < 0 ? 1 : 0)

            if aboveCount == 1 && belowCount == 2 {
                // Rotate so `a` is the single vertex above.
                let a: UInt32, b: UInt32, c: UInt32
                if s0 > 0 { a = i0; b = i1; c = i2 }
                else if s1 > 0 { a = i1; b = i2; c = i0 }
                else { a = i2; b = i0; c = i1 }
                let ab = splitEdge(a, b)
                let ca = splitEdge(c, a)
                if a != ab, ab != ca, ca != a {
                    outTris.append(SIMD3(a, ab, ca))
                    recordCapEdge(ca, ab)
                }
            } else if aboveCount == 2 && belowCount == 1 {
                // Rotate so `a` is the single vertex below.
                let a: UInt32, b: UInt32, c: UInt32
                if s0 < 0 { a = i0; b = i1; c = i2 }
                else if s1 < 0 { a = i1; b = i2; c = i0 }
                else { a = i2; b = i0; c = i1 }
                let ab = splitEdge(a, b)
                let ca = splitEdge(c, a)
                if ab != b, b != c, ab != c {
                    outTris.append(SIMD3(ab, b, c))
                }
                if ab != c, c != ca, ab != ca {
                    outTris.append(SIMD3(ab, c, ca))
                }
                recordCapEdge(ab, ca)
            } else {
                // Exactly 1 above (+1), 1 on-plane (0), 1 below (-1).
                // Rotate so `on` is the vertex with side == 0.
                let on: UInt32, nextV: UInt32, prevV: UInt32
                let nextSide: Int8
                if s0 == 0 { on = i0; nextV = i1; prevV = i2; nextSide = s1 }
                else if s1 == 0 { on = i1; nextV = i2; prevV = i0; nextSide = s2 }
                else { on = i2; nextV = i0; prevV = i1; nextSide = s0 }

                let split = splitEdge(nextV, prevV)
                if nextSide > 0 {
                    // nextV is above, prevV is below -> kept triangle is (on, nextV, split).
                    // Its cut-plane edge runs split -> on, so cap edge runs on -> split.
                    if on != nextV, nextV != split, on != split {
                        outTris.append(SIMD3(on, nextV, split))
                        recordCapEdge(on, split)
                    }
                } else {
                    // prevV is above, nextV is below -> kept triangle is (on, split, prevV).
                    // Its cut-plane edge runs on -> split, so cap edge runs split -> on.
                    if on != split, split != prevV, on != prevV {
                        outTris.append(SIMD3(on, split, prevV))
                        recordCapEdge(split, on)
                    }
                }
            }
        }

        // Trace closed planar loops on Z = cutZ and cap with hole-aware 2D triangulation (keeps vases/tubes hollow!).
        let loops = traceLoops(from: cutNext)
        let capTris = triangulatePlanarLoopsWithHolesXY(loops: loops, vertices: outVerts)
        outTris.append(contentsOf: capTris)

        guard !outTris.isEmpty else { return self }
        return PrintMesh(vertices: outVerts, triangles: outTris, isZUp: isZUp).compacted()
    }

    /// Detects open boundary loops via directed half-edge traversal and closes each hole with
    /// strictly outward-oriented triangles (preserving boundary loop winding without inversion).
    func fillingHoles(maxLoopVertices: Int = 2048) -> PrintMesh {
        guard !isEmpty else { return self }

        struct DirectedEdge: Hashable {
            let start: UInt32
            let end: UInt32
        }

        var edgeCounts: [DirectedEdge: Int] = [:]
        edgeCounts.reserveCapacity(triangles.count * 3)
        for tri in triangles {
            edgeCounts[DirectedEdge(start: tri.x, end: tri.y), default: 0] += 1
            edgeCounts[DirectedEdge(start: tri.y, end: tri.z), default: 0] += 1
            edgeCounts[DirectedEdge(start: tri.z, end: tri.x), default: 0] += 1
        }

        // Any single directed edge (u -> v) without twin (v -> u) lies on an open boundary.
        // Hole-filling faces must run (v -> u) to maintain outward CCW winding across the seam.
        var holeNext: [UInt32: [UInt32]] = [:]
        for (edge, count) in edgeCounts where count == 1 {
            if edgeCounts[DirectedEdge(start: edge.end, end: edge.start)] == nil {
                holeNext[edge.end, default: []].append(edge.start)
            }
        }

        guard !holeNext.isEmpty else { return self }

        let loops = traceLoops(from: holeNext)
        guard !loops.isEmpty else { return self }

        var outVerts = vertices
        var outTris = triangles

        for loop in loops {
            guard loop.count >= 3, loop.count <= maxLoopVertices else { continue }

            if loop.count == 3 {
                let candidate = SIMD3(loop[0], loop[1], loop[2])
                if edgeCounts[DirectedEdge(start: candidate.x, end: candidate.y)] == nil {
                    outTris.append(candidate)
                }
                continue
            }

            let earClipped = triangulateLoop3DPreservingWinding(loop: loop, vertices: outVerts)
            if earClipped.count == loop.count - 2 {
                outTris.append(contentsOf: earClipped)
            } else {
                var centroid = SIMD3<Double>.zero
                for idx in loop {
                    let p = outVerts[Int(idx)]
                    centroid += SIMD3<Double>(Double(p.x), Double(p.y), Double(p.z))
                }
                centroid /= Double(loop.count)
                let centerIdx = UInt32(outVerts.count)
                outVerts.append(SIMD3<Float>(Float(centroid.x), Float(centroid.y), Float(centroid.z)))
                for i in 0..<loop.count {
                    let a = loop[i]
                    let b = loop[(i + 1) % loop.count]
                    outTris.append(SIMD3(a, b, centerIdx))
                }
            }
        }

        return PrintMesh(vertices: outVerts, triangles: outTris, isZUp: isZUp)
    }

    /// Non-shrinking Gabriel Taubin (1995) λ/μ surface smoothing filter using flat CSR adjacency
    /// (zero per-vertex Set heap allocations), pinning open boundary and non-manifold vertices.
    func smoothedTaubin(iterations: Int, lambda: Float = 0.50, mu: Float = -0.53) -> PrintMesh {
        guard !isEmpty, iterations > 0 else { return self }

        let n = vertices.count
        var edgeCounts: [UInt64: Int] = [:]
        edgeCounts.reserveCapacity(triangles.count * 2)

        for tri in triangles {
            let a = Int(tri.x), b = Int(tri.y), c = Int(tri.z)
            guard a < n, b < n, c < n else { continue }
            edgeCounts[(UInt64(min(a, b)) << 32) | UInt64(max(a, b)), default: 0] += 1
            edgeCounts[(UInt64(min(b, c)) << 32) | UInt64(max(b, c)), default: 0] += 1
            edgeCounts[(UInt64(min(c, a)) << 32) | UInt64(max(c, a)), default: 0] += 1
        }

        // Build flat CSR adjacency list from unique undirected edges + pin boundary & non-manifold verts.
        var degree = [Int](repeating: 0, count: n)
        var isPinned = [Bool](repeating: false, count: n)

        for (key, count) in edgeCounts {
            let u = Int(key >> 32)
            let v = Int(key & 0xFFFF_FFFF)
            degree[u] += 1
            degree[v] += 1
            if count != 2 {
                isPinned[u] = true
                isPinned[v] = true
            }
        }

        var offsets = [Int](repeating: 0, count: n + 1)
        for i in 0..<n {
            offsets[i + 1] = offsets[i] + degree[i]
        }

        var adj = [Int](repeating: 0, count: offsets[n])
        var cursor = offsets
        for key in edgeCounts.keys {
            let u = Int(key >> 32)
            let v = Int(key & 0xFFFF_FFFF)
            adj[cursor[u]] = v
            cursor[u] += 1
            adj[cursor[v]] = u
            cursor[v] += 1
        }

        var current = vertices
        var next = vertices

        func step(factor: Float) {
            for i in 0..<n {
                let start = offsets[i]
                let end = offsets[i + 1]
                if isPinned[i] || start == end {
                    next[i] = current[i]
                    continue
                }
                var sum = SIMD3<Float>.zero
                for k in start..<end {
                    sum += current[adj[k]]
                }
                let avg = sum / Float(end - start)
                next[i] = current[i] + factor * (avg - current[i])
            }
            swap(&current, &next)
        }

        for _ in 0..<iterations {
            step(factor: lambda)
            step(factor: mu)
        }

        return PrintMesh(vertices: current, triangles: triangles, isZUp: isZUp)
    }

    /// Simplifies the mesh using MIT-licensed `meshoptimizer` Garland-Heckbert QEM edge-collapse
    /// decimation with optimal vertex placement, exact millimeter error tolerance, and optional
    /// flat-base vertex locking so trimmed print bases stay razor-flat on `Z = 0`.
    func simplifiedQEM(
        maxErrorMM: Float,
        minTriangles: Int = 64,
        lockBorder: Bool = true,
        lockBasePlaneZ: Float? = nil
    ) -> PrintMesh {
        guard triangles.count > 12, maxErrorMM.isFinite, maxErrorMM > 0 else { return self }

        let indexCount = triangles.count * 3
        var indices = [UInt32]()
        indices.reserveCapacity(indexCount)
        for tri in triangles {
            indices.append(tri.x)
            indices.append(tri.y)
            indices.append(tri.z)
        }

        var positions = [Float]()
        positions.reserveCapacity(vertices.count * 3)
        for v in vertices {
            positions.append(v.x)
            positions.append(v.y)
            positions.append(v.z)
        }

        var lockMask: [UInt8]? = nil
        if let baseZ = lockBasePlaneZ {
            var mask = [UInt8](repeating: 0, count: vertices.count)
            for (i, v) in vertices.enumerated() where v.z <= baseZ + 0.05 {
                mask[i] = 1 // meshopt_SimplifyVertex_Lock
            }
            lockMask = mask
        }

        let targetTriangleCount = min(triangles.count, max(12, minTriangles))
        let targetIndexCount = targetTriangleCount * 3
        var achievedError: Float = 0

        let simplifiedIndexCount: Int = indices.withUnsafeMutableBufferPointer { idxBuf in
            positions.withUnsafeMutableBufferPointer { posBuf in
                if let mask = lockMask {
                    return mask.withUnsafeBufferPointer { lockBuf in
                        scan3d_simplify_mesh_qem(
                            idxBuf.baseAddress,
                            idxBuf.count,
                            posBuf.baseAddress,
                            vertices.count,
                            lockBuf.baseAddress,
                            targetIndexCount,
                            maxErrorMM,
                            lockBorder ? 1 : 0,
                            &achievedError
                        )
                    }
                } else {
                    return scan3d_simplify_mesh_qem(
                        idxBuf.baseAddress,
                        idxBuf.count,
                        posBuf.baseAddress,
                        vertices.count,
                        nil,
                        targetIndexCount,
                        maxErrorMM,
                        lockBorder ? 1 : 0,
                        &achievedError
                    )
                }
            }
        }

        guard simplifiedIndexCount >= 3, simplifiedIndexCount % 3 == 0 else { return self }

        var updatedVertices = [SIMD3<Float>]()
        updatedVertices.reserveCapacity(vertices.count)
        for i in 0..<vertices.count {
            let base = i * 3
            updatedVertices.append(SIMD3<Float>(positions[base], positions[base + 1], positions[base + 2]))
        }

        var rawTriangles = [SIMD3<UInt32>]()
        rawTriangles.reserveCapacity(simplifiedIndexCount / 3)
        var i = 0
        while i + 2 < simplifiedIndexCount {
            rawTriangles.append(SIMD3<UInt32>(indices[i], indices[i + 1], indices[i + 2]))
            i += 3
        }

        let identityRemap = Array(0..<updatedVertices.count)
        let deduped = deduplicatedTriangles(from: rawTriangles, remap: identityRemap, vertexCount: updatedVertices.count)
        guard !deduped.isEmpty else { return self }
        return PrintMesh(vertices: updatedVertices, triangles: deduped, isZUp: isZUp).compacted()
    }

    // MARK: - Triangle Deduplication

    private func deduplicatedTriangles(
        from source: [SIMD3<UInt32>],
        remap: [Int],
        vertexCount: Int
    ) -> [SIMD3<UInt32>] {
        struct UnorderedTriKey: Hashable {
            let a: Int
            let b: Int
            let c: Int

            init(_ i0: Int, _ i1: Int, _ i2: Int) {
                var x = i0, y = i1, z = i2
                if x > y { swap(&x, &y) }
                if y > z { swap(&y, &z) }
                if x > y { swap(&x, &y) }
                self.a = x
                self.b = y
                self.c = z
            }
        }

        var seen = Set<UnorderedTriKey>()
        seen.reserveCapacity(source.count)
        var out: [SIMD3<UInt32>] = []
        out.reserveCapacity(source.count)

        for tri in source {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertexCount, i1 < vertexCount, i2 < vertexCount else { continue }
            let a = remap[i0], b = remap[i1], c = remap[i2]
            guard a >= 0, b >= 0, c >= 0, a != b, b != c, a != c else { continue }
            if seen.insert(UnorderedTriKey(a, b, c)).inserted {
                out.append(SIMD3<UInt32>(UInt32(a), UInt32(b), UInt32(c)))
            }
        }
        return out
    }

    // MARK: - Deterministic Pinch-Safe Loop Tracing

    private func traceLoops(from adjacency: [UInt32: [UInt32]]) -> [[UInt32]] {
        var remaining = adjacency
        for key in remaining.keys {
            remaining[key]?.sort()
        }
        var loops: [[UInt32]] = []

        while let start = remaining.keys.sorted().first(where: { !(remaining[$0]?.isEmpty ?? true) }) {
            var path: [UInt32] = [start]
            var indexInPath: [UInt32: Int] = [start: 0]
            var current = start

            while let nextList = remaining[current], !nextList.isEmpty {
                let next = nextList[0]
                if nextList.count == 1 {
                    remaining.removeValue(forKey: current)
                } else {
                    remaining[current]?.removeFirst()
                }

                if next == start {
                    if path.count >= 3 {
                        loops.append(path)
                    }
                    break
                }

                if let splitIndex = indexInPath[next] {
                    // Pinch vertex (figure-8): extract the closed sub-loop AND continue tracing
                    // from `next` so the prefix edges are never discarded!
                    let subLoop = Array(path[splitIndex...])
                    if subLoop.count >= 3 {
                        loops.append(subLoop)
                    }
                    for removed in path[(splitIndex + 1)...] {
                        indexInPath.removeValue(forKey: removed)
                    }
                    path.removeSubrange((splitIndex + 1)...)
                    current = next
                    continue
                }

                indexInPath[next] = path.count
                path.append(next)
                current = next
            }
        }

        return loops
    }

    // MARK: - Hole-Aware Planar Capping (Earcut-Style Bridge + Ear Clipping)

    private func triangulatePlanarLoopsWithHolesXY(
        loops: [[UInt32]],
        vertices: [SIMD3<Float>]
    ) -> [SIMD3<UInt32>] {
        struct PlanarLoop {
            let vertices: [UInt32]
            let pts: [SIMD2<Float>]
            let signedArea2: Float
        }

        var outers: [PlanarLoop] = []
        var holes: [PlanarLoop] = []

        for loop in loops where loop.count >= 3 {
            let pts = loop.map { SIMD2<Float>(vertices[Int($0)].x, vertices[Int($0)].y) }
            let area2 = signedArea2D(pts)
            guard abs(area2) > 1e-6 else { continue }
            // Downward (-Z) outer cap loops run CW (negative signedArea2); inner holes run CCW (positive).
            if area2 < 0 {
                outers.append(PlanarLoop(vertices: loop, pts: pts, signedArea2: area2))
            } else {
                holes.append(PlanarLoop(vertices: loop, pts: pts, signedArea2: area2))
            }
        }

        // If every loop had positive area (e.g. an inverted shell), cap them conservatively as CW outers.
        if outers.isEmpty && !holes.isEmpty {
            outers = holes.map {
                PlanarLoop(vertices: $0.vertices.reversed(), pts: $0.pts.reversed(), signedArea2: -$0.signedArea2)
            }
            holes.removeAll()
        }

        // Group each inner hole under its smallest containing outer loop.
        var assignedHoles = [[PlanarLoop]](repeating: [], count: outers.count)
        for hole in holes {
            guard let samplePt = hole.pts.first else { continue }
            var bestOuter: Int?
            var smallestAbsArea = Float.greatestFiniteMagnitude
            for (idx, outer) in outers.enumerated() {
                if pointInPolygon2D(samplePt, polygon: outer.pts) {
                    let absArea = abs(outer.signedArea2)
                    if absArea < smallestAbsArea {
                        smallestAbsArea = absArea
                        bestOuter = idx
                    }
                }
            }
            if let bestOuter {
                assignedHoles[bestOuter].append(hole)
            }
        }

        var allTriangles: [SIMD3<UInt32>] = []
        for (idx, outer) in outers.enumerated() {
            var mergedLoop = outer.vertices
            var mergedPts = outer.pts

            // Sort holes right-to-left by maximum X vertex so bridges never cross unprocessed holes.
            let sortedHoles = assignedHoles[idx].sorted { lhs, rhs in
                let maxX1 = lhs.pts.map(\.x).max() ?? -.infinity
                let maxX2 = rhs.pts.map(\.x).max() ?? -.infinity
                return maxX1 > maxX2
            }

            for hole in sortedHoles {
                if let bridged = bridgeHole(
                    outerLoop: mergedLoop,
                    outerPts: mergedPts,
                    holeLoop: hole.vertices,
                    holePts: hole.pts
                ) {
                    mergedLoop = bridged.loop
                    mergedPts = bridged.pts
                }
            }

            let tris = earClip2D(loop: mergedLoop, points2D: mergedPts, desiredCCW: false, preserveWinding: true)
            allTriangles.append(contentsOf: tris)
        }

        return allTriangles
    }

    private func bridgeHole(
        outerLoop: [UInt32],
        outerPts: [SIMD2<Float>],
        holeLoop: [UInt32],
        holePts: [SIMD2<Float>]
    ) -> (loop: [UInt32], pts: [SIMD2<Float>])? {
        guard !outerLoop.isEmpty, !holeLoop.isEmpty else { return nil }

        // Find rightmost vertex in the hole.
        var holeRightIdx = 0
        for i in 1..<holePts.count where holePts[i].x > holePts[holeRightIdx].x {
            holeRightIdx = i
        }
        let hPt = holePts[holeRightIdx]

        // Find closest outer vertex strictly to the right (or nearest overall) to connect cleanly.
        var bestOuterIdx = 0
        var bestDistSq = Float.greatestFiniteMagnitude
        for i in 0..<outerPts.count {
            let oPt = outerPts[i]
            let dx = oPt.x - hPt.x
            let dy = oPt.y - hPt.y
            let distSq = dx * dx + dy * dy
            let penalty: Float = dx >= -1e-4 ? 1.0 : 100.0
            let score = distSq * penalty
            if score < bestDistSq {
                bestDistSq = score
                bestOuterIdx = i
            }
        }

        // Splice: outer[0...bestOuterIdx] + hole rotated from holeRightIdx + hole[holeRightIdx] + outer[bestOuterIdx...]
        var newLoop: [UInt32] = []
        var newPts: [SIMD2<Float>] = []
        newLoop.reserveCapacity(outerLoop.count + holeLoop.count + 2)
        newPts.reserveCapacity(outerPts.count + holePts.count + 2)

        for i in 0...bestOuterIdx {
            newLoop.append(outerLoop[i])
            newPts.append(outerPts[i])
        }
        for step in 0...holeLoop.count {
            let idx = (holeRightIdx + step) % holeLoop.count
            newLoop.append(holeLoop[idx])
            newPts.append(holePts[idx])
        }
        for i in bestOuterIdx..<outerLoop.count {
            newLoop.append(outerLoop[i])
            newPts.append(outerPts[i])
        }
        return (newLoop, newPts)
    }

    /// Projects a 3D boundary loop onto its Newell normal plane and triangulates strictly preserving `loop` winding.
    private func triangulateLoop3DPreservingWinding(loop: [UInt32], vertices: [SIMD3<Float>]) -> [SIMD3<UInt32>] {
        var normal = SIMD3<Float>.zero
        for i in 0..<loop.count {
            let curr = vertices[Int(loop[i])]
            let next = vertices[Int(loop[(i + 1) % loop.count])]
            normal.x += (curr.y - next.y) * (curr.z + next.z)
            normal.y += (curr.z - next.z) * (curr.x + next.x)
            normal.z += (curr.x - next.x) * (curr.y + next.y)
        }
        let len = simd_length(normal)
        guard len.isFinite, len > 1e-8 else { return [] }
        let n = normal / len

        let ref: SIMD3<Float> = abs(n.x) < 0.9 ? SIMD3(1, 0, 0) : SIMD3(0, 1, 0)
        let u = simd_normalize(simd_cross(n, ref))
        let v = simd_cross(n, u)

        let origin = vertices[Int(loop[0])]
        let pts2D: [SIMD2<Float>] = loop.map {
            let d = vertices[Int($0)] - origin
            return SIMD2<Float>(simd_dot(d, u), simd_dot(d, v))
        }

        // Because (u, v, n) is right-handed and `n` is Newell's normal for `loop`,
        // the projected 2D polygon is CCW (`desiredCCW: true`); never reverse `loop`!
        let area2 = signedArea2D(pts2D)
        guard area2 > 0 else { return [] }
        return earClip2D(loop: loop, points2D: pts2D, desiredCCW: true, preserveWinding: true)
    }

    private func signedArea2D(_ pts: [SIMD2<Float>]) -> Float {
        var area2: Float = 0
        for i in 0..<pts.count {
            let a = pts[i]
            let b = pts[(i + 1) % pts.count]
            area2 += (a.x * b.y - b.x * a.y)
        }
        return area2
    }

    private func pointInPolygon2D(_ pt: SIMD2<Float>, polygon: [SIMD2<Float>]) -> Bool {
        var inside = false
        var j = polygon.count - 1
        for i in 0..<polygon.count {
            let pi = polygon[i]
            let pj = polygon[j]
            if ((pi.y > pt.y) != (pj.y > pt.y)) {
                let xIntersect = (pj.x - pi.x) * (pt.y - pi.y) / (pj.y - pi.y) + pi.x
                if pt.x < xIntersect {
                    inside.toggle()
                }
            }
            j = i
        }
        return inside
    }

    private func earClip2D(
        loop: [UInt32],
        points2D: [SIMD2<Float>],
        desiredCCW: Bool,
        preserveWinding: Bool
    ) -> [SIMD3<UInt32>] {
        guard loop.count >= 3 else { return [] }

        var polyIndices = Array(0..<loop.count)
        if !preserveWinding {
            let isCCW = signedArea2D(points2D) >= 0
            if isCCW != desiredCCW {
                polyIndices.reverse()
            }
        }

        // Scale epsilon relative to polygon bounding size so tiny scaled parts work cleanly.
        var minP = points2D[0], maxP = points2D[0]
        for p in points2D.dropFirst() {
            minP = simd_min(minP, p)
            maxP = simd_max(maxP, p)
        }
        let span = max(maxP.x - minP.x, maxP.y - minP.y, 1e-3)
        let areaEps = span * span * 1e-9

        func cross2D(_ a: SIMD2<Float>, _ b: SIMD2<Float>, _ c: SIMD2<Float>) -> Float {
            (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
        }

        func pointInTriangle(_ p: SIMD2<Float>, _ a: SIMD2<Float>, _ b: SIMD2<Float>, _ c: SIMD2<Float>) -> Bool {
            let sign: Float = desiredCCW ? 1 : -1
            let d1 = cross2D(a, b, p) * sign
            let d2 = cross2D(b, c, p) * sign
            let d3 = cross2D(c, a, p) * sign
            return d1 >= -areaEps && d2 >= -areaEps && d3 >= -areaEps
        }

        var result: [SIMD3<UInt32>] = []
        result.reserveCapacity(loop.count - 2)

        let sign: Float = desiredCCW ? 1 : -1
        var guardCounter = polyIndices.count * polyIndices.count

        while polyIndices.count > 3 && guardCounter > 0 {
            guardCounter -= 1
            var earFound = false

            for i in 0..<polyIndices.count {
                let prev = polyIndices[(i + polyIndices.count - 1) % polyIndices.count]
                let curr = polyIndices[i]
                let next = polyIndices[(i + 1) % polyIndices.count]

                let a = points2D[prev]
                let b = points2D[curr]
                let c = points2D[next]

                if cross2D(a, b, c) * sign <= areaEps { continue }

                let minX = min(a.x, b.x, c.x) - 1e-5
                let maxX = max(a.x, b.x, c.x) + 1e-5
                let minY = min(a.y, b.y, c.y) - 1e-5
                let maxY = max(a.y, b.y, c.y) + 1e-5

                var containsOther = false
                for j in 0..<polyIndices.count {
                    let test = polyIndices[j]
                    if test == prev || test == curr || test == next { continue }
                    let tp = points2D[test]
                    if tp.x < minX || tp.x > maxX || tp.y < minY || tp.y > maxY { continue }
                    if loop[test] == loop[prev] || loop[test] == loop[curr] || loop[test] == loop[next] { continue }
                    if pointInTriangle(tp, a, b, c) {
                        containsOther = true
                        break
                    }
                }
                if containsOther { continue }

                result.append(SIMD3(loop[prev], loop[curr], loop[next]))
                polyIndices.remove(at: i)
                earFound = true
                break
            }

            if !earFound { break }
        }

        if polyIndices.count == 3 {
            let i0 = loop[polyIndices[0]], i1 = loop[polyIndices[1]], i2 = loop[polyIndices[2]]
            if i0 != i1, i1 != i2, i0 != i2 {
                result.append(SIMD3(i0, i1, i2))
            }
        }

        return result
    }
}
