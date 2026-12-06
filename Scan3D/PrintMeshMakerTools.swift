import Foundation
import simd

/// 2D cross-section contour extracted by slicing a Z-up millimeter `PrintMesh` at height `zMM`,
/// exported at exact 1:1 millimeter scale to **SVG** or **AutoCAD DXF** for Fusion 360,
/// FreeCAD, Onshape, Illustrator, and laser cutters.
struct CrossSectionSlice: Equatable, Sendable {
    let zHeightMM: Float
    /// Ordered polylines in millimeters `(x, y)` on the cut plane.
    let loops: [[SIMD2<Float>]]
    let boundingMin: SIMD2<Float>
    let boundingMax: SIMD2<Float>

    var widthMM: Float { max(0, boundingMax.x - boundingMin.x) }
    var depthMM: Float { max(0, boundingMax.y - boundingMin.y) }
    var isEmpty: Bool { loops.isEmpty }

    /// Encodes exact 1:1 millimeter SVG (viewBox and width/height both in `mm`) ready for Fusion 360 / Onshape / Illustrator.
    func encodeSVG(name: String = "Cross Section") -> Data {
        let pad: Float = 2.0
        let minX = boundingMin.x - pad
        let minY = boundingMin.y - pad
        let w = max(1.0, widthMM + pad * 2)
        let h = max(1.0, depthMM + pad * 2)

        var svg = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        svg += String(
            format: "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.3fmm\" height=\"%.3fmm\" viewBox=\"%.3f %.3f %.3f %.3f\">\n",
            w, h, minX, -boundingMax.y - pad, w, h
        )
        svg += "  <!-- 3D Scan 1:1 mm Cross Section at Z = \(String(format: "%.2f", zHeightMM)) mm -->\n"
        svg += "  <g fill=\"none\" stroke=\"#0EA5A4\" stroke-width=\"0.25\" stroke-linejoin=\"round\">\n"

        for loop in loops where loop.count >= 2 {
            var d = ""
            d.reserveCapacity(loop.count * 22)
            for (i, pt) in loop.enumerated() {
                // Flip Y for SVG top-down screen coordinates while preserving true mm coordinates.
                let cmd = i == 0 ? "M" : "L"
                d += String(format: "%@%.3f %.3f ", cmd, pt.x, -pt.y)
            }
            if loop.count >= 3, simd_distance(loop.first!, loop.last!) < 0.25 {
                d += "Z"
            }
            svg += "    <path d=\"\(d.trimmingCharacters(in: .whitespaces))\"/>\n"
        }

        svg += "  </g>\n</svg>\n"
        return Data(svg.utf8)
    }

    /// Encodes exact 1:1 millimeter AutoCAD R12 DXF (`$INSUNITS = 4` millimeters) with closed LWPOLYLINE/LINE entities
    /// that import cleanly into Fusion 360, FreeCAD, SolidWorks, and Onshape.
    func encodeDXF() -> Data {
        var dxf = ""
        dxf.reserveCapacity(loops.reduce(0) { $0 + $1.count * 64 } + 512)

        // Minimal DXF header specifying millimeter units ($INSUNITS = 4).
        dxf += "0\nSECTION\n2\nHEADER\n"
        dxf += "9\n$INSUNITS\n70\n4\n"
        dxf += "0\nENDSEC\n"
        dxf += "0\nSECTION\n2\nENTITIES\n"

        for loop in loops where loop.count >= 2 {
            let count = loop.count
            let isClosed = count >= 3 && simd_distance(loop[0], loop[count - 1]) < 0.25
            let segCount = isClosed ? count : count - 1
            for i in 0..<segCount {
                let a = loop[i]
                let b = loop[(i + 1) % count]
                guard simd_distance_squared(a, b) > 1e-8 else { continue }
                dxf += "0\nLINE\n8\nCROSS_SECTION\n"
                dxf += String(format: "10\n%.4f\n20\n%.4f\n30\n0.0\n", a.x, a.y)
                dxf += String(format: "11\n%.4f\n21\n%.4f\n31\n0.0\n", b.x, b.y)
            }
        }

        dxf += "0\nENDSEC\n0\nEOF\n"
        return Data(dxf.utf8)
    }
}

extension PrintMesh {
    /// Extracts 2D millimeter cross-section contour loops at height `zHeightMM` above the build plate.
    func crossSection(atZ zHeightMM: Float) -> CrossSectionSlice {
        guard !isEmpty else {
            return CrossSectionSlice(zHeightMM: zHeightMM, loops: [], boundingMin: .zero, boundingMax: .zero)
        }

        let bounds = boundingBox
        let z = max(bounds.min.z + 0.05, min(bounds.max.z - 0.05, zHeightMM))
        var segments: [(SIMD2<Float>, SIMD2<Float>)] = []
        segments.reserveCapacity(triangles.count / 10)

        for tri in triangles {
            let v0 = vertices[Int(tri.x)]
            let v1 = vertices[Int(tri.y)]
            let v2 = vertices[Int(tri.z)]
            let d0 = v0.z - z
            let d1 = v1.z - z
            let d2 = v2.z - z

            var hits: [SIMD2<Float>] = []
            func testEdge(_ a: SIMD3<Float>, _ b: SIMD3<Float>, _ da: Float, _ db: Float) {
                if (da < 0 && db >= 0) || (da >= 0 && db < 0) {
                    let denom = db - da
                    if abs(denom) > 1e-9 {
                        let t = -da / denom
                        let px = a.x + (b.x - a.x) * t
                        let py = a.y + (b.y - a.y) * t
                        if px.isFinite && py.isFinite {
                            hits.append(SIMD2(px, py))
                        }
                    }
                }
            }
            testEdge(v0, v1, d0, d1)
            testEdge(v1, v2, d1, d2)
            testEdge(v2, v0, d2, d0)

            if hits.count == 2 && simd_distance_squared(hits[0], hits[1]) > 1e-6 {
                segments.append((hits[0], hits[1]))
            }
        }

        guard !segments.isEmpty else {
            return CrossSectionSlice(zHeightMM: z, loops: [], boundingMin: .zero, boundingMax: .zero)
        }

        // Chain segments into ordered contour polylines by spatial endpoint welding (0.05 mm).
        struct PtKey: Hashable { let x: Int64; let y: Int64 }
        func keyFor(_ p: SIMD2<Float>) -> PtKey {
            PtKey(x: Int64((Double(p.x) * 20.0).rounded()), y: Int64((Double(p.y) * 20.0).rounded()))
        }

        var adjacency: [PtKey: [(PtKey, Int)]] = [:]
        var keyToPos: [PtKey: SIMD2<Float>] = [:]
        var used = [Bool](repeating: false, count: segments.count)

        var minP = SIMD2<Float>(.greatestFiniteMagnitude, .greatestFiniteMagnitude)
        var maxP = SIMD2<Float>(-.greatestFiniteMagnitude, -.greatestFiniteMagnitude)

        for (idx, seg) in segments.enumerated() {
            minP = simd_min(minP, simd_min(seg.0, seg.1))
            maxP = simd_max(maxP, simd_max(seg.0, seg.1))
            let k0 = keyFor(seg.0)
            let k1 = keyFor(seg.1)
            if k0 == k1 { used[idx] = true; continue }
            keyToPos[k0] = seg.0
            keyToPos[k1] = seg.1
            adjacency[k0, default: []].append((k1, idx))
            adjacency[k1, default: []].append((k0, idx))
        }

        var loops: [[SIMD2<Float>]] = []
        for startSeg in segments.indices where !used[startSeg] {
            used[startSeg] = true
            let startK = keyFor(segments[startSeg].0)
            var currentK = keyFor(segments[startSeg].1)
            var chain: [SIMD2<Float>] = [keyToPos[startK] ?? segments[startSeg].0, keyToPos[currentK] ?? segments[startSeg].1]

            // Extend forward.
            while let options = adjacency[currentK],
                  let next = options.first(where: { !used[$0.1] }) {
                used[next.1] = true
                currentK = next.0
                if let pos = keyToPos[currentK] {
                    chain.append(pos)
                }
                if currentK == startK { break }
            }

            // If not closed, also extend backward from startK.
            if currentK != startK {
                var backK = startK
                var prefix: [SIMD2<Float>] = []
                while let options = adjacency[backK],
                      let prev = options.first(where: { !used[$0.1] }) {
                    used[prev.1] = true
                    backK = prev.0
                    if let pos = keyToPos[backK] {
                        prefix.append(pos)
                    }
                }
                if !prefix.isEmpty {
                    chain = prefix.reversed() + chain
                }
            }

            if chain.count >= 2 {
                loops.append(chain)
            }
        }

        return CrossSectionSlice(zHeightMM: z, loops: loops, boundingMin: minP, boundingMax: maxP)
    }

    // MARK: - Mirror, Symmetrize, XY Fit Expansion & Split-in-Two

    /// Mirrors the mesh across the YZ plane (`x -> -x`) while flipping triangle winding to preserve
    /// outward normals — ideal for scanning an intact left bracket and printing a right replacement!
    func mirroredX() -> PrintMesh {
        guard !isEmpty else { return self }
        var outVerts = vertices
        for i in outVerts.indices {
            outVerts[i].x = -outVerts[i].x
        }
        var outTris = triangles
        for i in outTris.indices {
            outTris[i] = SIMD3(outTris[i].x, outTris[i].z, outTris[i].y)
        }
        return PrintMesh(vertices: outVerts, triangles: outTris, isZUp: isZUp)
    }

    /// Reconstructs a broken symmetrical part by keeping only the intact half (`keepPositiveX`:
    /// right side `X >= 0` or left side `X <= 0`), clipping cleanly at `X = 0`, mirroring that half
    /// across `X = 0`, and welding the center seam into a single symmetrical watertight solid!
    func symmetrized(keepPositiveX: Bool) -> PrintMesh {
        guard !isEmpty else { return self }
        let bounds = boundingBox
        let midX = (bounds.min.x + bounds.max.x) * 0.5

        // Shift so symmetry plane is X = 0, then clip keeping x >= 0 (or flip first if keeping negative X).
        var shifted = self
        for i in shifted.vertices.indices {
            shifted.vertices[i].x -= midX
        }
        if !keepPositiveX {
            shifted = shifted.mirroredX()
        }

        // Rotate +90° around Y so X >= 0 maps to Z >= 0, clip without capping, then rotate back!
        // Clean inline X >= 0 triangle clipper:
        let eps: Float = 1e-3
        var outVerts = shifted.vertices
        var side = [Int8](repeating: 0, count: outVerts.count)
        for i in outVerts.indices {
            if outVerts[i].x > eps { side[i] = 1 }
            else if outVerts[i].x < -eps { side[i] = -1 }
            else { side[i] = 0; outVerts[i].x = 0 }
        }

        struct EdgePair: Hashable { let a: Int; let b: Int }
        var splitCache: [EdgePair: UInt32] = [:]
        func splitX(_ i0: UInt32, _ i1: UInt32) -> UInt32 {
            let a = Int(i0), b = Int(i1)
            let key = a < b ? EdgePair(a: a, b: b) : EdgePair(a: b, b: a)
            if let cached = splitCache[key] { return cached }
            let p0 = outVerts[a], p1 = outVerts[b]
            let dx = p1.x - p0.x
            let t = abs(dx) > 1e-9 ? max(0, min(1, -p0.x / dx)) : 0.5
            let p = SIMD3<Float>(0, p0.y + (p1.y - p0.y) * t, p0.z + (p1.z - p0.z) * t)
            let idx = UInt32(outVerts.count)
            outVerts.append(p)
            splitCache[key] = idx
            return idx
        }

        var halfTris: [SIMD3<UInt32>] = []
        halfTris.reserveCapacity(shifted.triangles.count)

        for tri in shifted.triangles {
            let i0 = tri.x, i1 = tri.y, i2 = tri.z
            let s0 = side[Int(i0)], s1 = side[Int(i1)], s2 = side[Int(i2)]
            if s0 <= 0 && s1 <= 0 && s2 <= 0 { continue }
            if s0 >= 0 && s1 >= 0 && s2 >= 0 {
                halfTris.append(tri)
                continue
            }
            let above = (s0 > 0 ? 1 : 0) + (s1 > 0 ? 1 : 0) + (s2 > 0 ? 1 : 0)
            let below = (s0 < 0 ? 1 : 0) + (s1 < 0 ? 1 : 0) + (s2 < 0 ? 1 : 0)

            if above == 1 && below == 2 {
                let (a, b, c) = s0 > 0 ? (i0, i1, i2) : (s1 > 0 ? (i1, i2, i0) : (i2, i0, i1))
                let ab = splitX(a, b), ca = splitX(c, a)
                if a != ab, ab != ca, ca != a { halfTris.append(SIMD3(a, ab, ca)) }
            } else if above == 2 && below == 1 {
                let (a, b, c) = s0 < 0 ? (i0, i1, i2) : (s1 < 0 ? (i1, i2, i0) : (i2, i0, i1))
                let ab = splitX(a, b), ca = splitX(c, a)
                if ab != b, b != c, ab != c { halfTris.append(SIMD3(ab, b, c)) }
                if ab != c, c != ca, ab != ca { halfTris.append(SIMD3(ab, c, ca)) }
            } else {
                let (on, nextV, prevV, nextS) = s0 == 0 ? (i0, i1, i2, s1) : (s1 == 0 ? (i1, i2, i0, s2) : (i2, i0, i1, s0))
                let sp = splitX(nextV, prevV)
                if nextS > 0 {
                    if on != nextV, nextV != sp, on != sp { halfTris.append(SIMD3(on, nextV, sp)) }
                } else {
                    if on != sp, sp != prevV, on != prevV { halfTris.append(SIMD3(on, sp, prevV)) }
                }
            }
        }

        let positiveHalf = PrintMesh(vertices: outVerts, triangles: halfTris, isZUp: isZUp).compacted()
        guard !positiveHalf.isEmpty else { return self }
        let mirroredHalf = positiveHalf.mirroredX()

        let offset = UInt32(positiveHalf.vertices.count)
        let combinedVerts = positiveHalf.vertices + mirroredHalf.vertices
        let combinedTris = positiveHalf.triangles + mirroredHalf.triangles.map {
            SIMD3($0.x + offset, $0.y + offset, $0.z + offset)
        }
        return PrintMesh(vertices: combinedVerts, triangles: combinedTris, isZUp: isZUp).welded(toleranceMM: 0.02)
    }

    /// Applies 3D-printing horizontal XY fit compensation (`-0.5 mm` to `+0.5 mm`) along each vertex's
    /// horizontal XY normal component — ideal for dialing in snap-fit lids, holes, and press-fit mounts
    /// without altering Z height!
    func applyingXYFitOffset(mm offsetMM: Float) -> PrintMesh {
        guard !isEmpty, offsetMM.isFinite, abs(offsetMM) > 0.005 else { return self }
        let clamped = max(-1.0, min(1.0, offsetMM))

        // Angle-weighted vertex normals eliminate diagonal triangulation bias on flat walls/corners.
        var normals = [SIMD3<Float>](repeating: .zero, count: vertices.count)
        for tri in triangles {
            let a = Int(tri.x), b = Int(tri.y), c = Int(tri.z)
            guard a < vertices.count, b < vertices.count, c < vertices.count else { continue }
            let va = vertices[a], vb = vertices[b], vc = vertices[c]
            let rawN = simd_cross(vb - va, vc - va)
            let nLen = simd_length(rawN)
            guard nLen.isFinite && nLen > 1e-9 else { continue }
            let unitN = rawN / nLen

            func cornerAngle(_ p: SIMD3<Float>, _ q: SIMD3<Float>, _ r: SIMD3<Float>) -> Float {
                let u = q - p, v = r - p
                let denom = simd_length(u) * simd_length(v)
                guard denom > 1e-9 else { return 0 }
                let cosA = max(-1.0 as Float, min(1.0 as Float, simd_dot(u, v) / denom))
                return acos(cosA)
            }

            normals[a] += unitN * cornerAngle(va, vb, vc)
            normals[b] += unitN * cornerAngle(vb, vc, va)
            normals[c] += unitN * cornerAngle(vc, va, vb)
        }

        var outVerts = vertices
        for i in vertices.indices {
            let xy = SIMD2<Float>(normals[i].x, normals[i].y)
            let len = simd_length(xy)
            if len.isFinite && len > 1e-6 {
                let dir = xy / len
                outVerts[i].x += dir.x * clamped
                outVerts[i].y += dir.y * clamped
            }
        }
        return PrintMesh(vertices: outVerts, triangles: triangles, isZUp: isZUp)
    }

    /// Splits a Z-up mesh cleanly in half along Z (mid-height) or X (mid-width) into two capped,
    /// watertight halves laid flat on their cut faces (`Z = 0`) side-by-side for support-free printing!
    func splitIntoTwoPrintableHalves(alongZ: Bool) -> (partA: PrintMesh, partB: PrintMesh)? {
        guard !isEmpty else { return nil }

        let bounds = boundingBox
        let halfA: PrintMesh
        let halfB: PrintMesh

        if alongZ {
            let halfHeight = (bounds.max.z - bounds.min.z) * 0.5
            guard halfHeight > 1.0 else { return nil }

            // Upper half: trim bottom half off, already seated with cut face on Z = 0!
            halfA = trimmingBottom(byMM: halfHeight)

            // Lower half: flip upside down (180° around X), trim the former top half off ->
            // its cut face is now flat on Z = 0!
            var flipped = self
            for i in flipped.vertices.indices {
                flipped.vertices[i] = SIMD3(flipped.vertices[i].x, -flipped.vertices[i].y, -flipped.vertices[i].z)
            }
            halfB = flipped.trimmingBottom(byMM: halfHeight)
        } else {
            let halfWidth = (bounds.max.x - bounds.min.x) * 0.5
            guard halfWidth > 1.0 else { return nil }

            // Rotate -90° around Y so +X becomes +Z, cut right half & lay cut face flat on Z = 0!
            var rotRight = self
            for i in rotRight.vertices.indices {
                let v = rotRight.vertices[i]
                rotRight.vertices[i] = SIMD3(-v.z, v.y, v.x)
            }
            halfA = rotRight.trimmingBottom(byMM: halfWidth)

            // Rotate +90° around Y so -X becomes +Z, cut left half & lay cut face flat on Z = 0!
            var rotLeft = self
            for i in rotLeft.vertices.indices {
                let v = rotLeft.vertices[i]
                rotLeft.vertices[i] = SIMD3(v.z, v.y, -v.x)
            }
            halfB = rotLeft.trimmingBottom(byMM: halfWidth)
        }

        guard !halfA.isEmpty, !halfB.isEmpty else { return nil }

        // Seat both halves cleanly on Z = 0 and arrange side-by-side along X with a 10 mm gap!
        func seatedOnZ(_ m: PrintMesh) -> PrintMesh {
            var copy = m
            let b = copy.boundingBox
            let off = SIMD3((b.min.x + b.max.x) * 0.5, (b.min.y + b.max.y) * 0.5, b.min.z)
            for i in copy.vertices.indices { copy.vertices[i] -= off }
            return copy
        }

        var a = seatedOnZ(halfA)
        var b = seatedOnZ(halfB)
        let shiftX = (a.dimensionsMM.x + b.dimensionsMM.x) * 0.5 + 10.0
        for i in a.vertices.indices { a.vertices[i].x -= shiftX * 0.5 }
        for i in b.vertices.indices { b.vertices[i].x += shiftX * 0.5 }
        return (a, b)
    }
}
