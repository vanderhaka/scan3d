import Foundation
import RealityKit
import simd

/// Applies weld-safe De-Spiking, C++17 Edge-Preserving Bilateral Normal Filtering, and seam-safe
/// 4× Loop Subdivision directly to a RealityKit `Entity`'s `MeshResource` while preserving 100%
/// of Apple's baked PBR textures (`diffuse`, `normal`, `roughness`, `AO`) with zero UV seam cracks.
enum TexturedMeshPolisher {
    struct RawPartData: Sendable {
        let positions: [SIMD3<Float>]
        let uvs: [SIMD2<Float>]?
        let indices: [UInt32]
    }

    struct PolishedPartData: Sendable {
        let positions: [SIMD3<Float>]
        let normals: [SIMD3<Float>]
        let uvs: [SIMD2<Float>]?
        let indices: [UInt32]
    }

    /// Pure geometry polish function (unit-testable off main actor & on Simulator).
    static func polishPart(
        _ input: RawPartData,
        subdivide: Bool = true,
        normalIterations: Int = 14,
        vertexIterations: Int = 9,
        sigmaRange: Float = 0.64
    ) -> PolishedPartData? {
        let triCount = input.indices.count / 3
        guard triCount >= 120, !input.positions.isEmpty else { return nil }

        // 1. Spatial weld map (stitch UV-split vertices into shared 3D manifold topology so
        // Bilateral Denoising and Loop Subdivision never crack open UV texture seams).
        var minP = input.positions[0], maxP = input.positions[0]
        for p in input.positions where p.x.isFinite && p.y.isFinite && p.z.isFinite {
            minP = simd_min(minP, p)
            maxP = simd_max(maxP, p)
        }
        let extent = max(maxP.x - minP.x, max(maxP.y - minP.y, maxP.z - minP.z))
        let weldTol = max(1e-5, extent * 1e-4)
        let invTol = 1.0 / Double(weldTol)

        struct QKey: Hashable { let x: Int64; let y: Int64; let z: Int64 }
        var keyMap: [QKey: Int] = [:]
        keyMap.reserveCapacity(input.positions.count)
        var weldSum: [SIMD3<Double>] = []
        var weldCnt: [Int] = []
        var rawToWeld = [Int](repeating: 0, count: input.positions.count)

        for (i, p) in input.positions.enumerated() {
            let safe = (p.x.isFinite && p.y.isFinite && p.z.isFinite) ? p : .zero
            let key = QKey(
                x: Int64((Double(safe.x) * invTol).rounded()),
                y: Int64((Double(safe.y) * invTol).rounded()),
                z: Int64((Double(safe.z) * invTol).rounded())
            )
            let wi: Int
            if let existing = keyMap[key] {
                wi = existing
            } else {
                wi = weldSum.count
                keyMap[key] = wi
                weldSum.append(.zero)
                weldCnt.append(0)
            }
            weldSum[wi] += SIMD3(Double(safe.x), Double(safe.y), Double(safe.z))
            weldCnt[wi] += 1
            rawToWeld[i] = wi
        }

        var weldedVerts = [SIMD3<Float>]()
        weldedVerts.reserveCapacity(weldSum.count)
        for i in weldSum.indices {
            let avg = weldSum[i] / Double(max(1, weldCnt[i]))
            weldedVerts.append(SIMD3(Float(avg.x), Float(avg.y), Float(avg.z)))
        }

        // 2. Gather valid triangles and strip stretched sliver webs & razor-thin underside fins.
        var rawTris: [SIMD3<UInt32>] = []
        var weldTris: [SIMD3<UInt32>] = []
        rawTris.reserveCapacity(triCount)
        weldTris.reserveCapacity(triCount)

        for t in 0..<triCount {
            let r0 = Int(input.indices[t * 3 + 0])
            let r1 = Int(input.indices[t * 3 + 1])
            let r2 = Int(input.indices[t * 3 + 2])
            guard r0 < rawToWeld.count, r1 < rawToWeld.count, r2 < rawToWeld.count else { continue }
            let w0 = UInt32(rawToWeld[r0]), w1 = UInt32(rawToWeld[r1]), w2 = UInt32(rawToWeld[r2])
            guard w0 != w1, w1 != w2, w2 != w0 else { continue }
            rawTris.append(SIMD3(UInt32(r0), UInt32(r1), UInt32(r2)))
            weldTris.append(SIMD3(w0, w1, w2))
        }
        guard weldTris.count >= 120 else { return nil }

        // Estimate median edge length.
        var edgeLens: [Float] = []
        let step = max(1, weldTris.count / 15_000)
        for ti in Swift.stride(from: 0, to: weldTris.count, by: step) {
            let tr = weldTris[ti]
            let a = weldedVerts[Int(tr.x)], b = weldedVerts[Int(tr.y)], c = weldedVerts[Int(tr.z)]
            edgeLens.append(simd_distance(a, b))
            edgeLens.append(simd_distance(b, c))
            edgeLens.append(simd_distance(c, a))
        }
        edgeLens.sort()
        let medEdge = max(1e-4, edgeLens[edgeLens.count / 2])

        @inline(__always)
        func eKey(_ a: UInt32, _ b: UInt32) -> UInt64 {
            let lo = min(a, b), hi = max(a, b)
            return (UInt64(lo) << 32) | UInt64(hi)
        }

        var faceNormals = [SIMD3<Float>](repeating: SIMD3(0, 1, 0), count: weldTris.count)
        var edgeFaces: [UInt64: [Int]] = [:]
        edgeFaces.reserveCapacity(weldTris.count * 2)

        for (fi, tr) in weldTris.enumerated() {
            let a = weldedVerts[Int(tr.x)], b = weldedVerts[Int(tr.y)], c = weldedVerts[Int(tr.z)]
            let cr = simd_cross(b - a, c - a)
            let len = simd_length(cr)
            if len.isFinite && len > 1e-12 { faceNormals[fi] = cr / len }
            edgeFaces[eKey(tr.x, tr.y), default: []].append(fi)
            edgeFaces[eKey(tr.y, tr.z), default: []].append(fi)
            edgeFaces[eKey(tr.z, tr.x), default: []].append(fi)
        }

        var keptRawTris: [SIMD3<UInt32>] = []
        var keptWeldTris: [SIMD3<UInt32>] = []
        keptRawTris.reserveCapacity(rawTris.count)
        keptWeldTris.reserveCapacity(weldTris.count)

        for (fi, tr) in weldTris.enumerated() {
            let a = weldedVerts[Int(tr.x)], b = weldedVerts[Int(tr.y)], c = weldedVerts[Int(tr.z)]
            let e0 = simd_distance(a, b), e1 = simd_distance(b, c), e2 = simd_distance(c, a)
            let maxE = max(e0, max(e1, e2))
            let area2 = simd_length(simd_cross(b - a, c - a))
            let alt = maxE > 1e-9 ? (area2 / maxE) : 0
            let aspect = alt > 1e-9 ? (maxE / alt) : 999.0

            let keys = [eKey(tr.x, tr.y), eKey(tr.y, tr.z), eKey(tr.z, tr.x)]
            var isBoundaryOrFin = false
            let nSelf = faceNormals[fi]
            for k in keys {
                guard let nbrs = edgeFaces[k] else { continue }
                if nbrs.count == 1 || nbrs.count > 2 { isBoundaryOrFin = true; break }
                for nf in nbrs where nf != fi {
                    if simd_dot(nSelf, faceNormals[nf]) < -0.75 { isBoundaryOrFin = true; break }
                }
                if isBoundaryOrFin { break }
            }

            let drop = (maxE > medEdge * 7.5 && aspect > 10.0) || (isBoundaryOrFin && (maxE > medEdge * 4.5 || aspect > 11.0))
            if !drop {
                keptRawTris.append(rawTris[fi])
                keptWeldTris.append(tr)
            }
        }

        if keptWeldTris.count < weldTris.count / 2 {
            keptRawTris = rawTris
            keptWeldTris = weldTris
        }

        // 3. Clamp protruding spike vertices on the welded topology.
        var ringSum = [SIMD3<Float>](repeating: .zero, count: weldedVerts.count)
        var ringCnt = [Int](repeating: 0, count: weldedVerts.count)
        var ringEdgeSum = [Float](repeating: 0, count: weldedVerts.count)
        for tr in keptWeldTris {
            let ia = Int(tr.x), ib = Int(tr.y), ic = Int(tr.z)
            let va = weldedVerts[ia], vb = weldedVerts[ib], vc = weldedVerts[ic]
            let dab = simd_distance(va, vb), dbc = simd_distance(vb, vc), dca = simd_distance(vc, va)
            ringSum[ia] += vb + vc; ringCnt[ia] += 2; ringEdgeSum[ia] += dab + dca
            ringSum[ib] += vc + va; ringCnt[ib] += 2; ringEdgeSum[ib] += dab + dbc
            ringSum[ic] += va + vb; ringCnt[ic] += 2; ringEdgeSum[ic] += dbc + dca
        }
        for i in weldedVerts.indices where ringCnt[i] >= 4 {
            let c = ringSum[i] / Float(ringCnt[i])
            let avgE = ringEdgeSum[i] / Float(ringCnt[i])
            if simd_distance(weldedVerts[i], c) > max(medEdge * 2.2, avgE * 0.85) {
                weldedVerts[i] = c
            }
        }

        // 4. Edge-Preserving Bilateral Normal Filtering on the welded mesh (zero seam cracks!).
        var flatPos = [Float]()
        flatPos.reserveCapacity(weldedVerts.count * 3)
        for v in weldedVerts {
            flatPos.append(v.x); flatPos.append(v.y); flatPos.append(v.z)
        }
        var flatIdx = [UInt32]()
        flatIdx.reserveCapacity(keptWeldTris.count * 3)
        for tr in keptWeldTris {
            flatIdx.append(tr.x); flatIdx.append(tr.y); flatIdx.append(tr.z)
        }
        var denoisedFlat = [Float](repeating: 0, count: flatPos.count)
        flatPos.withUnsafeBufferPointer { pBuf in
            flatIdx.withUnsafeBufferPointer { iBuf in
                denoisedFlat.withUnsafeMutableBufferPointer { oBuf in
                    scan3d_bilateral_denoise(
                        pBuf.baseAddress,
                        weldedVerts.count,
                        iBuf.baseAddress,
                        keptWeldTris.count,
                        Int32(normalIterations),
                        Int32(vertexIterations),
                        sigmaRange,
                        0,
                        oBuf.baseAddress
                    )
                }
            }
        }
        for i in weldedVerts.indices {
            let x = denoisedFlat[i * 3 + 0], y = denoisedFlat[i * 3 + 1], z = denoisedFlat[i * 3 + 2]
            if x.isFinite && y.isFinite && z.isFinite {
                weldedVerts[i] = SIMD3(x, y, z)
            }
        }

        // 5. Seam-Safe 4× Loop Subdivision (when mesh size is reasonable) or smooth non-subdivided output.
        let doSubdivide = subdivide && keptWeldTris.count <= 45_000
        if doSubdivide {
            return buildLoopSubdividedTexturedOutput(
                weldedVerts: weldedVerts,
                keptWeldTris: keptWeldTris,
                keptRawTris: keptRawTris,
                rawUVs: input.uvs
            )
        } else {
            return buildSmoothTexturedOutput(
                weldedVerts: weldedVerts,
                keptWeldTris: keptWeldTris,
                keptRawTris: keptRawTris,
                rawUVs: input.uvs
            )
        }
    }

    private static func buildSmoothTexturedOutput(
        weldedVerts: [SIMD3<Float>],
        keptWeldTris: [SIMD3<UInt32>],
        keptRawTris: [SIMD3<UInt32>],
        rawUVs: [SIMD2<Float>]?
    ) -> PolishedPartData {
        let smoothNormals = computeSmoothWeldedNormals(verts: weldedVerts, tris: keptWeldTris)

        var outPos: [SIMD3<Float>] = []
        var outNorm: [SIMD3<Float>] = []
        var outUVs: [SIMD2<Float>]? = rawUVs != nil ? [] : nil
        var outIdx: [UInt32] = []

        outPos.reserveCapacity(keptRawTris.count * 3)
        outNorm.reserveCapacity(keptRawTris.count * 3)
        outIdx.reserveCapacity(keptRawTris.count * 3)

        for i in keptRawTris.indices {
            let rt = keptRawTris[i]
            let wt = keptWeldTris[i]
            let base = UInt32(outPos.count)

            let rArr = [Int(rt.x), Int(rt.y), Int(rt.z)]
            let wArr = [Int(wt.x), Int(wt.y), Int(wt.z)]
            for k in 0..<3 {
                outPos.append(weldedVerts[wArr[k]])
                outNorm.append(smoothNormals[wArr[k]])
                if let uvs = rawUVs, rArr[k] < uvs.count {
                    outUVs?.append(uvs[rArr[k]])
                } else if rawUVs != nil {
                    outUVs?.append(.zero)
                }
                outIdx.append(base + UInt32(k))
            }
        }

        return PolishedPartData(positions: outPos, normals: outNorm, uvs: outUVs, indices: outIdx)
    }

    private static func buildLoopSubdividedTexturedOutput(
        weldedVerts: [SIMD3<Float>],
        keptWeldTris: [SIMD3<UInt32>],
        keptRawTris: [SIMD3<UInt32>],
        rawUVs: [SIMD2<Float>]?
    ) -> PolishedPartData {
        @inline(__always)
        func eKey(_ a: UInt32, _ b: UInt32) -> UInt64 {
            let lo = min(a, b), hi = max(a, b)
            return (UInt64(lo) << 32) | UInt64(hi)
        }

        // Build Loop edge adjacency (endpoints + up to 2 opposite vertices) on the welded mesh.
        struct EdgeInfo {
            var a: UInt32
            var b: UInt32
            var opp0: Int32 = -1
            var opp1: Int32 = -1
            var count: Int = 0
        }
        var edges: [UInt64: EdgeInfo] = [:]
        edges.reserveCapacity(keptWeldTris.count * 2)

        func addEdge(_ u: UInt32, _ v: UInt32, opp: UInt32) {
            let k = eKey(u, v)
            if var info = edges[k] {
                if info.count == 1 { info.opp1 = Int32(opp) }
                info.count += 1
                edges[k] = info
            } else {
                edges[k] = EdgeInfo(a: min(u, v), b: max(u, v), opp0: Int32(opp), opp1: -1, count: 1)
            }
        }

        for tr in keptWeldTris {
            addEdge(tr.x, tr.y, opp: tr.z)
            addEdge(tr.y, tr.z, opp: tr.x)
            addEdge(tr.z, tr.x, opp: tr.y)
        }

        // Vertex 1-ring neighbors & boundary neighbors on welded mesh for exact Loop vertex rules.
        var nbrs = [[UInt32]](repeating: [], count: weldedVerts.count)
        var boundaryNbrs = [[UInt32]](repeating: [], count: weldedVerts.count)
        for (_, info) in edges {
            let ia = Int(info.a), ib = Int(info.b)
            nbrs[ia].append(info.b)
            nbrs[ib].append(info.a)
            if info.count == 1 {
                boundaryNbrs[ia].append(info.b)
                boundaryNbrs[ib].append(info.a)
            }
        }

        // Compute new Loop positions for original welded vertices.
        var subWeldedVerts = [SIMD3<Float>](repeating: .zero, count: weldedVerts.count)
        for i in weldedVerts.indices {
            if !boundaryNbrs[i].isEmpty {
                if boundaryNbrs[i].count == 2 {
                    let p0 = weldedVerts[Int(boundaryNbrs[i][0])]
                    let p1 = weldedVerts[Int(boundaryNbrs[i][1])]
                    subWeldedVerts[i] = weldedVerts[i] * 0.75 + (p0 + p1) * 0.125
                } else {
                    subWeldedVerts[i] = weldedVerts[i]
                }
            } else {
                let k = nbrs[i].count
                if k == 0 {
                    subWeldedVerts[i] = weldedVerts[i]
                } else {
                    let beta: Float = (k == 3) ? (3.0 / 16.0) : (3.0 / (8.0 * Float(k)))
                    var sum = SIMD3<Float>.zero
                    for nb in nbrs[i] { sum += weldedVerts[Int(nb)] }
                    subWeldedVerts[i] = weldedVerts[i] * (1.0 - Float(k) * beta) + sum * beta
                }
            }
        }

        // Compute new Loop midpoint positions for every welded edge.
        var edgeMidIdx: [UInt64: Int] = [:]
        edgeMidIdx.reserveCapacity(edges.count)
        for (k, info) in edges {
            let va = weldedVerts[Int(info.a)]
            let vb = weldedVerts[Int(info.b)]
            let mid: SIMD3<Float>
            if info.count == 2, info.opp0 >= 0, info.opp1 >= 0 {
                let vc = weldedVerts[Int(info.opp0)]
                let vd = weldedVerts[Int(info.opp1)]
                mid = (va + vb) * 0.375 + (vc + vd) * 0.125
            } else {
                mid = (va + vb) * 0.5
            }
            edgeMidIdx[k] = subWeldedVerts.count
            subWeldedVerts.append(mid)
        }

        // Build subdivided welded triangles first so we compute smooth welded vertex normals!
        var subWeldTris: [SIMD3<UInt32>] = []
        subWeldTris.reserveCapacity(keptWeldTris.count * 4)
        for tr in keptWeldTris {
            let a = tr.x, b = tr.y, c = tr.z
            let mab = UInt32(edgeMidIdx[eKey(a, b)]!)
            let mbc = UInt32(edgeMidIdx[eKey(b, c)]!)
            let mca = UInt32(edgeMidIdx[eKey(c, a)]!)
            subWeldTris.append(SIMD3(a, mab, mca))
            subWeldTris.append(SIMD3(mab, b, mbc))
            subWeldTris.append(SIMD3(mca, mbc, c))
            subWeldTris.append(SIMD3(mab, mbc, mca))
        }
        let subNormals = computeSmoothWeldedNormals(verts: subWeldedVerts, tris: subWeldTris)

        // Emit seam-safe textured output (shared welded positions/normals + per-triangle interpolated UVs).
        let hasUVs = rawUVs != nil
        var outPos: [SIMD3<Float>] = []
        var outNorm: [SIMD3<Float>] = []
        var outUVs: [SIMD2<Float>]? = hasUVs ? [] : nil
        var outIdx: [UInt32] = []
        outPos.reserveCapacity(keptRawTris.count * 6)
        outNorm.reserveCapacity(keptRawTris.count * 6)
        outIdx.reserveCapacity(keptRawTris.count * 12)

        for i in keptRawTris.indices {
            let rt = keptRawTris[i]
            let wt = keptWeldTris[i]
            let wa = Int(wt.x), wb = Int(wt.y), wc = Int(wt.z)
            let mab = edgeMidIdx[eKey(wt.x, wt.y)]!
            let mbc = edgeMidIdx[eKey(wt.y, wt.z)]!
            let mca = edgeMidIdx[eKey(wt.z, wt.x)]!

            let base = UInt32(outPos.count)
            // 6 vertices per original triangle: 0=a, 1=b, 2=c, 3=mab, 4=mbc, 5=mca
            let w6 = [wa, wb, wc, mab, mbc, mca]
            for wi in w6 {
                outPos.append(subWeldedVerts[wi])
                outNorm.append(subNormals[wi])
            }
            if let uvs = rawUVs {
                let u0 = Int(rt.x) < uvs.count ? uvs[Int(rt.x)] : .zero
                let u1 = Int(rt.y) < uvs.count ? uvs[Int(rt.y)] : .zero
                let u2 = Int(rt.z) < uvs.count ? uvs[Int(rt.z)] : .zero
                outUVs?.append(u0)
                outUVs?.append(u1)
                outUVs?.append(u2)
                outUVs?.append((u0 + u1) * 0.5)
                outUVs?.append((u1 + u2) * 0.5)
                outUVs?.append((u2 + u0) * 0.5)
            }

            // 4 sub-triangles sharing those 6 local vertices!
            outIdx.append(contentsOf: [
                base + 0, base + 3, base + 5,
                base + 3, base + 1, base + 4,
                base + 5, base + 4, base + 2,
                base + 3, base + 4, base + 5,
            ])
        }

        return PolishedPartData(positions: outPos, normals: outNorm, uvs: outUVs, indices: outIdx)
    }

    private static func computeSmoothWeldedNormals(
        verts: [SIMD3<Float>],
        tris: [SIMD3<UInt32>]
    ) -> [SIMD3<Float>] {
        var acc = [SIMD3<Float>](repeating: .zero, count: verts.count)
        for tr in tris {
            let a = Int(tr.x), b = Int(tr.y), c = Int(tr.z)
            let cr = simd_cross(verts[b] - verts[a], verts[c] - verts[a])
            if cr.x.isFinite && cr.y.isFinite && cr.z.isFinite {
                acc[a] += cr
                acc[b] += cr
                acc[c] += cr
            }
        }
        return acc.map { n in
            let len = simd_length(n)
            return (len.isFinite && len > 1e-12) ? (n / len) : SIMD3(0, 1, 0)
        }
    }

    /// Clones a loaded RealityKit `Entity` and replaces its `ModelComponent` meshes with de-spiked,
    /// bilateral-smoothed, 4× Loop-subdivided geometry while keeping every original PBR texture material!
    @MainActor
    static func makePolishedClone(of sourceEntity: Entity) async -> Entity {
        let clone = sourceEntity.clone(recursive: true)
        var modelEntities: [ModelEntity] = []

        func collect(_ entity: Entity) {
            if let model = entity as? ModelEntity, model.model != nil {
                modelEntities.append(model)
            }
            for child in entity.children {
                collect(child)
            }
        }
        collect(clone)

        for modelEntity in modelEntities {
            guard var modelComp = modelEntity.model else { continue }
            let contents = modelComp.mesh.contents

            // Extract raw parts on MainActor, run heavy C++17 bilateral + Loop polish off MainActor.
            struct PartSpec: Sendable {
                let modelIndex: Int
                let partID: String
                let materialIndex: Int
                let raw: RawPartData
            }
            var specs: [PartSpec] = []
            let models = Array(contents.models)
            for (mi, meshModel) in models.enumerated() {
                for part in meshModel.parts {
                    guard let indices = part.triangleIndices?.elements else { continue }
                    let positions = part.positions.elements
                    let uvs = part.textureCoordinates?.elements
                    specs.append(PartSpec(
                        modelIndex: mi,
                        partID: part.id,
                        materialIndex: part.materialIndex,
                        raw: RawPartData(positions: positions, uvs: uvs, indices: indices)
                    ))
                }
            }
            guard !specs.isEmpty else { continue }

            let polishedList: [(PartSpec, PolishedPartData?)] = await Task.detached(priority: .userInitiated) {
                specs.map { ($0, Self.polishPart($0.raw, subdivide: true)) }
            }.value

            var didModifyAny = false
            var newModels = models
            for (spec, polished) in polishedList {
                guard let polished else { continue }
                var newPart = MeshResource.Part(id: spec.partID, materialIndex: spec.materialIndex)
                newPart.positions = MeshBuffer(polished.positions)
                newPart.normals = MeshBuffer(polished.normals)
                newPart.triangleIndices = MeshBuffer(polished.indices)
                if let uvs = polished.uvs {
                    newPart.textureCoordinates = MeshBuffer(uvs)
                }
                newModels[spec.modelIndex].parts.update(newPart)
                didModifyAny = true
            }

            if didModifyAny {
                var newContents = contents
                newContents.models = MeshModelCollection(newModels)
                if let newMesh = try? MeshResource.generate(from: newContents) {
                    modelComp.mesh = newMesh
                    modelEntity.model = modelComp
                }
            }
        }

        return clone
    }
}
