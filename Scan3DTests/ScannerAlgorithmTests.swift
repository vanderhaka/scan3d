import CoreGraphics
import Foundation
import simd
import Testing
@testable import Scan3D

struct ScannerAlgorithmTests {
    // MARK: - 1. Edge-Preserving Bilateral Normal Filtering

    @Test func bilateralDenoiseFlattensNoiseWhilePreservingSharpCorners() {
        // Subdivided 10×10 flat sheet in XY with high-frequency ±0.35 mm Z chatter.
        let n = 10
        var verts: [SIMD3<Float>] = []
        for iy in 0...n {
            for ix in 0...n {
                let isBorder = (ix == 0 || ix == n || iy == 0 || iy == n)
                let chatter: Float = isBorder ? 0 : (((ix + iy) % 2 == 0) ? 0.35 : -0.35)
                verts.append(SIMD3(Float(ix) * 4.0, Float(iy) * 4.0, 10.0 + chatter))
            }
        }
        var tris: [SIMD3<UInt32>] = []
        let stride = n + 1
        for iy in 0..<n {
            for ix in 0..<n {
                let a = UInt32(iy * stride + ix)
                let b = a + 1
                let c = a + UInt32(stride)
                let d = c + 1
                tris.append(SIMD3(a, b, d))
                tris.append(SIMD3(a, d, c))
            }
        }

        let noisy = PrintMesh(vertices: verts, triangles: tris, isZUp: true)
        let beforeSpread = noisy.boundingBox.max.z - noisy.boundingBox.min.z
        let denoised = noisy.bilateralDenoised(normalIterations: 8, vertexIterations: 8, sigmaRange: 0.35, lockFlatBaseZ: false)
        let afterSpread = denoised.boundingBox.max.z - denoised.boundingBox.min.z

        #expect(beforeSpread > 0.65)
        #expect(afterSpread < beforeSpread * 0.45)

        // Sharp 90° cube corners must remain intact (no rounding/shrinkage!).
        let cubeVerts: [SIMD3<Float>] = [
            SIMD3(-15, -15, 0), SIMD3(15, -15, 0), SIMD3(15, 15, 0), SIMD3(-15, 15, 0),
            SIMD3(-15, -15, 30), SIMD3(15, -15, 30), SIMD3(15, 15, 30), SIMD3(-15, 15, 30),
        ]
        let cubeTris: [SIMD3<UInt32>] = [
            SIMD3(0, 2, 1), SIMD3(0, 3, 2),
            SIMD3(4, 5, 6), SIMD3(4, 6, 7),
            SIMD3(0, 1, 5), SIMD3(0, 5, 4),
            SIMD3(2, 3, 7), SIMD3(2, 7, 6),
            SIMD3(1, 2, 6), SIMD3(1, 6, 5),
            SIMD3(3, 0, 4), SIMD3(3, 4, 7),
        ]
        let cube = PrintMesh(vertices: cubeVerts, triangles: cubeTris, isZUp: true)
        let sharp = cube.bilateralDenoised(normalIterations: 8, vertexIterations: 8, sigmaRange: 0.25)
        #expect(abs(sharp.dimensionsMM.x - 30.0) < 0.2)
        #expect(abs(sharp.dimensionsMM.y - 30.0) < 0.2)
        #expect(abs(sharp.dimensionsMM.z - 30.0) < 0.2)
    }

    // MARK: - 2. Volumetric C++17 TSDF LiDAR Depth Fusion

    @Test func tsdfFusionReconstructsAccurateSphereFromMultiViewDepth() throws {
        let volume = try #require(TSDFVolumeEngine(
            centerMeters: .zero,
            halfExtentMeters: 0.16,
            gridResolution: 64
        ))

        let w = 96
        let h = 72
        let fx: Float = 85.0
        let fy: Float = 85.0
        let cx: Float = Float(w) * 0.5
        let cy: Float = Float(h) * 0.5
        let sphereRadius: Float = 0.10 // 200 mm diameter sphere at origin

        // Orbit synthetic ARKit depth cameras around equator + upper/lower rings so all 3 axes get multi-view coverage.
        var cameraPositions: [SIMD3<Float>] = []
        for i in 0..<12 {
            let a = Float(i) * (2.0 * .pi / 12.0)
            cameraPositions.append(SIMD3(cos(a) * 0.55, 0.05, sin(a) * 0.55))
        }
        for i in 0..<4 {
            let a = Float(i) * (2.0 * .pi / 4.0)
            cameraPositions.append(SIMD3(cos(a) * 0.25,  0.50, sin(a) * 0.25))
            cameraPositions.append(SIMD3(cos(a) * 0.25, -0.50, sin(a) * 0.25))
        }

        var depth = [Float](repeating: 0, count: w * h)
        let conf = [UInt8](repeating: 2, count: w * h) // high confidence

        for camPos in cameraPositions {
            // Build ARKit camera-to-world matrix (+X right, +Y up, -Z forward toward origin).
            let forward = simd_normalize(-camPos)
            let worldUp = abs(forward.y) > 0.95 ? SIMD3<Float>(0, 0, 1) : SIMD3<Float>(0, 1, 0)
            let right = simd_normalize(simd_cross(forward, worldUp))
            let up = simd_cross(right, forward)
            let camToWorld = simd_float4x4(
                SIMD4(right, 0),
                SIMD4(up, 0),
                SIMD4(-forward, 0),
                SIMD4(camPos, 1)
            )
            let worldToCam = simd_inverse(camToWorld)

            // Raycast exact sphere depth in ARKit camera coordinates.
            for py in 0..<h {
                for px in 0..<w {
                    let rx = (Float(px) - cx) / fx
                    let ry = -(Float(py) - cy) / fy
                    let rayCam = simd_normalize(SIMD3<Float>(rx, ry, -1.0))
                    let rayWorld = simd_normalize(
                        right * rayCam.x + up * rayCam.y - forward * rayCam.z
                    )
                    // Ray-sphere intersection for sphere centered at origin:
                    let b = simd_dot(camPos, rayWorld)
                    let c = simd_dot(camPos, camPos) - sphereRadius * sphereRadius
                    let disc = b * b - c
                    if disc >= 0 {
                        let tHit = -b - sqrt(disc)
                        if tHit > 0.15 {
                            let hitWorld = camPos + rayWorld * tHit
                            let hitCam = simd_mul(worldToCam, SIMD4(hitWorld, 1.0))
                            depth[py * w + px] = -hitCam.z
                        } else {
                            depth[py * w + px] = 2.0
                        }
                    } else {
                        depth[py * w + px] = 2.0 // empty background
                    }
                }
            }

            depth.withUnsafeBufferPointer { dPtr in
                conf.withUnsafeBufferPointer { cPtr in
                    volume.integrate(
                        depthMeters: dPtr.baseAddress!,
                        confidenceMap: cPtr.baseAddress,
                        width: w,
                        height: h,
                        worldToCamera: worldToCam,
                        fx: fx,
                        fy: fy,
                        cx: cx,
                        cy: cy,
                        acceptMediumConfidence: false
                    )
                }
            }
        }

        #expect(volume.integratedFrameCount == cameraPositions.count)
        let extracted = try #require(volume.extractMeshMeters(minWeight: 1.5))
        #expect(extracted.triangles.count > 400)

        let meshMM = PrintMesh(
            vertices: extracted.vertices.map { $0 * 1000.0 },
            triangles: extracted.triangles,
            isZUp: false
        )
        let dims = meshMM.dimensionsMM
        // Reconstructed diameter should match 200 mm closely across all 3 axes!
        #expect(abs(dims.x - 200.0) < 15.0)
        #expect(abs(dims.y - 200.0) < 15.0)
        #expect(abs(dims.z - 200.0) < 15.0)
    }

    // MARK: - 3. Smart Frame Curator (Laplacian Sharpness + Pose Deduplication)

    @Test func frameCuratorDistinguishesSharpFromBlurryAndPrunesDuplicates() throws {
        func makeCheckerImage(blurPasses: Int) throws -> CGImage {
            let size = 128
            var pixels = [UInt8](repeating: 0, count: size * size)
            for y in 0..<size {
                for x in 0..<size {
                    let isWhite = ((x / 8) + (y / 8)) % 2 == 0
                    pixels[y * size + x] = isWhite ? 220 : 35
                }
            }
            for _ in 0..<blurPasses {
                var next = pixels
                for y in 1..<(size - 1) {
                    for x in 1..<(size - 1) {
                        var sum = 0
                        for dy in -1...1 {
                            for dx in -1...1 {
                                sum += Int(pixels[(y + dy) * size + (x + dx)])
                            }
                        }
                        next[y * size + x] = UInt8(sum / 9)
                    }
                }
                pixels = next
            }
            let provider = try #require(CGDataProvider(data: Data(pixels) as CFData))
            return try #require(CGImage(
                width: size,
                height: size,
                bitsPerComponent: 8,
                bitsPerPixel: 8,
                bytesPerRow: size,
                space: CGColorSpaceCreateDeviceGray(),
                bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.none.rawValue),
                provider: provider,
                decode: nil,
                shouldInterpolate: false,
                intent: .defaultIntent
            ))
        }

        let sharpImg = try makeCheckerImage(blurPasses: 0)
        let blurryImg = try makeCheckerImage(blurPasses: 8)
        let sharpScore = FrameCurator.scoreImage(sharpImg)
        let blurryScore = FrameCurator.scoreImage(blurryImg)

        #expect(sharpScore.sharpness > blurryScore.sharpness * 3.0)
        #expect(sharpScore.exposure > 0.9)

        // Build 30 candidates: 24 spaced every 15°, 3 blurry outliers, and 3 near-duplicate (<1°) shots.
        var candidates: [FrameCurator.FrameCandidate] = []
        for i in 0..<24 {
            let a = Float(i) * (2.0 * .pi / 24.0)
            candidates.append(.init(
                id: i,
                stem: "IMG_\(i)",
                sharpness: 500.0,
                exposureScore: 1.0,
                viewDirection: SIMD3(cos(a), 0, sin(a)),
                scanPassID: 0
            ))
        }
        // 3 blurry outliers (IDs 24, 25, 26)
        for i in 24..<27 {
            let a = Float(i) * 0.4 + 0.1
            candidates.append(.init(
                id: i,
                stem: "IMG_\(i)",
                sharpness: 40.0,
                exposureScore: 0.7,
                viewDirection: SIMD3(cos(a), 0.3, sin(a)),
                scanPassID: 0
            ))
        }
        // 3 near-duplicate frames at angle 0°, 15°, 30° — one SHARPER than ID 0 (ID 27) and two blurrier (28, 29)!
        candidates.append(.init(id: 27, stem: "IMG_27", sharpness: 900.0, exposureScore: 1.0, viewDirection: SIMD3(1, 0, 0.01), scanPassID: 0))
        candidates.append(.init(id: 28, stem: "IMG_28", sharpness: 350.0, exposureScore: 1.0, viewDirection: SIMD3(cos(Float(15) * .pi / 180), 0, sin(Float(15) * .pi / 180)), scanPassID: 0))
        candidates.append(.init(id: 29, stem: "IMG_29", sharpness: 350.0, exposureScore: 1.0, viewDirection: SIMD3(cos(Float(30) * .pi / 180), 0, sin(Float(30) * .pi / 180)), scanPassID: 0))

        let decision = FrameCurator.selectBestFrames(from: candidates, minAngleDegrees: 3.5, minimumProtectedCount: 20)
        #expect(decision.droppedBlurryCount == 3)
        #expect(decision.droppedRedundantCount == 3)
        // Sharper duplicate ID 27 must beat ID 0, while ID 1 & ID 2 beat blurrier duplicates 28 & 29!
        #expect(decision.keptIDs.contains(27))
        #expect(!decision.keptIDs.contains(0))
        #expect(decision.keptIDs.contains(1))
        #expect(!decision.keptIDs.contains(28))
    }

    // MARK: - 4. 6-DOF IMU Stability + 36-Sector Angular Capture Engine

    @Test func captureMotionEngineEnforcesStabilityAndFastUncoveredTriggers() {
        var engine = CaptureMotionEngine()
        let config = CaptureMotionEngine.TriggerConfig.forDetail(.standard)

        // Start at heading 0°, steady, take initial shot at t = 0.
        let q0 = simd_quatd(angle: 0, axis: SIMD3(0, 0, 1))
        engine.update(with: .init(attitude: q0, angularSpeedRadPerSec: 0.1, linearAccelG: 0.02, timestamp: 0.0))
        engine.markShotCaptured(at: 0.0)
        #expect(engine.coveredSectorCount == 1)

        // Rotate 12° into an UNCOVERED sector, but swinging fast (1.8 rad/s) -> stability gate MUST block!
        let q12 = simd_quatd(angle: 12.0 * .pi / 180.0, axis: SIMD3(0, 0, 1))
        for k in 1...6 {
            engine.update(with: .init(attitude: q12, angularSpeedRadPerSec: 1.8, linearAccelG: 0.05, timestamp: 0.1 * Double(k)))
        }
        #expect(!engine.isSteady(config: config))
        #expect(!engine.shouldTriggerShot(at: 0.6, config: config))

        // Settle down (steady!) at the uncovered 12° sector -> fires fast (~0.35 s after settling)!
        for k in 1...10 {
            engine.update(with: .init(attitude: q12, angularSpeedRadPerSec: 0.05, linearAccelG: 0.01, timestamp: 0.6 + 0.03 * Double(k)))
        }
        #expect(engine.isSteady(config: config))
        #expect(engine.shouldTriggerShot(at: 0.9, config: config))
        engine.markShotCaptured(at: 0.9)
        #expect(engine.coveredSectorCount == 2)

        // Move back slightly to already-covered 0° sector 0.4 s later -> MUST suppress duplicate shot!
        engine.update(with: .init(attitude: q0, angularSpeedRadPerSec: 0.05, linearAccelG: 0.01, timestamp: 1.3))
        #expect(!engine.shouldTriggerShot(at: 1.3, config: config))

        // Sweep all 36 sectors and verify 100% coverage tracking!
        for s in 0..<CaptureMotionEngine.sectorCount {
            let angle = (Double(s) + 0.5) * (2.0 * .pi / Double(CaptureMotionEngine.sectorCount))
            let q = simd_quatd(angle: angle, axis: SIMD3(0, 0, 1))
            engine.update(with: .init(attitude: q, angularSpeedRadPerSec: 0.05, linearAccelG: 0.01, timestamp: 2.0 + Double(s)))
            engine.markShotCaptured(at: 2.0 + Double(s))
        }
        #expect(engine.coveredSectorCount == CaptureMotionEngine.sectorCount)
        #expect(abs(engine.coverageFraction - 1.0) < 1e-6)
    }

    // MARK: - 5. De-Spike & UV-Preserving Textured Mesh Polisher

    @Test func despikeAndTexturedPolisherRemoveStretchedFinsAndSubdivideWithUVs() throws {
        // Build a 10×10 dense grid (200 triangles) + a stretched sliver fin & spike sticking out 35 mm.
        let n = 10
        var verts: [SIMD3<Float>] = []
        var uvs: [SIMD2<Float>] = []
        for iy in 0...n {
            for ix in 0...n {
                let jitter: Float = (ix > 0 && ix < n && iy > 0 && iy < n) ? (((ix + iy) % 2 == 0) ? 0.35 : -0.35) : 0
                verts.append(SIMD3(Float(ix) * 2.0, Float(iy) * 2.0, jitter))
                uvs.append(SIMD2(Float(ix) / Float(n), Float(iy) / Float(n)))
            }
        }
        var tris: [SIMD3<UInt32>] = []
        let stride = n + 1
        for iy in 0..<n {
            for ix in 0..<n {
                let a = UInt32(iy * stride + ix), b = a + 1, c = a + UInt32(stride), d = c + 1
                tris.append(SIMD3(a, b, d))
                tris.append(SIMD3(a, d, c))
            }
        }
        // Attach a long ugly stretched boundary fin sticking 35 mm off the edge!
        let finTip = UInt32(verts.count)
        verts.append(SIMD3(10.0, -35.0, -5.0))
        uvs.append(SIMD2(0.5, 0.0))
        tris.append(SIMD3(4, 5, finTip))

        let rawMesh = PrintMesh(vertices: verts, triangles: tris, isZUp: true)
        let despiked = rawMesh.removingSpikesAndThinFins()
        #expect(despiked.triangles.count == 200) // stretched boundary fin stripped cleanly!
        #expect(despiked.boundingBox.min.y > -1.0)

        // Also test UV-preserving TexturedMeshPolisher: strips fin, bilateral smooths, and 4× Loop subdivides!
        var flatIdx: [UInt32] = []
        for tr in tris { flatIdx.append(tr.x); flatIdx.append(tr.y); flatIdx.append(tr.z) }
        let polished = try #require(TexturedMeshPolisher.polishPart(
            .init(positions: verts, uvs: uvs, indices: flatIdx),
            subdivide: true
        ))
        #expect(polished.indices.count == 200 * 4 * 3) // 200 kept tris × 4 Loop sub-tris × 3 indices!
        let polishedUVs = try #require(polished.uvs)
        #expect(polishedUVs.count == polished.positions.count)
        #expect(polishedUVs.allSatisfy { $0.x >= -0.01 && $0.x <= 1.01 && $0.y >= -0.01 && $0.y <= 1.01 })
    }
}
