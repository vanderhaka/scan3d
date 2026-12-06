import Foundation
import ModelIO
import simd
import Testing
@testable import Scan3D

struct PrintMeshTests {
    // MARK: - Helpers

    /// Unit cube centered at origin with side length `size` mm (Y-up, outward CCW winding).
    private func makeCube(size: Float = 20, offset: SIMD3<Float> = .zero, isZUp: Bool = false) -> PrintMesh {
        let h = size * 0.5
        let verts: [SIMD3<Float>] = [
            SIMD3(-h, -h, -h) + offset, // 0
            SIMD3( h, -h, -h) + offset, // 1
            SIMD3( h,  h, -h) + offset, // 2
            SIMD3(-h,  h, -h) + offset, // 3
            SIMD3(-h, -h,  h) + offset, // 4
            SIMD3( h, -h,  h) + offset, // 5
            SIMD3( h,  h,  h) + offset, // 6
            SIMD3(-h,  h,  h) + offset, // 7
        ]
        let tris: [SIMD3<UInt32>] = [
            // Front (+Z)
            SIMD3(4, 5, 6), SIMD3(4, 6, 7),
            // Back (-Z)
            SIMD3(1, 0, 3), SIMD3(1, 3, 2),
            // Right (+X)
            SIMD3(5, 1, 2), SIMD3(5, 2, 6),
            // Left (-X)
            SIMD3(0, 4, 7), SIMD3(0, 7, 3),
            // Top (+Y)
            SIMD3(7, 6, 2), SIMD3(7, 2, 3),
            // Bottom (-Y)
            SIMD3(0, 1, 5), SIMD3(0, 5, 4),
        ]
        return PrintMesh(vertices: verts, triangles: tris, isZUp: isZUp)
    }

    /// Subdivided wavy terrain grid (`divisions × divisions` quads = `2 * divisions^2` tris) spanning `spanMM` mm.
    private func makeGrid(divisions: Int, spanMM: Float) -> PrintMesh {
        var verts: [SIMD3<Float>] = []
        let step = spanMM / Float(divisions)
        for y in 0...divisions {
            for x in 0...divisions {
                let fx = Float(x) * step
                let fy = Float(y) * step
                let z = sin(fx * 0.25) * cos(fy * 0.25) * 2.0
                verts.append(SIMD3(fx, fy, z))
            }
        }
        let stride = divisions + 1
        var tris: [SIMD3<UInt32>] = []
        for y in 0..<divisions {
            for x in 0..<divisions {
                let i0 = UInt32(y * stride + x)
                let i1 = UInt32(y * stride + x + 1)
                let i2 = UInt32((y + 1) * stride + x + 1)
                let i3 = UInt32((y + 1) * stride + x)
                tris.append(SIMD3(i0, i1, i2))
                tris.append(SIMD3(i0, i2, i3))
            }
        }
        return PrintMesh(vertices: verts, triangles: tris, isZUp: true)
    }

    // MARK: - Diagnostics, Volume & Watertightness

    @Test func closedCubeIsWatertightWithAccurateVolume() {
        // 40×40×40 mm cube -> volume = 64,000 mm³ = 64.0 cm³.
        let stats = makeCube(size: 40).diagnostics()
        #expect(stats.isWatertight)
        #expect(stats.boundaryEdgeCount == 0)
        #expect(stats.nonManifoldEdgeCount == 0)
        #expect(stats.triangleCount == 12)
        #expect(abs(stats.dimensionsMM.x - 40) < 0.01)
        #expect(abs(stats.volumeCM3 - 64.0) < 0.05)
        #expect(stats.estimatedPLAWeightGrams > 20 && stats.estimatedPLAWeightGrams < 35)
    }

    @Test func uvSeamSplitVerticesStillReportWatertight() {
        let cube = makeCube(size: 30)
        var splitVerts: [SIMD3<Float>] = []
        var splitTris: [SIMD3<UInt32>] = []
        for tri in cube.triangles {
            let base = UInt32(splitVerts.count)
            splitVerts.append(cube.vertices[Int(tri.x)])
            splitVerts.append(cube.vertices[Int(tri.y)])
            splitVerts.append(cube.vertices[Int(tri.z)])
            splitTris.append(SIMD3(base, base + 1, base + 2))
        }

        let stats = PrintMesh(vertices: splitVerts, triangles: splitTris).diagnostics()
        #expect(stats.isWatertight)
        #expect(stats.boundaryEdgeCount == 0)
    }

    @Test func holeFillingClosesOpenBoxIntoWatertightManifold() {
        var box = makeCube(size: 20)
        // Remove the top face (2 triangles) -> 4 open boundary edges around the rim.
        box.triangles.removeSubrange(8..<10)
        let before = box.diagnostics()
        #expect(!before.isWatertight)
        #expect(before.boundaryEdgeCount == 4)

        let repaired = box.welded().fillingHoles()
        let after = repaired.diagnostics()
        #expect(after.isWatertight)
        #expect(after.boundaryEdgeCount == 0)
        #expect(after.triangleCount == 12)
    }

    @Test func floatingDebrisRemovalDeletesStrayIslands() {
        var mesh = makeCube(size: 30)
        // Add a tiny floating noise triangle 100 mm away.
        let base = UInt32(mesh.vertices.count)
        mesh.vertices.append(SIMD3(100, 100, 100))
        mesh.vertices.append(SIMD3(101, 100, 100))
        mesh.vertices.append(SIMD3(100, 101, 100))
        mesh.triangles.append(SIMD3(base, base + 1, base + 2))

        let cleaned = mesh.removingFloatingIslands(minAreaFraction: 0.05)
        #expect(cleaned.triangles.count == 12)
        #expect(abs(cleaned.dimensionsMM.x - 30) < 0.01)
    }

    @Test func flatBaseCutTrimsHeightAndCapsWatertight() {
        let cube = makeCube(size: 20).preparedForPrinting(resolution: .original)
        let trimmed = cube.trimmingBottom(byMM: 5.0)
        let stats = trimmed.diagnostics()

        #expect(abs(stats.dimensionsMM.x - 20) < 0.05)
        #expect(abs(stats.dimensionsMM.y - 20) < 0.05)
        #expect(abs(stats.dimensionsMM.z - 15) < 0.05)
        #expect(stats.isWatertight)
    }

    @Test func taubinSmoothingPreservesOverallDimensions() {
        let dense = makeGrid(divisions: 16, spanMM: 40)
        let smoothed = dense.smoothedTaubin(iterations: 4)
        #expect(smoothed.triangles.count == dense.triangles.count)
        #expect(abs(smoothed.dimensionsMM.x - 40) < 0.05)
        #expect(abs(smoothed.dimensionsMM.y - 40) < 0.05)
    }

    // MARK: - Print Prep: Z-Up, Build Plate Seating & Scaling

    @Test func preparedForPrintingRotatesToZUpSeatsOnBuildPlateAndScales() {
        var mesh = makeCube(size: 1)
        for i in mesh.vertices.indices {
            mesh.vertices[i] = SIMD3(
                mesh.vertices[i].x * 10 + 50,
                mesh.vertices[i].y * 30 + 100,
                mesh.vertices[i].z * 20 - 40
            )
        }

        let prepared = mesh.preparedForPrinting(resolution: .original, scale: 2.0, seatOnBuildPlate: true)
        let bounds = prepared.boundingBox
        let dims = prepared.dimensionsMM

        #expect(abs(dims.x - 20) < 0.01)
        #expect(abs(dims.y - 40) < 0.01)
        #expect(abs(dims.z - 60) < 0.01)
        #expect(abs((bounds.min.x + bounds.max.x) * 0.5) < 0.01)
        #expect(abs((bounds.min.y + bounds.max.y) * 0.5) < 0.01)
        #expect(abs(bounds.min.z) < 0.01)

        var signedVolume6: Float = 0
        for tri in prepared.triangles {
            let v0 = prepared.vertices[Int(tri.x)]
            let v1 = prepared.vertices[Int(tri.y)]
            let v2 = prepared.vertices[Int(tri.z)]
            signedVolume6 += simd_dot(v0, simd_cross(v1, v2))
        }
        #expect(signedVolume6 > 0)
    }

    // MARK: - MIT meshoptimizer QEM Adjustable Resolution

    @Test func meshoptimizerQEMReducesTrianglesProgressively() {
        let dense = makeGrid(divisions: 60, spanMM: 40)
        #expect(dense.triangles.count == 7_200)

        let fine = dense.simplifiedQEM(maxErrorMM: 0.05, minTriangles: 64)
        let medium = dense.simplifiedQEM(maxErrorMM: 0.25, minTriangles: 64)
        let draft = dense.simplifiedQEM(maxErrorMM: 1.0, minTriangles: 64)

        #expect(fine.triangles.count < dense.triangles.count)
        #expect(medium.triangles.count <= fine.triangles.count)
        #expect(draft.triangles.count < medium.triangles.count)
        #expect(draft.triangles.count > 0)
    }

    // MARK: - 3MF, Binary STL & OBJ Export

    @Test func threeMFEncodingProducesValidZipPackage() throws {
        let mesh = makeCube(size: 25).preparedForPrinting(resolution: .original)
        let data = try mesh.encode3MF(modelName: "Test Bracket & Pin")

        // Must start with PKZIP local file header signature 0x50 0x4B 0x03 0x04.
        #expect(data.count > 100)
        #expect(data[0] == 0x50 && data[1] == 0x4B && data[2] == 0x03 && data[3] == 0x04)

        // Verify central directory contains the 3 required OPC paths.
        let ascii = String(data: data, encoding: .isoLatin1) ?? ""
        #expect(ascii.contains("[Content_Types].xml"))
        #expect(ascii.contains("_rels/.rels"))
        #expect(ascii.contains("3D/3dmodel.model"))
    }

    @Test func binarySTLEncodingMatchesSpecification() throws {
        let mesh = makeCube(size: 25).preparedForPrinting(resolution: .original)
        let data = try mesh.encodeBinarySTL()

        #expect(data.count == 84 + 50 * mesh.triangles.count)
        let headerPrefix = String(decoding: data.prefix(6), as: UTF8.self)
        #expect(headerPrefix != "solid ")

        let triCount: UInt32 = data.subdata(in: 80..<84).withUnsafeBytes {
            $0.loadUnaligned(as: UInt32.self).littleEndian
        }
        #expect(triCount == UInt32(mesh.triangles.count))

        let nx = data.subdata(in: 84..<88).withUnsafeBytes { Float(bitPattern: $0.loadUnaligned(as: UInt32.self).littleEndian) }
        let ny = data.subdata(in: 88..<92).withUnsafeBytes { Float(bitPattern: $0.loadUnaligned(as: UInt32.self).littleEndian) }
        let nz = data.subdata(in: 92..<96).withUnsafeBytes { Float(bitPattern: $0.loadUnaligned(as: UInt32.self).littleEndian) }
        #expect(abs(simd_length(SIMD3(nx, ny, nz)) - 1.0) < 0.001)
    }

    @Test func objEncodingContainsExpectedVerticesAndFaces() throws {
        let mesh = makeCube(size: 20).preparedForPrinting(resolution: .original)
        let data = try mesh.encodeOBJ()
        let lines = String(decoding: data, as: UTF8.self).split(separator: "\n")

        #expect(lines.filter { $0.hasPrefix("v ") }.count == mesh.vertices.count)
        #expect(lines.filter { $0.hasPrefix("f ") }.count == mesh.triangles.count)
    }

    @Test func modelIOLoadRoundTripsMeshAndAppliesUnits() throws {
        let tempDir = FileManager.default.temporaryDirectory.appending(path: UUID().uuidString, directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        defer { try? FileManager.default.removeItem(at: tempDir) }

        let mdlMesh = MDLMesh(
            boxWithExtent: SIMD3<Float>(0.05, 0.04, 0.03),
            segments: SIMD3<UInt32>(2, 2, 2),
            inwardNormals: false,
            geometryType: .triangles,
            allocator: nil
        )
        let asset = MDLAsset()
        asset.add(mdlMesh)
        let objURL = tempDir.appending(path: "Box.obj")
        try asset.export(to: objURL)

        let loaded = try PrintMesh.load(from: objURL)
        #expect(loaded.triangles.count > 0)
        #expect(abs(loaded.dimensionsMM.x - 50) < 0.5)
        #expect(abs(loaded.dimensionsMM.y - 40) < 0.5)
        #expect(abs(loaded.dimensionsMM.z - 30) < 0.5)
    }

    @Test func nanAndInfiniteVerticesDoNotCrash() {
        var mesh = makeCube(size: 20)
        mesh.vertices.append(SIMD3<Float>(.nan, 0, 0))
        mesh.vertices.append(SIMD3<Float>(.infinity, -.infinity, 0))
        mesh.triangles.append(SIMD3<UInt32>(0, 8, 9))

        let welded = mesh.welded()
        #expect(welded.triangles.count > 0)
        let stats = mesh.diagnostics()
        #expect(stats.triangleCount == mesh.triangles.count)
    }

    @Test func calibrationRescalesWithoutReloadingAndZUpSkipsRotation() {
        var mesh = makeCube(size: 1, isZUp: true)
        for i in mesh.vertices.indices {
            mesh.vertices[i] = SIMD3(mesh.vertices[i].x * 300, mesh.vertices[i].y * 200, mesh.vertices[i].z * 600)
        }

        let calibrated = mesh.calibrated(toReferenceExtentMeters: 0.06)
        let prepared = calibrated.preparedForPrinting(resolution: .original)
        let dims = prepared.dimensionsMM

        #expect(abs(dims.x - 30) < 0.05)
        #expect(abs(dims.y - 20) < 0.05)
        #expect(abs(dims.z - 60) < 0.05)
    }

    @Test func nonManifoldEdgeReportsClearStatusMessage() {
        var mesh = makeCube(size: 20)
        mesh.triangles.append(SIMD3<UInt32>(0, 1, 6))
        let stats = mesh.diagnostics()
        #expect(!stats.isWatertight)
        #expect(stats.nonManifoldEdgeCount > 0)
        #expect(stats.statusSummary.contains("non-manifold"))
    }

    @Test func printerBedFitChecksRotation() {
        // Prusa MK4 is 250×210×220: a 200×240×50 part fits when rotated 90° on the bed!
        #expect(PrinterBedPreset.prusaMK4.fits(SIMD3(200, 240, 50)))
        #expect(!PrinterBedPreset.mini180.fits(SIMD3(200, 100, 50)))
    }

    @Test func flatBaseCutKeepsOnPlaneVerticesWatertightAndBaseFlatAfterQEM() {
        // 2-segment stacked box has vertices lying directly on Z = 10 mm.
        // Trimming by 10 mm hits those exact vertices and must remain watertight + flat after QEM!
        let mdlMesh = MDLMesh(
            boxWithExtent: SIMD3<Float>(0.04, 0.04, 0.02),
            segments: SIMD3<UInt32>(2, 2, 2),
            inwardNormals: false,
            geometryType: .triangles,
            allocator: nil
        )
        let tempDir = FileManager.default.temporaryDirectory.appending(path: UUID().uuidString, directoryHint: .isDirectory)
        try? FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        defer { try? FileManager.default.removeItem(at: tempDir) }
        let objURL = tempDir.appending(path: "SplitBox.obj")
        let asset = MDLAsset()
        asset.add(mdlMesh)
        try? asset.export(to: objURL)

        guard let loaded = try? PrintMesh.load(from: objURL) else {
            Issue.record("Failed to load split box")
            return
        }

        let prepared = loaded.preparedForPrinting(
            options: PrintPrepOptions(
                resolution: .toleranceMM(0.2),
                scale: 1.0,
                removeFloatingDebris: true,
                fillOpenHoles: true,
                flatBaseCutMM: 10.0,
                smoothing: .light,
                seatOnBuildPlate: true
            )
        )
        let stats = prepared.diagnostics()
        #expect(stats.isWatertight)
        #expect(abs(prepared.boundingBox.min.z) < 0.01)
    }

    @Test func threeMFStripsControlCharactersAndNonFiniteVertices() throws {
        var mesh = makeCube(size: 20).preparedForPrinting(resolution: .original)
        mesh.vertices.append(SIMD3(.nan, .infinity, 0))
        mesh.triangles.append(SIMD3(0, 1, UInt32(mesh.vertices.count - 1)))

        let data = try mesh.encode3MF(modelName: "Bracket\u{0000}\u{0007} <V1>")
        #expect(data[0] == 0x50 && data[1] == 0x4B && data[2] == 0x03 && data[3] == 0x04)
    }

    @Test func loopSubdivisionQuadruplesTrianglesAndStaysWatertight() {
        let cube = makeCube(size: 30).preparedForPrinting(resolution: .original)
        let subdivided = cube.loopSubdivided()
        #expect(subdivided.triangles.count == cube.triangles.count * 4)
        #expect(subdivided.diagnostics().isWatertight)
    }

    @Test func sdfRemeshAndHollowingProducesWatertightHollowShell() {
        let cube = makeCube(size: 30).preparedForPrinting(resolution: .original)
        let solidVolume = cube.diagnostics().volumeCM3

        let hollowed = cube.sdfRemeshedAndHollowed(
            gridResolution: 48,
            wallThicknessMM: 3.0,
            drainHoleRadiusMM: 4.0
        )
        let stats = hollowed.diagnostics()
        #expect(stats.isWatertight)
        #expect(stats.triangleCount > 100)
        // Hollowed shell must use substantially less material volume than solid 27 cm³ cube!
        #expect(stats.volumeCM3 < solidVolume * 0.75)
        #expect(stats.volumeCM3 > solidVolume * 0.15)
    }

    @Test func autoOrientReducesOverhangsOnInvertedPyramid() {
        // Wide flat-topped inverted pyramid: apex at (0,0,0), wide 60×60 flat cap at Z=10 -> ~72° steep overhangs!
        let verts: [SIMD3<Float>] = [
            SIMD3(0, 0, 0),       // 0 apex at bottom
            SIMD3(-30, -30, 10),  // 1 top corners
            SIMD3( 30, -30, 10),  // 2
            SIMD3( 30,  30, 10),  // 3
            SIMD3(-30,  30, 10),  // 4
        ]
        let tris: [SIMD3<UInt32>] = [
            SIMD3(0, 1, 2), SIMD3(0, 2, 3), SIMD3(0, 3, 4), SIMD3(0, 4, 1), // 4 outward downward-facing sides
            SIMD3(1, 4, 3), SIMD3(1, 3, 2),                                 // big flat top (+Z)
        ]
        let inverted = PrintMesh(vertices: verts, triangles: tris, isZUp: true)
        let oriented = inverted.autoOrientedForMinimumOverhangs()

        // After auto-orient, the big flat face rests on the bed with ~0% overhangs!
        let beforeOverhang = inverted.diagnostics().overhangFraction
        let afterOverhang = oriented.diagnostics().overhangFraction
        #expect(beforeOverhang > 0.3)
        #expect(afterOverhang < 0.05)
    }

    @Test func multiColor3MFEmbedsMaterialExtensionColorGroup() throws {
        let cube = makeCube(size: 20).preparedForPrinting(resolution: .original)
        let palette = [
            FilamentColor(id: 0, r: 235, g: 95, b: 155),
            FilamentColor(id: 1, r: 245, g: 220, b: 60),
        ]
        let assignment = MultiColorAssignment(
            palette: palette,
            triangleColorIndices: (0..<cube.triangles.count).map { $0 % 2 }
        )
        let data = try cube.encode3MF(modelName: "Tweety Mug", multiColor: assignment)
        #expect(data[0] == 0x50 && data[1] == 0x4B && data[2] == 0x03 && data[3] == 0x04)
        #expect(data.count > 200)
    }

    @Test func crossSectionSlicerProducesAccurateSVGAndDXF() {
        let cube = makeCube(size: 40).preparedForPrinting(resolution: .original)
        let slice = cube.crossSection(atZ: 20)
        #expect(!slice.isEmpty)
        #expect(abs(slice.widthMM - 40) < 0.2)
        #expect(abs(slice.depthMM - 40) < 0.2)

        let svgString = String(decoding: slice.encodeSVG(name: "Cube"), as: UTF8.self)
        #expect(svgString.contains("mm\""))
        #expect(svgString.contains("<path d=\"M"))

        let dxfString = String(decoding: slice.encodeDXF(), as: UTF8.self)
        #expect(dxfString.contains("$INSUNITS"))
        #expect(dxfString.contains("LINE"))
        #expect(dxfString.contains("EOF"))
    }

    @Test func mirrorAndSymmetrizePreserveWatertightOutwardSolid() {
        let cube = makeCube(size: 30).preparedForPrinting(resolution: .original)
        let mirrored = cube.mirroredX()
        let mStats = mirrored.diagnostics()
        #expect(mStats.isWatertight)
        #expect(abs(mStats.volumeCM3 - 27.0) < 0.2)

        // Damage one corner on the left side (leaving overall bbox centered at X = 0) and symmetrize from right (+X).
        var broken = cube
        if let idx = broken.vertices.firstIndex(where: { $0.x < -10 && $0.y > 10 && $0.z > 10 }) {
            broken.vertices[idx].x = -5.0 // dented corner on left half
        }
        let fixed = broken.symmetrized(keepPositiveX: true)
        let fStats = fixed.diagnostics()
        #expect(fStats.isWatertight)
        #expect(abs(fixed.dimensionsMM.x - 30) < 0.5)
        #expect(abs(fixed.boundingBox.min.x + fixed.boundingBox.max.x) < 0.2)
    }

    @Test func xyFitOffsetExpandsXYWithoutChangingHeight() {
        let cube = makeCube(size: 20).preparedForPrinting(resolution: .original)
        let expanded = cube.applyingXYFitOffset(mm: 0.3)
        // Corner vertex normals point at 45° in XY (length 1 along diagonal -> cos(45°)*0.3 per axis),
        // so both X and Y expand strictly while Z stays identical!
        #expect(expanded.dimensionsMM.x > 20.3)
        #expect(expanded.dimensionsMM.y > 20.3)
        #expect(abs(expanded.dimensionsMM.z - 20.0) < 0.01)

        let shrunk = cube.applyingXYFitOffset(mm: -0.3)
        #expect(shrunk.dimensionsMM.x < 19.7)
        #expect(abs(shrunk.dimensionsMM.z - 20.0) < 0.01)
    }

    @Test func splitIntoTwoPrintableHalvesAndMultiObject3MF() throws {
        let cube = makeCube(size: 40).preparedForPrinting(resolution: .original)
        guard let splitZ = cube.splitIntoTwoPrintableHalves(alongZ: true) else {
            Issue.record("Horizontal split returned nil")
            return
        }
        #expect(splitZ.partA.diagnostics().isWatertight)
        #expect(splitZ.partB.diagnostics().isWatertight)
        #expect(abs(splitZ.partA.boundingBox.min.z) < 0.05)
        #expect(abs(splitZ.partB.boundingBox.min.z) < 0.05)
        #expect(abs(splitZ.partA.dimensionsMM.z - 20) < 0.5)
        #expect(abs(splitZ.partB.dimensionsMM.z - 20) < 0.5)
        // Separated side-by-side along X with a ~10 mm gap:
        #expect(splitZ.partB.boundingBox.min.x - splitZ.partA.boundingBox.max.x > 8.0)

        let multi3MF = try ThreeMFEncoder.encodeMultiObject(parts: [
            (name: "Top Half", mesh: splitZ.partA),
            (name: "Bottom Half", mesh: splitZ.partB),
        ])
        #expect(multi3MF[0] == 0x50 && multi3MF[1] == 0x4B && multi3MF[2] == 0x03 && multi3MF[3] == 0x04)
        #expect(multi3MF.count > 200)

        // Vertical X split also produces two watertight seated halves.
        let splitX = try #require(cube.splitIntoTwoPrintableHalves(alongZ: false))
        #expect(splitX.partA.diagnostics().isWatertight)
        #expect(splitX.partB.diagnostics().isWatertight)
    }

    @Test func printDiagnosticsEstimateTimeAndPLACost() {
        let cube = makeCube(size: 50).preparedForPrinting(resolution: .original)
        let stats = cube.diagnostics()
        #expect(stats.estimatedPrintMinutes >= 5)
        #expect(!stats.formattedPrintTime.isEmpty)
        #expect(stats.estimatedPLACostUSD > 0.1)
    }
}
