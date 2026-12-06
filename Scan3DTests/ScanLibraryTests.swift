import Foundation
import ModelIO
import Testing
@testable import Scan3D

struct ScanLibraryTests {
    private func makeTempLibrary() throws -> (library: ScanLibrary, root: URL) {
        let root = FileManager.default.temporaryDirectory.appending(path: "Scan3DTests-\(UUID().uuidString)", directoryHint: .isDirectory)
        let scansDir = root.appending(path: "Scans", directoryHint: .isDirectory)
        let tempRoot = root.appending(path: "Temp", directoryHint: .isDirectory)
        try FileManager.default.createDirectory(at: root, withIntermediateDirectories: true)
        return (ScanLibrary(directory: scansDir, temporaryRoot: tempRoot), root)
    }

    @Test func saveLoadAndFilterInvalidFiles() throws {
        let (library, root) = try makeTempLibrary()
        defer { try? FileManager.default.removeItem(at: root) }

        let sourceModel = root.appending(path: "temp.usdz")
        try Data("fake-usdz-content".utf8).write(to: sourceModel)

        let saved = try library.save(modelAt: sourceModel)
        #expect(saved.fileSize == Int64("fake-usdz-content".utf8.count))
        #expect(saved.displayName == "Object scan")
        #expect(!FileManager.default.fileExists(atPath: sourceModel.path))

        // Add invalid files that load() must ignore.
        let emptyUSDZ = library.directory.appending(path: "Empty.usdz")
        try Data().write(to: emptyUSDZ)
        let txtFile = library.directory.appending(path: "Notes.txt")
        try Data("hello".utf8).write(to: txtFile)

        let loaded = try library.load()
        #expect(loaded.count == 1)
        #expect(loaded[0].url == saved.url)
    }

    @Test func renameSanitizesAndAvoidsCollisions() throws {
        let (library, root) = try makeTempLibrary()
        defer { try? FileManager.default.removeItem(at: root) }

        let a = root.appending(path: "a.usdz")
        let b = root.appending(path: "b.usdz")
        try Data("aaa".utf8).write(to: a)
        try Data("bbb".utf8).write(to: b)

        let scanA = try library.save(modelAt: a)
        let scanB = try library.save(modelAt: b)

        let renamedA = try library.rename(scanA, to: "  Gear / Bracket: V1  ")
        #expect(renamedA.displayName == "Gear Bracket V1")

        let renamedB = try library.rename(scanB, to: "Gear Bracket V1")
        #expect(renamedB.displayName == "Gear Bracket V1 2")
        #expect(renamedA.url != renamedB.url)
    }

    @Test func importRejectsUnsupportedAndImportsUSDZAndOBJ() throws {
        let (library, root) = try makeTempLibrary()
        defer { try? FileManager.default.removeItem(at: root) }

        let txtFile = root.appending(path: "Notes.txt")
        try Data("not-a-model".utf8).write(to: txtFile)
        #expect(throws: ScanLibraryError.self) {
            _ = try library.importModel(from: txtFile)
        }

        let usdzFile = root.appending(path: "Knob.usdz")
        try Data("usdz-data".utf8).write(to: usdzFile)
        let imported = try library.importModel(from: usdzFile)
        #expect(imported.displayName == "Knob")
        #expect(FileManager.default.fileExists(atPath: usdzFile.path)) // copy, not move
        #expect(FileManager.default.fileExists(atPath: imported.url.path))

        // Export a real millimeter OBJ and verify importModel converts it cleanly to meter USDZ!
        let mdlMesh = MDLMesh(
            boxWithExtent: SIMD3<Float>(40, 30, 20),
            segments: SIMD3<UInt32>(1, 1, 1),
            inwardNormals: false,
            geometryType: .triangles,
            allocator: nil
        )
        let asset = MDLAsset()
        asset.add(mdlMesh)
        let objFile = root.appending(path: "Bracket.obj")
        try asset.export(to: objFile)

        let importedOBJ = try library.importModel(from: objFile)
        #expect(importedOBJ.displayName == "Bracket")
        #expect(importedOBJ.url.pathExtension.lowercased() == "usdz")
        #expect(importedOBJ.fileSize > 0)
        let reloaded = try PrintMesh.load(from: importedOBJ.url)
        #expect(abs(reloaded.dimensionsMM.x - 40) < 0.5)

        // Also test importing a real binary STL file (millimeter units)!
        let stlFile = root.appending(path: "CubePart.stl")
        try reloaded.encodeBinarySTL().write(to: stlFile)
        let importedSTL = try library.importModel(from: stlFile)
        #expect(importedSTL.displayName == "CubePart")
        #expect(importedSTL.url.pathExtension.lowercased() == "usdz")
        let reloadedSTL = try PrintMesh.load(from: importedSTL.url)
        #expect(abs(reloadedSTL.dimensionsMM.x - 40) < 0.5)

        // Verify writeRawExport writes SVG/DXF/Split 3MF files into the temporary export folder.
        let svgURL = try library.writeRawExport(data: Data("<svg/>".utf8), filename: "Bracket-slice.svg")
        #expect(svgURL.lastPathComponent == "Bracket-slice.svg")
        #expect(FileManager.default.fileExists(atPath: svgURL.path))
    }

    @Test func exportFilenamesAndTemporaryCleanup() throws {
        let (library, root) = try makeTempLibrary()
        defer { try? FileManager.default.removeItem(at: root) }

        let workspace = try library.makeTemporaryWorkspace()
        #expect(FileManager.default.fileExists(atPath: workspace.path))

        let exportURL = try library.writeExport(
            data: Data("binary-3mf".utf8),
            baseName: "Motor Mount",
            resolution: .toleranceMM(0.25),
            scalePercent: 150,
            format: .threeMF
        )
        #expect(exportURL.lastPathComponent == "Motor Mount-0.25mm-150pct.3mf")
        #expect(FileManager.default.fileExists(atPath: exportURL.path))

        library.cleanupTemporaryFiles(olderThan: .distantFuture)
        #expect(!FileManager.default.fileExists(atPath: workspace.path))
        #expect(!FileManager.default.fileExists(atPath: exportURL.path))
    }

    @Test func caseOnlyRenameAndUserScanPrefixPreserved() throws {
        let (library, root) = try makeTempLibrary()
        defer { try? FileManager.default.removeItem(at: root) }

        let src = root.appending(path: "mug.usdz")
        try Data("usdz".utf8).write(to: src)
        let imported = try library.importModel(from: src)
        let cased = try library.rename(imported, to: "Mug")
        #expect(cased.displayName == "Mug")

        let customLong = try library.rename(cased, to: "Scan-Table-Top-Bracket-Prototype-V2")
        #expect(customLong.displayName == "Scan-Table-Top-Bracket-Prototype-V2")
    }

    @Test func cleanupRespectsCutoffDate() throws {
        let (library, root) = try makeTempLibrary()
        defer { try? FileManager.default.removeItem(at: root) }

        let freshWorkspace = try library.makeTemporaryWorkspace()
        // Cutoff in the past must NOT delete a freshly created active workspace!
        library.cleanupTemporaryFiles(olderThan: Date.now.addingTimeInterval(-60))
        #expect(FileManager.default.fileExists(atPath: freshWorkspace.path))
    }
}
