import Foundation
import zlib

/// Streaming OPC/ZIP `.3mf` encoder with embedded millimeter units (`unit="millimeter"`).
///
/// Streams XML chunks directly through `zlib` raw DEFLATE to keep peak iOS memory low
/// even on high-polygon scans, validates finite coordinates and indices, strips illegal
/// XML 1.0 control characters, and writes valid MS-DOS timestamps (`1980-01-01`).
enum ThreeMFEncoder {
    static func encode(
        mesh: PrintMesh,
        modelName: String,
        multiColor: MultiColorAssignment? = nil
    ) throws -> Data {
        guard !mesh.isEmpty else { throw PrintMeshError.emptyMesh }

        let contentTypesXML = """
        <?xml version="1.0" encoding="UTF-8"?>
        <Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
          <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
          <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
        </Types>
        """

        let relsXML = """
        <?xml version="1.0" encoding="UTF-8"?>
        <Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
          <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
        </Relationships>
        """

        let compressedContentTypes = try StreamingDeflator.compress(Data(contentTypesXML.utf8))
        let compressedRels = try StreamingDeflator.compress(Data(relsXML.utf8))
        let compressedModel = try compressModelXML(mesh: mesh, modelName: modelName, multiColor: multiColor)

        let entries: [ZipEntry] = [
            ZipEntry(path: "[Content_Types].xml", payload: compressedContentTypes),
            ZipEntry(path: "_rels/.rels", payload: compressedRels),
            ZipEntry(path: "3D/3dmodel.model", payload: compressedModel),
        ]

        return try buildZipArchive(entries: entries)
    }

    /// Encodes multiple separate meshes (e.g. Split-in-Two printable halves) into a single
    /// multi-object `.3mf` file so slicers import both parts cleanly side-by-side on one plate.
    static func encodeMultiObject(parts: [(name: String, mesh: PrintMesh)]) throws -> Data {
        let nonEmpty = parts.filter { !$0.mesh.isEmpty }
        guard !nonEmpty.isEmpty else { throw PrintMeshError.emptyMesh }

        let contentTypesXML = """
        <?xml version="1.0" encoding="UTF-8"?>
        <Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
          <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
          <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
        </Types>
        """

        let relsXML = """
        <?xml version="1.0" encoding="UTF-8"?>
        <Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
          <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
        </Relationships>
        """

        let deflator = try StreamingDeflator()
        try deflator.write(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            + "<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n"
            + "<metadata name=\"Application\">3D Scan</metadata>\n<resources>\n"
        )

        var objectIDs: [Int] = []
        for (idx, part) in nonEmpty.enumerated() {
            let objID = idx + 1
            let mesh = part.mesh
            let escaped = escapeXML(part.name)
            try deflator.write("<object id=\"\(objID)\" name=\"\(escaped)\" type=\"model\">\n<mesh>\n<vertices>\n")

            let vCount = mesh.vertices.count
            var remap = [Int32](repeating: -1, count: vCount)
            var nextIdx: Int32 = 0
            var chunk = ""
            chunk.reserveCapacity(65_536)

            for i in 0..<vCount {
                let v = mesh.vertices[i]
                guard v.x.isFinite, v.y.isFinite, v.z.isFinite else { continue }
                remap[i] = nextIdx
                nextIdx += 1
                chunk += "<vertex x=\"\(formatCoord(v.x))\" y=\"\(formatCoord(v.y))\" z=\"\(formatCoord(v.z))\"/>\n"
                if chunk.utf8.count >= 60_000 {
                    try deflator.write(chunk)
                    chunk.removeAll(keepingCapacity: true)
                }
            }
            if !chunk.isEmpty { try deflator.write(chunk); chunk.removeAll(keepingCapacity: true) }
            try deflator.write("</vertices>\n<triangles>\n")

            var emitted = 0
            for tri in mesh.triangles {
                let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
                guard i0 < vCount, i1 < vCount, i2 < vCount else { continue }
                let a = remap[i0], b = remap[i1], c = remap[i2]
                guard a >= 0, b >= 0, c >= 0, a != b, b != c, a != c else { continue }
                emitted += 1
                chunk += "<triangle v1=\"\(a)\" v2=\"\(b)\" v3=\"\(c)\"/>\n"
                if chunk.utf8.count >= 60_000 {
                    try deflator.write(chunk)
                    chunk.removeAll(keepingCapacity: true)
                }
            }
            if !chunk.isEmpty { try deflator.write(chunk) }
            try deflator.write("</triangles>\n</mesh>\n</object>\n")
            if emitted > 0 { objectIDs.append(objID) }
        }

        guard !objectIDs.isEmpty else { throw PrintMeshError.emptyMesh }
        var footer = "</resources>\n<build>\n"
        for id in objectIDs { footer += "<item objectid=\"\(id)\"/>\n" }
        footer += "</build>\n</model>\n"
        try deflator.write(footer)

        let entries: [ZipEntry] = [
            ZipEntry(path: "[Content_Types].xml", payload: try StreamingDeflator.compress(Data(contentTypesXML.utf8))),
            ZipEntry(path: "_rels/.rels", payload: try StreamingDeflator.compress(Data(relsXML.utf8))),
            ZipEntry(path: "3D/3dmodel.model", payload: try deflator.finish()),
        ]
        return try buildZipArchive(entries: entries)
    }

    // MARK: - Streaming XML -> Raw DEFLATE

    private static func compressModelXML(
        mesh: PrintMesh,
        modelName: String,
        multiColor: MultiColorAssignment?
    ) throws -> CompressedPayload {
        let deflator = try StreamingDeflator()
        let escapedName = escapeXML(modelName.isEmpty ? "3D Scan" : modelName)
        let hasColor = multiColor != nil
            && !(multiColor?.palette.isEmpty ?? true)
            && multiColor?.triangleColorIndices.count == mesh.triangles.count

        var header = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        if hasColor {
            header += "<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" xmlns:m=\"http://schemas.microsoft.com/3dmanufacturing/material/2015/02\">\n"
        } else {
            header += "<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n"
        }
        header += "<metadata name=\"Application\">3D Scan</metadata>\n<resources>\n"

        if hasColor, let palette = multiColor?.palette {
            header += "<m:colorgroup id=\"2\">\n"
            for color in palette {
                header += "<m:color color=\"\(color.hexRGBA)\"/>\n"
            }
            header += "</m:colorgroup>\n"
        }

        header += "<object id=\"1\" name=\"\(escapedName)\" type=\"model\">\n<mesh>\n<vertices>\n"
        try deflator.write(header)

        // Remap finite vertices densely so corrupt/non-finite vertices can never enter XML.
        let vertexCount = mesh.vertices.count
        var remap = [Int32](repeating: -1, count: vertexCount)
        var emittedCount: Int32 = 0

        var chunk = String()
        chunk.reserveCapacity(65_536)

        for i in 0..<vertexCount {
            let v = mesh.vertices[i]
            guard v.x.isFinite, v.y.isFinite, v.z.isFinite else { continue }
            remap[i] = emittedCount
            emittedCount += 1
            chunk += "<vertex x=\"\(formatCoord(v.x))\" y=\"\(formatCoord(v.y))\" z=\"\(formatCoord(v.z))\"/>\n"
            if chunk.utf8.count >= 60_000 {
                try deflator.write(chunk)
                chunk.removeAll(keepingCapacity: true)
            }
        }
        if !chunk.isEmpty {
            try deflator.write(chunk)
            chunk.removeAll(keepingCapacity: true)
        }

        try deflator.write("</vertices>\n<triangles>\n")

        var emittedTriangles = 0
        for (ti, tri) in mesh.triangles.enumerated() {
            let i0 = Int(tri.x), i1 = Int(tri.y), i2 = Int(tri.z)
            guard i0 < vertexCount, i1 < vertexCount, i2 < vertexCount else { continue }
            let a = remap[i0], b = remap[i1], c = remap[i2]
            guard a >= 0, b >= 0, c >= 0, a != b, b != c, a != c else { continue }
            emittedTriangles += 1
            if hasColor, let slot = multiColor?.triangleColorIndices[ti] {
                chunk += "<triangle v1=\"\(a)\" v2=\"\(b)\" v3=\"\(c)\" pid=\"2\" p1=\"\(slot)\"/>\n"
            } else {
                chunk += "<triangle v1=\"\(a)\" v2=\"\(b)\" v3=\"\(c)\"/>\n"
            }
            if chunk.utf8.count >= 60_000 {
                try deflator.write(chunk)
                chunk.removeAll(keepingCapacity: true)
            }
        }
        guard emittedTriangles > 0 else { throw PrintMeshError.emptyMesh }

        chunk += "</triangles>\n</mesh>\n</object>\n</resources>\n<build>\n<item objectid=\"1\"/>\n</build>\n</model>\n"
        try deflator.write(chunk)

        return try deflator.finish()
    }

    private static func formatCoord(_ value: Float) -> String {
        // Snap tiny -0.0 to 0 and format compactly with POSIX decimal separator.
        let clean = abs(value) < 1e-6 ? 0.0 : Double(value)
        return String(format: "%.4f", clean)
    }

    // MARK: - Streaming zlib Deflator

    private struct CompressedPayload {
        let compressedData: Data
        let uncompressedSize: UInt64
        let crc32: UInt32
    }

    private final class StreamingDeflator {
        private var stream = z_stream()
        private var output = Data()
        private var chunk = [UInt8](repeating: 0, count: 65_536)
        private var runningCRC: uLong = 0
        private var totalInputBytes: UInt64 = 0
        private var isFinished = false

        init() throws {
            let status = deflateInit2_(
                &stream,
                Z_DEFAULT_COMPRESSION,
                Z_DEFLATED,
                -MAX_WBITS,
                8,
                Z_DEFAULT_STRATEGY,
                ZLIB_VERSION,
                Int32(MemoryLayout<z_stream>.size)
            )
            guard status == Z_OK else { throw PrintMeshError.compressionFailed }
        }

        deinit {
            if !isFinished {
                deflateEnd(&stream)
            }
        }

        static func compress(_ data: Data) throws -> CompressedPayload {
            let deflator = try StreamingDeflator()
            try deflator.write(data)
            return try deflator.finish()
        }

        func write(_ string: String) throws {
            var copy = string
            try copy.withUTF8 { buffer in
                guard let base = buffer.baseAddress, !buffer.isEmpty else { return }
                try feed(bytes: base, count: buffer.count)
            }
        }

        func write(_ data: Data) throws {
            try data.withUnsafeBytes { raw in
                guard let base = raw.baseAddress?.assumingMemoryBound(to: UInt8.self), !raw.isEmpty else { return }
                try feed(bytes: base, count: raw.count)
            }
        }

        private func feed(bytes: UnsafePointer<UInt8>, count: Int) throws {
            totalInputBytes += UInt64(count)
            var offset = 0
            while offset < count {
                let sliceCount = min(count - offset, Int(uInt.max / 2))
                let ptr = bytes.advanced(by: offset)
                runningCRC = zlib.crc32(runningCRC, ptr, uInt(sliceCount))
                stream.next_in = UnsafeMutablePointer(mutating: ptr)
                stream.avail_in = uInt(sliceCount)

                while stream.avail_in > 0 {
                    let status: Int32 = chunk.withUnsafeMutableBytes { dst in
                        stream.next_out = dst.baseAddress?.assumingMemoryBound(to: Bytef.self)
                        stream.avail_out = uInt(dst.count)
                        let res = deflate(&stream, Z_NO_FLUSH)
                        let written = dst.count - Int(stream.avail_out)
                        if written > 0, let base = dst.baseAddress {
                            output.append(base.assumingMemoryBound(to: UInt8.self), count: written)
                        }
                        return res
                    }
                    guard status == Z_OK else { throw PrintMeshError.compressionFailed }
                }
                offset += sliceCount
            }
        }

        func finish() throws -> CompressedPayload {
            defer {
                deflateEnd(&stream)
                isFinished = true
            }
            stream.next_in = nil
            stream.avail_in = 0

            var status: Int32 = Z_OK
            repeat {
                status = chunk.withUnsafeMutableBytes { dst in
                    stream.next_out = dst.baseAddress?.assumingMemoryBound(to: Bytef.self)
                    stream.avail_out = uInt(dst.count)
                    let res = deflate(&stream, Z_FINISH)
                    let written = dst.count - Int(stream.avail_out)
                    if written > 0, let base = dst.baseAddress {
                        output.append(base.assumingMemoryBound(to: UInt8.self), count: written)
                    }
                    return res
                }
            } while status == Z_OK

            guard status == Z_STREAM_END else { throw PrintMeshError.compressionFailed }
            return CompressedPayload(
                compressedData: output,
                uncompressedSize: totalInputBytes,
                crc32: UInt32(truncatingIfNeeded: runningCRC)
            )
        }
    }

    // MARK: - Spec-Compliant PKZIP 2.0 Assembly

    private struct ZipEntry {
        let path: String
        let payload: CompressedPayload
    }

    private struct CentralDirectoryRecord {
        let nameData: Data
        let crc: UInt32
        let compressedSize: UInt32
        let uncompressedSize: UInt32
        let localHeaderOffset: UInt32
    }

    private static func buildZipArchive(entries: [ZipEntry]) throws -> Data {
        let maxZip32 = UInt64(UInt32.max)
        var archive = Data()
        var records: [CentralDirectoryRecord] = []
        records.reserveCapacity(entries.count)

        // Valid MS-DOS date: 1980-01-01 = (0 << 9) | (1 << 5) | 1 = 0x0021.
        let validDosDate: UInt16 = 0x0021

        for entry in entries {
            let nameData = Data(entry.path.utf8)
            guard UInt64(archive.count) <= maxZip32,
                  UInt64(entry.payload.compressedData.count) <= maxZip32,
                  entry.payload.uncompressedSize <= maxZip32,
                  nameData.count <= Int(UInt16.max) else {
                throw PrintMeshError.compressionFailed
            }

            let localOffset = UInt32(archive.count)
            let compSize = UInt32(entry.payload.compressedData.count)
            let rawSize = UInt32(entry.payload.uncompressedSize)

            appendUInt32(&archive, 0x0403_4b50)
            appendUInt16(&archive, 20)
            appendUInt16(&archive, 0x0800)
            appendUInt16(&archive, 8)
            appendUInt16(&archive, 0)
            appendUInt16(&archive, validDosDate)
            appendUInt32(&archive, entry.payload.crc32)
            appendUInt32(&archive, compSize)
            appendUInt32(&archive, rawSize)
            appendUInt16(&archive, UInt16(nameData.count))
            appendUInt16(&archive, 0)
            archive.append(nameData)
            archive.append(entry.payload.compressedData)

            records.append(CentralDirectoryRecord(
                nameData: nameData,
                crc: entry.payload.crc32,
                compressedSize: compSize,
                uncompressedSize: rawSize,
                localHeaderOffset: localOffset
            ))
        }

        guard UInt64(archive.count) <= maxZip32 else { throw PrintMeshError.compressionFailed }
        let centralDirectoryOffset = UInt32(archive.count)

        for rec in records {
            appendUInt32(&archive, 0x0201_4b50)
            appendUInt16(&archive, 20)
            appendUInt16(&archive, 20)
            appendUInt16(&archive, 0x0800)
            appendUInt16(&archive, 8)
            appendUInt16(&archive, 0)
            appendUInt16(&archive, validDosDate)
            appendUInt32(&archive, rec.crc)
            appendUInt32(&archive, rec.compressedSize)
            appendUInt32(&archive, rec.uncompressedSize)
            appendUInt16(&archive, UInt16(rec.nameData.count))
            appendUInt16(&archive, 0)
            appendUInt16(&archive, 0)
            appendUInt16(&archive, 0)
            appendUInt16(&archive, 0)
            appendUInt32(&archive, 0)
            appendUInt32(&archive, rec.localHeaderOffset)
            archive.append(rec.nameData)
        }

        let centralDirectorySize = UInt32(archive.count) - centralDirectoryOffset

        appendUInt32(&archive, 0x0605_4b50)
        appendUInt16(&archive, 0)
        appendUInt16(&archive, 0)
        appendUInt16(&archive, UInt16(records.count))
        appendUInt16(&archive, UInt16(records.count))
        appendUInt32(&archive, centralDirectorySize)
        appendUInt32(&archive, centralDirectoryOffset)
        appendUInt16(&archive, 0)

        return archive
    }

    private static func appendUInt16(_ data: inout Data, _ value: UInt16) {
        var le = value.littleEndian
        withUnsafeBytes(of: &le) { data.append(contentsOf: $0) }
    }

    private static func appendUInt32(_ data: inout Data, _ value: UInt32) {
        var le = value.littleEndian
        withUnsafeBytes(of: &le) { data.append(contentsOf: $0) }
    }

    /// Escapes XML entities and strips XML 1.0 illegal control characters.
    private static func escapeXML(_ text: String) -> String {
        var out = String()
        out.reserveCapacity(text.count)
        for scalar in text.unicodeScalars {
            let v = scalar.value
            let isLegal = v == 0x09 || v == 0x0A || v == 0x0D
                || (v >= 0x20 && v <= 0xD7FF)
                || (v >= 0xE000 && v <= 0xFFFD)
                || (v >= 0x10000 && v <= 0x10FFFF)
            guard isLegal else { continue }
            switch scalar {
            case "&": out += "&amp;"
            case "<": out += "&lt;"
            case ">": out += "&gt;"
            case "\"": out += "&quot;"
            case "'": out += "&apos;"
            default: out.unicodeScalars.append(scalar)
            }
        }
        return out
    }
}
