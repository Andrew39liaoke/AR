import Foundation
import simd

/// Pure-Swift exporter producing:
/// 1) Semantic-grouped `.obj` + `.mtl` + `pois.json`,
/// 2) Standards-compliant uncompressed 64-byte-aligned `.usdz` containing semantic `map.usda`
///    (opens directly in macOS Quick Look, Finder, Blender, Xcode, and Reality Composer Pro 3).
public struct MapModelExporter: Sendable {
    public struct OBJExportResult: Sendable {
        public let objURL: URL
        public let mtlURL: URL
        public let poisURL: URL
    }

    public init() {}

    /// Exports layered semantic `.obj` + `.mtl` + `pois.json` into `directory`.
    public func exportOBJ(
        mapName: String,
        cleaned: CleanedBuildingGeometry,
        pois: [NamedPOI],
        includeCeiling: Bool = false,
        toDirectory directory: URL
    ) throws -> OBJExportResult {
        try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
        let safeName = sanitizeFilename(mapName)
        let objURL = directory.appendingPathComponent("\(safeName).obj")
        let mtlURL = directory.appendingPathComponent("\(safeName).mtl")
        let poisURL = directory.appendingPathComponent("\(safeName)_pois.json")

        var mtlLines: [String] = ["# NursingHomeNav Semantic Materials"]
        for layer in MapVisualLayer.allCases {
            let c = layer.rgbColor
            mtlLines.append("newmtl \(layer.usdPrimName)")
            mtlLines.append(String(format: "Kd %.4f %.4f %.4f", c.x, c.y, c.z))
            mtlLines.append("Ks 0.0800 0.0800 0.0800")
            mtlLines.append(String(format: "d %.2f", layer.defaultExportOpacity))
            mtlLines.append("")
        }
        try mtlLines.joined(separator: "\n").write(to: mtlURL, atomically: true, encoding: .utf8)

        var objLines: [String] = [
            "# NursingHomeNav Semantic Indoor Map",
            "mtllib \(mtlURL.lastPathComponent)"
        ]

        var vertexOffset = 1
        for layer in MapVisualLayer.allCases {
            if layer == .ceiling && !includeCeiling { continue }
            guard let mesh = cleaned.layeredMeshes[layer], !mesh.isEmpty else { continue }

            objLines.append("g \(layer.usdPrimName)")
            objLines.append("usemtl \(layer.usdPrimName)")

            for v in mesh.vertices {
                objLines.append(String(format: "v %.3f %.3f %.3f", v.x, v.y, v.z))
            }
            for n in mesh.normals {
                objLines.append(String(format: "vn %.3f %.3f %.3f", n.x, n.y, n.z))
            }

            let triCount = mesh.triangleCount
            for t in 0..<triCount {
                let i0 = Int(mesh.triangleIndices[t * 3]) + vertexOffset
                let i1 = Int(mesh.triangleIndices[t * 3 + 1]) + vertexOffset
                let i2 = Int(mesh.triangleIndices[t * 3 + 2]) + vertexOffset
                objLines.append("f \(i0)//\(i0) \(i1)//\(i1) \(i2)//\(i2)")
            }

            vertexOffset += mesh.vertices.count
        }

        try objLines.joined(separator: "\n").write(to: objURL, atomically: true, encoding: .utf8)

        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        encoder.dateEncodingStrategy = .iso8601
        try encoder.encode(pois).write(to: poisURL, options: .atomic)

        return OBJExportResult(objURL: objURL, mtlURL: mtlURL, poisURL: poisURL)
    }

    /// Exports a Pixar/Apple-compliant uncompressed 64-byte-aligned `.usdz` archive
    /// containing a semantic-layered `map.usda` scene with POI markers.
    @discardableResult
    public func exportUSDZ(
        mapName: String,
        cleaned: CleanedBuildingGeometry,
        pois: [NamedPOI],
        includeCeiling: Bool = false,
        to destinationURL: URL
    ) throws -> URL {
        try FileManager.default.createDirectory(
            at: destinationURL.deletingLastPathComponent(),
            withIntermediateDirectories: true
        )

        let usdaText = buildUSDA(
            mapName: mapName,
            cleaned: cleaned,
            pois: pois,
            includeCeiling: includeCeiling
        )
        let usdaData = Data(usdaText.utf8)
        let archiveData = buildAlignedUSDZArchive(filename: "map.usda", payload: usdaData)
        try archiveData.write(to: destinationURL, options: .atomic)
        return destinationURL
    }

    public func buildUSDA(
        mapName: String,
        cleaned: CleanedBuildingGeometry,
        pois: [NamedPOI],
        includeCeiling: Bool = false
    ) -> String {
        var lines: [String] = [
            "#usda 1.0",
            "(",
            "    defaultPrim = \"NursingHomeMap\"",
            "    metersPerUnit = 1",
            "    upAxis = \"Y\"",
            "    doc = \"Exported from NursingHomeNav: \(escapeUSDString(mapName))\"",
            ")",
            "",
            "def Xform \"NursingHomeMap\"",
            "{",
            "    def Scope \"Materials\"",
            "    {"
        ]

        for layer in MapVisualLayer.allCases {
            if layer == .ceiling && !includeCeiling { continue }
            guard let mesh = cleaned.layeredMeshes[layer], !mesh.isEmpty else { continue }
            let c = layer.rgbColor
            let opacityLine = layer.defaultExportOpacity < 0.999
                ? String(format: "                float inputs:opacity = %.2f", layer.defaultExportOpacity)
                : nil
            var shaderLines = [
                "        def Material \"Mat_\(layer.usdPrimName)\"",
                "        {",
                "            token outputs:surface.connect = </NursingHomeMap/Materials/Mat_\(layer.usdPrimName)/PreviewSurface.outputs:surface>",
                "            def Shader \"PreviewSurface\"",
                "            {",
                "                uniform token info:id = \"UsdPreviewSurface\"",
                String(format: "                color3f inputs:diffuseColor = (%.4f, %.4f, %.4f)", c.x, c.y, c.z),
                String(format: "                float inputs:roughness = %.2f", layer.defaultExportRoughness),
                "                float inputs:metallic = 0.0"
            ]
            if let opacityLine {
                shaderLines.append(opacityLine)
            }
            shaderLines.append(contentsOf: [
                "                token outputs:surface",
                "            }",
                "        }"
            ])
            lines.append(contentsOf: shaderLines)
        }

        lines.append("    }")
        lines.append("")

        // Center horizontally around origin so Quick Look / Reality Composer Pro frames the model nicely.
        let center = cleaned.boundsCenter
        // The lowest storey sits on the origin (the first cluster is not necessarily the lowest).
        let floorY = cleaned.floors.map(\.baseElevationY).min() ?? cleaned.boundsMin.y
        let offset = SIMD3<Float>(center.x, floorY, center.z)

        for layer in MapVisualLayer.allCases {
            if layer == .ceiling && !includeCeiling { continue }
            guard let mesh = cleaned.layeredMeshes[layer], !mesh.isEmpty else { continue }

            let triCount = mesh.triangleCount
            let faceCounts = Array(repeating: "3", count: triCount).joined(separator: ",")
            let indicesStr = mesh.triangleIndices.map(String.init).joined(separator: ",")
            let pointsStr = mesh.vertices.map { v in
                let p = v - offset
                return String(format: "(%.3f,%.3f,%.3f)", p.x, p.y, p.z)
            }.joined(separator: ",")
            let normalsStr = mesh.normals.map { n in
                String(format: "(%.3f,%.3f,%.3f)", n.x, n.y, n.z)
            }.joined(separator: ",")

            lines.append(contentsOf: [
                "    def Mesh \"\(layer.usdPrimName)\" (prepend apiSchemas = [\"MaterialBindingAPI\"])",
                "    {",
                "        rel material:binding = </NursingHomeMap/Materials/Mat_\(layer.usdPrimName)>",
                "        uniform token subdivisionScheme = \"none\"",
                "        int[] faceVertexCounts = [\(faceCounts)]",
                "        int[] faceVertexIndices = [\(indicesStr)]",
                "        point3f[] points = [\(pointsStr)]",
                "        normal3f[] normals = [\(normalsStr)] (interpolation = \"vertex\")",
                "    }",
                ""
            ])
        }

        if !pois.isEmpty {
            lines.append("    def Scope \"POIs\"")
            lines.append("    {")
            for (idx, poi) in pois.enumerated() {
                let p = poi.positionInMap - offset
                let c = poi.category.rgbColor
                let primName = "POI_\(idx + 1)_\(sanitizeUSDIdentifier(poi.category.rawValue))"
                lines.append(contentsOf: [
                    "        def Xform \"\(primName)\"",
                    "        {",
                    "            custom string poiName = \"\(escapeUSDString(poi.name))\"",
                    "            custom string poiCategory = \"\(poi.category.displayTitle)\"",
                    String(format: "            double3 xformOp:translate = (%.4f, %.4f, %.4f)", p.x, p.y + 0.55, p.z),
                    "            uniform token[] xformOpOrder = [\"xformOp:translate\"]",
                    "            def Sphere \"Marker\"",
                    "            {",
                    "                double radius = 0.14",
                    String(format: "                color3f[] primvars:displayColor = [(%.4f, %.4f, %.4f)]", c.x, c.y, c.z),
                    "            }",
                    "        }"
                ])
            }
            lines.append("    }")
        }

        lines.append("}")
        lines.append("")
        return lines.joined(separator: "\n")
    }

    /// Packages a single payload into a Store-only ZIP with 64-byte-aligned payload offset (USDZ spec).
    private func buildAlignedUSDZArchive(filename: String, payload: Data) -> Data {
        let nameData = Data(filename.utf8)
        let crc = crc32(payload)
        let size = UInt32(payload.count)

        // Local file header base length = 30 + nameData.count.
        // Add extra field padding so payload begins on an exact 64-byte boundary.
        let headerBaseLen = 30 + nameData.count
        let remainder = headerBaseLen % 64
        var extraLen = remainder == 0 ? 0 : (64 - remainder)
        // ZIP extra field header requires at least 4 bytes (2-byte ID + 2-byte data size).
        if extraLen > 0 && extraLen < 4 {
            extraLen += 64
        }

        var extraField = Data()
        if extraLen >= 4 {
            appendUInt16(0x1986, to: &extraField) // Apple/Pixar USDZ alignment extra field ID
            appendUInt16(UInt16(extraLen - 4), to: &extraField)
            extraField.append(Data(repeating: 0, count: extraLen - 4))
        }

        var archive = Data()
        // 1. Local File Header
        appendUInt32(0x04034B50, to: &archive) // Signature
        appendUInt16(20, to: &archive)         // Version needed (2.0)
        appendUInt16(0, to: &archive)          // General purpose bit flag
        appendUInt16(0, to: &archive)          // Compression method: 0 (Store / uncompressed)
        appendUInt16(0, to: &archive)          // Mod time
        appendUInt16(0, to: &archive)          // Mod date
        appendUInt32(crc, to: &archive)        // CRC-32
        appendUInt32(size, to: &archive)       // Compressed size
        appendUInt32(size, to: &archive)       // Uncompressed size
        appendUInt16(UInt16(nameData.count), to: &archive)
        appendUInt16(UInt16(extraField.count), to: &archive)
        archive.append(nameData)
        archive.append(extraField)

        // Payload starts at exact 64-byte boundary.
        archive.append(payload)

        // 2. Central Directory File Header
        let centralDirOffset = UInt32(archive.count)
        appendUInt32(0x02014B50, to: &archive) // Central directory signature
        appendUInt16(20, to: &archive)         // Version made by
        appendUInt16(20, to: &archive)         // Version needed
        appendUInt16(0, to: &archive)          // Flags
        appendUInt16(0, to: &archive)          // Method: Store
        appendUInt16(0, to: &archive)          // Mod time
        appendUInt16(0, to: &archive)          // Mod date
        appendUInt32(crc, to: &archive)
        appendUInt32(size, to: &archive)
        appendUInt32(size, to: &archive)
        appendUInt16(UInt16(nameData.count), to: &archive)
        appendUInt16(0, to: &archive)          // Extra length
        appendUInt16(0, to: &archive)          // Comment length
        appendUInt16(0, to: &archive)          // Disk number start
        appendUInt16(0, to: &archive)          // Internal attributes
        appendUInt32(0, to: &archive)          // External attributes
        appendUInt32(0, to: &archive)          // Relative offset of local header
        archive.append(nameData)
        let centralDirSize = UInt32(archive.count) - centralDirOffset

        // 3. End of Central Directory Record
        appendUInt32(0x06054B50, to: &archive)
        appendUInt16(0, to: &archive)
        appendUInt16(0, to: &archive)
        appendUInt16(1, to: &archive)
        appendUInt16(1, to: &archive)
        appendUInt32(centralDirSize, to: &archive)
        appendUInt32(centralDirOffset, to: &archive)
        appendUInt16(0, to: &archive)

        return archive
    }

    private func crc32(_ data: Data) -> UInt32 {
        var crc: UInt32 = 0xFFFF_FFFF
        for byte in data {
            crc ^= UInt32(byte)
            for _ in 0..<8 {
                if (crc & 1) != 0 {
                    crc = (crc >> 1) ^ 0xEDB8_8320
                } else {
                    crc >>= 1
                }
            }
        }
        return ~crc
    }

    private func appendUInt16(_ value: UInt16, to data: inout Data) {
        var le = value.littleEndian
        withUnsafeBytes(of: &le) { data.append(contentsOf: $0) }
    }

    private func appendUInt32(_ value: UInt32, to data: inout Data) {
        var le = value.littleEndian
        withUnsafeBytes(of: &le) { data.append(contentsOf: $0) }
    }

    private func sanitizeFilename(_ name: String) -> String {
        let forbidden = CharacterSet(charactersIn: "/\\:?%*|\"<> ")
        let cleaned = name.components(separatedBy: forbidden).filter { !$0.isEmpty }.joined(separator: "_")
        return cleaned.isEmpty ? "NursingHomeMap" : cleaned
    }

    private func sanitizeUSDIdentifier(_ raw: String) -> String {
        let allowed = CharacterSet.alphanumerics.union(CharacterSet(charactersIn: "_"))
        let scalars = raw.unicodeScalars.map { allowed.contains($0) ? Character($0) : "_" }
        let str = String(scalars)
        return str.isEmpty ? "Item" : str
    }

    private func escapeUSDString(_ s: String) -> String {
        s.replacingOccurrences(of: "\\", with: "\\\\")
            .replacingOccurrences(of: "\"", with: "\\\"")
            .replacingOccurrences(of: "\n", with: " ")
    }
}
