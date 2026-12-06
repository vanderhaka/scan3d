import Foundation
import RealityKit

@main
struct MacReconstructCLI {
    static func main() async {
        let args = Array(CommandLine.arguments.dropFirst())
        guard let inputPath = args.first, !inputPath.hasPrefix("-") else {
            printUsage()
            exit(1)
        }

        let detailFlag = value(for: "--detail", in: args) ?? "full"
        let sensitivityFlag = value(for: "--sensitivity", in: args) ?? "high"
        let customOutput = value(for: "--output", in: args)

        guard PhotogrammetrySession.isSupported else {
            fputs("Error: PhotogrammetrySession is not supported on this Mac.\n", stderr)
            exit(1)
        }

        let inputURL = URL(fileURLWithPath: (inputPath as NSString).expandingTildeInPath)
        var isDir: ObjCBool = false
        guard FileManager.default.fileExists(atPath: inputURL.path, isDirectory: &isDir), isDir.boolValue else {
            fputs("Error: Input folder does not exist: \(inputURL.path)\n", stderr)
            exit(1)
        }

        let detail: PhotogrammetrySession.Request.Detail
        switch detailFlag.lowercased() {
        case "preview": detail = .preview
        case "reduced": detail = .reduced
        case "medium": detail = .medium
        case "full": detail = .full
        case "raw": detail = .raw
        default:
            fputs("Error: Unknown --detail '\(detailFlag)'. Use preview, reduced, medium, full, or raw.\n", stderr)
            exit(1)
        }

        let outputURL: URL
        if let customOutput {
            outputURL = URL(fileURLWithPath: (customOutput as NSString).expandingTildeInPath)
        } else {
            let base = inputURL.lastPathComponent
            outputURL = inputURL.deletingLastPathComponent().appending(path: "\(base)-\(detailFlag.lowercased()).usdz")
        }

        var config = PhotogrammetrySession.Configuration()
        config.featureSensitivity = sensitivityFlag.lowercased() == "normal" ? .normal : .high
        config.sampleOrdering = .unordered
        config.isObjectMaskingEnabled = true

        print("3D Scan Mac High-Detail Reconstructor")
        print("  Input:       \(inputURL.path)")
        print("  Output:      \(outputURL.path)")
        print("  Detail:      \(detailFlag.lowercased())")
        print("  Sensitivity: \(sensitivityFlag.lowercased())\n")

        do {
            try? FileManager.default.removeItem(at: outputURL)
            let session = try PhotogrammetrySession(input: inputURL, configuration: config)
            try session.process(requests: [.modelFile(url: outputURL, detail: detail)])

            for try await output in session.outputs {
                switch output {
                case .requestProgress(_, let fraction):
                    let pct = Int((min(max(fraction, 0), 1) * 100).rounded())
                    print("\rProgress: \(pct)%   ", terminator: "")
                    fflush(stdout)
                case .requestProgressInfo(_, let info):
                    if let stage = info.processingStage {
                        print("\nStage: \(stage)")
                    }
                case .requestComplete(_, .modelFile(let url)):
                    print("\nSaved high-detail model to: \(url.path)")
                case .requestError(_, let error):
                    fputs("\nReconstruction error: \(error.localizedDescription)\n", stderr)
                    exit(1)
                case .processingComplete:
                    print("Done! Open or AirDrop the USDZ back to 3D Scan on iPhone to prep & export 3MF/STL.")
                    exit(0)
                case .processingCancelled:
                    fputs("\nReconstruction was cancelled.\n", stderr)
                    exit(1)
                default:
                    break
                }
            }
        } catch {
            fputs("Failed: \(error.localizedDescription)\n", stderr)
            exit(1)
        }
    }

    private static func value(for flag: String, in args: [String]) -> String? {
        guard let idx = args.firstIndex(of: flag), idx + 1 < args.count else { return nil }
        return args[idx + 1]
    }

    private static func printUsage() {
        print("""
        Usage: mac-reconstruct <capture-images-folder> [options]

        Reconstructs iPhone Object Capture raw photo folders at macOS High Detail (.full / .raw,
        up to 250k–1M+ triangles) using Apple Silicon GPU photogrammetry.

        Options:
          --detail <preview|reduced|medium|full|raw>   Default: full
          --sensitivity <normal|high>                  Default: high
          --output <path/to/output.usdz>               Default: <folder>-<detail>.usdz
        """)
    }
}
