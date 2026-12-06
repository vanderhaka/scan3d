import SwiftUI

@main
struct Scan3DApp: App {
    private let library = ScanLibrary()
    @State private var incomingImportURL: URL?

    var body: some Scene {
        WindowGroup {
            ScanLibraryView(library: library, incomingImportURL: $incomingImportURL)
                .task {
                    // Only prune temporary workspaces/exports created before this launch so
                    // startup cleanup can never race with a scan or export started immediately.
                    let cutoff = Date.now.addingTimeInterval(-10)
                    let targetLibrary = library
                    await Task.detached(priority: .utility) {
                        targetLibrary.cleanupTemporaryFiles(olderThan: cutoff)
                    }.value
                }
                .onOpenURL { url in
                    let ext = url.pathExtension.lowercased()
                    if ext == "usdz" || ext == "stl" || ext == "obj" {
                        incomingImportURL = url
                    }
                }
        }
    }
}
