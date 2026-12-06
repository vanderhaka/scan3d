import QuickLookThumbnailing
import SwiftUI
import UniformTypeIdentifiers

struct ScanLibraryView: View {
    let library: ScanLibrary
    @Binding var incomingImportURL: URL?

    @AppStorage("captureDetail") private var captureDetailRawValue = CaptureDetail.standard.rawValue
    @AppStorage("librarySortOrder") private var sortOrderRawValue = SortOrder.newest.rawValue
    @AppStorage("keepRawPhotosForMac") private var keepRawPhotosForMac = false

    @State private var scans: [SavedScan] = []
    @State private var hasLoaded = false
    @State private var loadError: String?
    @State private var searchText = ""
    @State private var showingCapture = false
    @State private var showingLiDARCapture = false
    @State private var showingImporter = false
    @State private var isImporting = false
    @State private var pendingPreview: SavedScan?
    @State private var preview: SavedScan?

    @State private var scanToDelete: SavedScan?
    @State private var scanToRename: SavedScan?
    @State private var renameDraft = ""
    @State private var errorAlert: ErrorAlert?

    init(library: ScanLibrary = ScanLibrary(), incomingImportURL: Binding<URL?> = .constant(nil)) {
        self.library = library
        self._incomingImportURL = incomingImportURL
    }

    private static let importableTypes: [UTType] = {
        var types: [UTType] = [.usdz]
        if let stl = UTType(filenameExtension: "stl") { types.append(stl) }
        if let obj = UTType(filenameExtension: "obj") { types.append(obj) }
        return types
    }()

    private var captureDetail: CaptureDetail {
        CaptureDetail(rawValue: captureDetailRawValue) ?? .standard
    }

    private var captureDetailBinding: Binding<CaptureDetail> {
        Binding(
            get: { captureDetail },
            set: { captureDetailRawValue = $0.rawValue }
        )
    }

    private var sortOrder: SortOrder {
        SortOrder(rawValue: sortOrderRawValue) ?? .newest
    }

    private var sortOrderBinding: Binding<SortOrder> {
        Binding(
            get: { sortOrder },
            set: { sortOrderRawValue = $0.rawValue }
        )
    }

    private var isScanningSupported: Bool {
        #if !targetEnvironment(simulator)
        ObjectScanView.isSupported
        #else
        false
        #endif
    }

    private var displayedScans: [SavedScan] {
        let filtered: [SavedScan]
        let query = searchText.trimmingCharacters(in: .whitespacesAndNewlines)
        if query.isEmpty {
            filtered = scans
        } else {
            filtered = scans.filter { $0.displayName.localizedCaseInsensitiveContains(query) }
        }

        switch sortOrder {
        case .newest:
            return filtered.sorted { $0.date > $1.date }
        case .name:
            return filtered.sorted { $0.displayName.localizedCaseInsensitiveCompare($1.displayName) == .orderedAscending }
        case .largest:
            return filtered.sorted { $0.fileSize > $1.fileSize }
        }
    }

    var body: some View {
        NavigationStack {
            libraryContent
                .navigationTitle("3D Scan")
                .toolbar {
                    if loadError == nil && hasLoaded && !scans.isEmpty {
                        ToolbarItem(placement: .topBarLeading) {
                            Menu {
                                if isScanningSupported {
                                    Section("Capture Detail") {
                                        Picker("Capture detail", selection: captureDetailBinding) {
                                            ForEach(CaptureDetail.allCases) { detail in
                                                Text(detail.title).tag(detail)
                                            }
                                        }
                                        Toggle("Save raw photos for Mac (.full)", isOn: $keepRawPhotosForMac)
                                    }
                                }
                                Section("Sort By") {
                                    Picker("Sort scans", selection: sortOrderBinding) {
                                        ForEach(SortOrder.allCases) { order in
                                            Text(order.title).tag(order)
                                        }
                                    }
                                }
                            } label: {
                                Label("Options", systemImage: "slider.horizontal.3")
                            }
                        }

                        ToolbarItem(placement: .topBarTrailing) {
                            Menu {
                                if isScanningSupported {
                                    Button("Photo Scan (\(captureDetail.title))", systemImage: "viewfinder", action: startScan)
                                    Button("Instant LiDAR Mesh (5s)", systemImage: "square.3.layers.3d", action: startLiDARScan)
                                }
                                Button("Import 3D Model (USDZ, STL, OBJ)", systemImage: "square.and.arrow.down") {
                                    showingImporter = true
                                }
                            } label: {
                                Label("Add scan", systemImage: "plus")
                            } primaryAction: {
                                if isScanningSupported {
                                    startScan()
                                } else {
                                    showingImporter = true
                                }
                            }
                        }
                    }
                }
        }
        .overlay {
            if isImporting {
                ZStack {
                    Color.black.opacity(0.35).ignoresSafeArea()
                    ProgressView("Importing model…")
                        .padding(20)
                        .background(.regularMaterial, in: .rect(cornerRadius: 16))
                }
            }
        }
        .task { await reload() }
        .onChange(of: incomingImportURL) { _, url in
            guard let url else { return }
            incomingImportURL = nil
            importURL(url)
        }
        .fullScreenCover(isPresented: $showingCapture, onDismiss: captureDismissed) {
            #if !targetEnvironment(simulator)
            ObjectScanView(
                library: library,
                detail: captureDetail,
                keepRawPhotosForMac: keepRawPhotosForMac
            ) { scan in
                pendingPreview = scan
            }
            #endif
        }
        .fullScreenCover(isPresented: $showingLiDARCapture, onDismiss: captureDismissed) {
            #if !targetEnvironment(simulator)
            LiDARMeshScanView(library: library) { scan in
                pendingPreview = scan
            }
            #endif
        }
        .fullScreenCover(item: $preview) { scan in
            ScanPreviewView(scan: scan, library: library)
        }
        .fileImporter(
            isPresented: $showingImporter,
            allowedContentTypes: Self.importableTypes,
            allowsMultipleSelection: false
        ) { result in
            handleImport(result)
        }
        .alert(
            "Delete this scan?",
            isPresented: Binding(
                get: { scanToDelete != nil },
                set: { if !$0 { scanToDelete = nil } }
            ),
            presenting: scanToDelete
        ) { scan in
            Button("Delete", role: .destructive) {
                delete(scan)
            }
            Button("Cancel", role: .cancel) {}
        } message: { scan in
            Text("This removes “\(scan.displayName)” from this device.")
        }
        .alert(
            "Rename scan",
            isPresented: Binding(
                get: { scanToRename != nil },
                set: { if !$0 { scanToRename = nil } }
            ),
            presenting: scanToRename
        ) { scan in
            TextField("Scan name", text: $renameDraft)
            Button("Save") {
                rename(scan, to: renameDraft)
            }
            .disabled(ScanLibrary.sanitizeFilename(renameDraft).isEmpty)
            Button("Cancel", role: .cancel) {}
        } message: { _ in
            Text("Used for the saved model and 3MF, STL, or OBJ export filenames.")
        }
        .alert(
            errorAlert?.title ?? "",
            isPresented: Binding(
                get: { errorAlert != nil },
                set: { if !$0 { errorAlert = nil } }
            ),
            presenting: errorAlert
        ) { _ in
            Button("OK", role: .cancel) {}
        } message: { alert in
            Text(alert.message)
        }
    }

    @ViewBuilder
    private var libraryContent: some View {
        if let loadError {
            ContentUnavailableView {
                Label("Couldn’t open scans", systemImage: "exclamationmark.triangle")
            } description: {
                Text(loadError)
            } actions: {
                Button("Try again") {
                    Task { await reload() }
                }
            }
        } else if !hasLoaded {
            ProgressView("Loading scans…")
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .background(Color(uiColor: .systemGroupedBackground))
        } else if scans.isEmpty {
            emptyLibrary
        } else {
            galleryGrid
                .searchable(text: $searchText, prompt: "Search scans")
        }
    }

    private var galleryGrid: some View {
        let columns = [GridItem(.adaptive(minimum: 158, maximum: 220), spacing: 14)]
        return ScrollView {
            VStack(alignment: .leading, spacing: 16) {
                if displayedScans.isEmpty {
                    ContentUnavailableView.search(text: searchText)
                        .padding(.top, 40)
                } else {
                    LazyVGrid(columns: columns, spacing: 14) {
                        ForEach(displayedScans) { scan in
                            ScanCard(scan: scan) {
                                preview = scan
                            }
                            .contextMenu {
                                Button("Open 3D Print Studio", systemImage: "printer.filled.and.paper") {
                                    preview = scan
                                }
                                Button("Rename", systemImage: "pencil") {
                                    beginRename(scan)
                                }
                                ShareLink(
                                    item: scan.url,
                                    preview: SharePreview(scan.displayName, image: Image(systemName: "cube.transparent"))
                                ) {
                                    Label("Share USDZ", systemImage: "square.and.arrow.up")
                                }
                                Divider()
                                Button("Delete", systemImage: "trash", role: .destructive) {
                                    scanToDelete = scan
                                }
                            }
                        }
                    }

                    Text("Stored on this device and excluded from iCloud backups. Tap any scan to repair, adjust QEM resolution, and export 3MF, STL, or OBJ.")
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                        .padding(.top, 4)
                }
            }
            .padding(.horizontal, 16)
            .padding(.vertical, 12)
        }
        .refreshable { await reload() }
        .background(Color(uiColor: .systemGroupedBackground))
    }

    private var emptyLibrary: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 20) {
                ScanIllustration()

                VStack(alignment: .leading, spacing: 6) {
                    Text(isScanningSupported ? "Scan objects for 3D printing" : "Import models for 3D printing")
                        .font(.title2.bold())
                        .accessibilityAddTraits(.isHeader)
                    Text(
                        isScanningSupported
                            ? "Capture physical parts with LiDAR, close holes, flatten bases, tune QEM resolution, and export print-ready 3MF, STL, OBJ, or 2D CAD SVG/DXF."
                            : "Camera scanning requires an iPhone or iPad with LiDAR. You can still import USDZ, STL, or OBJ files here to repair meshes and export 3MF, STL, OBJ, or SVG/DXF."
                    )
                    .foregroundStyle(.secondary)
                }

                // 3-step studio overview strip
                HStack(spacing: 10) {
                    workflowChip(icon: "viewfinder", title: "1. Scan", detail: "LiDAR + Rapid")
                    workflowChip(icon: "wrench.and.screwdriver", title: "2. Repair", detail: "Cut & Close")
                    workflowChip(icon: "printer.filled.and.paper", title: "3. Print", detail: "3MF / STL")
                }

                if isScanningSupported {
                    VStack(alignment: .leading, spacing: 8) {
                        Text("Capture detail")
                            .font(.subheadline.weight(.semibold))
                        Picker("Capture detail", selection: captureDetailBinding) {
                            ForEach(CaptureDetail.allCases) { detail in
                                Text(detail.title).tag(detail)
                            }
                        }
                        .pickerStyle(.segmented)
                        Text(captureDetail.shortSummary)
                            .font(.footnote)
                            .foregroundStyle(.secondary)
                    }
                    .padding(14)
                    .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 16))

                    Button(action: startScan) {
                        Label("Scan object (Photogrammetry)", systemImage: "viewfinder")
                            .font(.headline)
                            .frame(maxWidth: .infinity)
                    }
                    .scanActionStyle()

                    HStack(spacing: 10) {
                        Button(action: startLiDARScan) {
                            Label("Instant LiDAR (5s)", systemImage: "square.3.layers.3d")
                                .font(.subheadline.weight(.semibold))
                                .frame(maxWidth: .infinity)
                        }
                        .scanSecondaryActionStyle()

                        Button {
                            showingImporter = true
                        } label: {
                            Label("Import 3D Model", systemImage: "square.and.arrow.down")
                                .font(.subheadline.weight(.semibold))
                                .frame(maxWidth: .infinity)
                        }
                        .scanSecondaryActionStyle()
                    }
                } else {
                    Button {
                        showingImporter = true
                    } label: {
                        Label("Import 3D Model (USDZ / STL / OBJ)", systemImage: "square.and.arrow.down")
                            .font(.headline)
                            .frame(maxWidth: .infinity)
                    }
                    .scanActionStyle()
                }

                Label("Stored on this device · Excluded from iCloud backups", systemImage: "internaldrive")
                    .font(.footnote)
                    .foregroundStyle(.secondary)
                    .frame(maxWidth: .infinity)
            }
            .frame(maxWidth: 460)
            .padding(.horizontal, 20)
            .padding(.vertical, 16)
            .frame(maxWidth: .infinity)
        }
        .scrollBounceBehavior(.basedOnSize)
        .background(Color(uiColor: .systemGroupedBackground))
    }

    private func workflowChip(icon: String, title: String, detail: String) -> some View {
        VStack(spacing: 4) {
            Image(systemName: icon)
                .font(.subheadline.weight(.semibold))
                .foregroundStyle(.tint)
            Text(title)
                .font(.caption.weight(.semibold))
            Text(detail)
                .font(.caption2)
                .foregroundStyle(.secondary)
        }
        .frame(maxWidth: .infinity)
        .padding(.vertical, 10)
        .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))
    }

    private func startScan() {
        #if !targetEnvironment(simulator)
        if ObjectScanView.isSupported {
            showingCapture = true
            return
        }
        #endif
        errorAlert = ErrorAlert(
            title: "Scanning unavailable",
            message: "Object scanning requires a compatible iPhone or iPad with LiDAR."
        )
    }

    private func startLiDARScan() {
        #if !targetEnvironment(simulator)
        if LiDARMeshScanView.isSupported {
            showingLiDARCapture = true
            return
        }
        #endif
        errorAlert = ErrorAlert(
            title: "LiDAR unavailable",
            message: "Instant LiDAR mesh capture requires an iPhone or iPad with LiDAR."
        )
    }

    private func reload() async {
        let targetLibrary = library
        do {
            let loaded = try await Task.detached(priority: .userInitiated) {
                try targetLibrary.load()
            }.value
            guard !Task.isCancelled else { return }
            scans = loaded
            loadError = nil
            hasLoaded = true
        } catch {
            guard !Task.isCancelled else { return }
            loadError = error.localizedDescription
            hasLoaded = true
        }
    }

    private func captureDismissed() {
        Task {
            await reload()
            if let pending = pendingPreview {
                preview = pending
                pendingPreview = nil
            }
        }
    }

    private func beginRename(_ scan: SavedScan) {
        renameDraft = scan.displayName == "Object scan" ? "" : scan.displayName
        scanToRename = scan
    }

    private func rename(_ scan: SavedScan, to newName: String) {
        let targetLibrary = library
        Task {
            do {
                let updated = try await Task.detached(priority: .userInitiated) {
                    try targetLibrary.rename(scan, to: newName)
                }.value
                ThumbnailCache.shared.migrate(from: scan.url, to: updated.url)
                await reload()
            } catch {
                errorAlert = ErrorAlert(title: "Couldn’t rename scan", message: error.localizedDescription)
            }
        }
    }

    private func delete(_ scan: SavedScan) {
        let targetLibrary = library
        Task {
            do {
                try await Task.detached(priority: .userInitiated) {
                    try targetLibrary.delete(scan)
                }.value
                ThumbnailCache.shared.remove(for: scan.url)
                await reload()
            } catch {
                errorAlert = ErrorAlert(title: "Couldn’t delete scan", message: error.localizedDescription)
            }
        }
    }

    private func handleImport(_ result: Result<[URL], Error>) {
        switch result {
        case .success(let urls):
            guard let sourceURL = urls.first else { return }
            importURL(sourceURL)
        case .failure(let error):
            errorAlert = ErrorAlert(title: "Couldn’t import model", message: error.localizedDescription)
        }
    }

    private func importURL(_ sourceURL: URL) {
        let targetLibrary = library
        isImporting = true
        Task {
            defer { isImporting = false }
            do {
                let imported = try await Task.detached(priority: .userInitiated) {
                    try targetLibrary.importModel(from: sourceURL)
                }.value
                await reload()
                preview = imported
            } catch {
                errorAlert = ErrorAlert(title: "Couldn’t import model", message: error.localizedDescription)
            }
        }
    }

    private enum SortOrder: String, CaseIterable, Identifiable {
        case newest
        case name
        case largest

        var id: String { rawValue }

        var title: String {
            switch self {
            case .newest: "Newest"
            case .name: "Name"
            case .largest: "Largest"
            }
        }
    }

    private struct ErrorAlert: Identifiable {
        let id = UUID()
        let title: String
        let message: String
    }
}

@MainActor
private final class ThumbnailCache {
    static let shared = ThumbnailCache()

    private let cache: NSCache<NSURL, UIImage> = {
        let cache = NSCache<NSURL, UIImage>()
        cache.countLimit = 64
        return cache
    }()

    func image(for url: URL) -> UIImage? {
        cache.object(forKey: url as NSURL)
    }

    func store(_ image: UIImage, for url: URL) {
        cache.setObject(image, forKey: url as NSURL)
    }

    func migrate(from oldURL: URL, to newURL: URL) {
        if let existing = cache.object(forKey: oldURL as NSURL) {
            cache.setObject(existing, forKey: newURL as NSURL)
            cache.removeObject(forKey: oldURL as NSURL)
        }
    }

    func remove(for url: URL) {
        cache.removeObject(forKey: url as NSURL)
    }
}

private struct ScanIllustration: View {
    var body: some View {
        ZStack {
            LinearGradient(
                colors: [
                    Color(red: 0.04, green: 0.11, blue: 0.16),
                    Color(red: 0.02, green: 0.07, blue: 0.11),
                ],
                startPoint: .topLeading,
                endPoint: .bottomTrailing
            )
            RadialGradient(
                colors: [Color(red: 0.06, green: 0.36, blue: 0.42), .clear],
                center: .center,
                startRadius: 5,
                endRadius: 210
            )

            Image(systemName: "viewfinder")
                .font(.system(size: 126, weight: .ultraLight))
                .foregroundStyle(.white.opacity(0.45))

            Image(systemName: "cube.transparent")
                .font(.system(size: 64, weight: .light))
                .foregroundStyle(.mint)
        }
        .frame(height: 184)
        .clipShape(.rect(cornerRadius: 24))
        .overlay(
            RoundedRectangle(cornerRadius: 24)
                .stroke(.white.opacity(0.12), lineWidth: 1)
        )
        .accessibilityHidden(true)
    }
}

private struct ScanCard: View {
    let scan: SavedScan
    let onTap: () -> Void

    @Environment(\.displayScale) private var displayScale
    @State private var thumbnail: UIImage?

    var body: some View {
        Button(action: onTap) {
            VStack(alignment: .leading, spacing: 0) {
                ZStack {
                    LinearGradient(
                        colors: [
                            Color(red: 0.09, green: 0.12, blue: 0.16),
                            Color(red: 0.05, green: 0.07, blue: 0.10),
                        ],
                        startPoint: .top,
                        endPoint: .bottom
                    )
                    if let thumbnail {
                        Image(uiImage: thumbnail)
                            .resizable()
                            .scaledToFit()
                            .padding(10)
                    } else {
                        Image(systemName: "cube.transparent")
                            .font(.system(size: 36, weight: .light))
                            .foregroundStyle(.white.opacity(0.45))
                    }
                }
                .frame(height: 150)
                .frame(maxWidth: .infinity)
                .clipped()

                VStack(alignment: .leading, spacing: 4) {
                    Text(scan.displayName)
                        .font(.subheadline.weight(.semibold))
                        .foregroundStyle(.primary)
                        .lineLimit(1)

                    HStack(spacing: 4) {
                        Text(scan.date, format: .relative(presentation: .named))
                            .lineLimit(1)
                        if scan.fileSize > 0 {
                            Text("·")
                            Text(scan.formattedFileSize)
                                .lineLimit(1)
                        }
                    }
                    .font(.caption)
                    .foregroundStyle(.secondary)
                }
                .padding(12)
            }
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 18))
            .overlay(
                RoundedRectangle(cornerRadius: 18)
                    .stroke(Color.primary.opacity(0.06), lineWidth: 1)
            )
            .clipShape(.rect(cornerRadius: 18))
        }
        .buttonStyle(.plain)
        .accessibilityHint("Opens 3D Print Studio")
        .task(id: scan.url) {
            if let cached = ThumbnailCache.shared.image(for: scan.url) {
                thumbnail = cached
                return
            }

            let requestBox = ThumbnailRequestBox(
                QLThumbnailGenerator.Request(
                    fileAt: scan.url,
                    size: CGSize(width: 180, height: 150),
                    scale: displayScale,
                    representationTypes: .thumbnail
                )
            )

            let generated: UIImage? = await withTaskCancellationHandler {
                try? await QLThumbnailGenerator.shared.generateBestRepresentation(for: requestBox.request).uiImage
            } onCancel: {
                QLThumbnailGenerator.shared.cancel(requestBox.request)
            }

            guard !Task.isCancelled, let generated else { return }
            ThumbnailCache.shared.store(generated, for: scan.url)
            thumbnail = generated
        }
    }
}

private struct ThumbnailRequestBox: @unchecked Sendable {
    let request: QLThumbnailGenerator.Request

    init(_ request: QLThumbnailGenerator.Request) {
        self.request = request
    }
}

#Preview {
    ScanLibraryView()
}
