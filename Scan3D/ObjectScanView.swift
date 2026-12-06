#if !targetEnvironment(simulator)
import AVFoundation
import CoreMotion
import Foundation
import RealityKit
import simd
import SwiftUI
import UIKit

// Capture and reconstruction adapted from Apple's Scanning Objects Using Object Capture sample.
// See AppleObjectCapture-LICENSE.txt.
struct ObjectScanView: View {
    let library: ScanLibrary
    let detail: CaptureDetail
    let keepRawPhotosForMac: Bool
    let onSaved: (SavedScan) -> Void

    init(
        library: ScanLibrary,
        detail: CaptureDetail,
        keepRawPhotosForMac: Bool = false,
        onSaved: @escaping (SavedScan) -> Void
    ) {
        self.library = library
        self.detail = detail
        self.keepRawPhotosForMac = keepRawPhotosForMac
        self.onSaved = onSaved
    }

    @Environment(\.dismiss) private var dismiss
    @Environment(\.openURL) private var openURL
    @State private var phase: Phase = .preparing
    @State private var progress: Double?
    @State private var processingStage: String?
    @State private var estimatedRemainingSeconds: TimeInterval?
    @State private var curationSummary: String?
    @State private var stitchingIncompleteWarning = false
    @State private var isCancelling = false
    @State private var activeWorkspace: URL?
    @State private var preservedPhotoCount = 0
    @State private var currentAttemptID = UUID()
    @State private var runRequest = RunRequest(mode: .fullScan)

    static var isSupported: Bool {
        ObjectCaptureSession.isSupported && PhotogrammetrySession.isSupported
    }

    var body: some View {
        ZStack {
            switch phase {
            case .preparing:
                VStack(spacing: 22) {
                    ProgressView("Opening camera…")
                    Button("Cancel", role: .cancel, action: cancel)
                }
            case .capturing(let session):
                CaptureCameraView(
                    session: session,
                    detail: detail,
                    isCancelling: isCancelling,
                    cancel: cancel
                )
                .preferredColorScheme(.dark)
            case .startingReconstruction, .reconstructing, .saving:
                processingView
            case .failed(let error, let canRetryRebuild):
                failureView(error, canRetryRebuild: canRetryRebuild)
            }
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .background(Color(uiColor: .systemBackground))
        .interactiveDismissDisabled()
        .task(id: runRequest.id) { await runScan(mode: runRequest.mode) }
        .onDisappear {
            cleanupWorkspaceAsync(activeWorkspace)
            activeWorkspace = nil
        }
    }

    private var processingView: some View {
        let isSaving = if case .saving = phase { true } else { false }
        return VStack(spacing: 18) {
            Image(systemName: "cube.transparent")
                .font(.system(size: 48, weight: .light))
                .foregroundStyle(.tint)
                .accessibilityHidden(true)

            Text(isCancelling ? "Cancelling…" : (isSaving ? "Saving scan…" : "Building your model"))
                .font(.title2.bold())
                .accessibilityAddTraits(.isHeader)

            if let progress, !isCancelling, !isSaving {
                ProgressView(value: progress)
                    .accessibilityLabel("Model progress")
                HStack(spacing: 8) {
                    Text("\(Int((progress * 100).rounded()))%")
                        .monospacedDigit()
                    if let eta = formattedETA(estimatedRemainingSeconds) {
                        Text("·")
                        Text(eta)
                    }
                }
                .font(.subheadline)
                .foregroundStyle(.secondary)
            } else {
                ProgressView()
                    .accessibilityLabel(isCancelling ? "Cancelling" : (isSaving ? "Saving" : "Preparing photos"))
            }

            if !isCancelling && !isSaving {
                Text(processingStage ?? "Preparing photos for reconstruction…")
                    .font(.subheadline)
                    .foregroundStyle(.secondary)
                if let curationSummary {
                    Label(curationSummary, systemImage: "sparkles")
                        .font(.caption.weight(.medium))
                        .foregroundStyle(.mint)
                        .multilineTextAlignment(.center)
                }
                if stitchingIncompleteWarning {
                    Label("Some extra angles couldn’t stitch cleanly — continuing with best photos.", systemImage: "exclamationmark.triangle.fill")
                        .font(.caption)
                        .foregroundStyle(.orange)
                        .multilineTextAlignment(.center)
                }
                Text("Keep 3D Scan open while it builds the model on this device.")
                    .font(.footnote)
                    .multilineTextAlignment(.center)
                    .foregroundStyle(.secondary)
                Button("Cancel", role: .cancel, action: cancel)
            }
        }
        .frame(maxWidth: 360)
        .padding(24)
    }

    private func failureView(_ error: Error, canRetryRebuild: Bool) -> some View {
        let scanError = error as? ScanError
        return ContentUnavailableView {
            Label("Couldn’t finish the scan", systemImage: "exclamationmark.triangle")
        } description: {
            Text(Self.friendlyErrorMessage(for: error))
        } actions: {
            if scanError == .cameraDenied,
               let settingsURL = URL(string: UIApplication.openSettingsURLString) {
                Button("Open Settings") { openURL(settingsURL) }
                    .scanActionStyle()
            } else if canRetryRebuild && activeWorkspace != nil {
                Button("Retry build (High Sensitivity)") {
                    startRequest(.retryRebuild(ignoreBoundingBox: false))
                }
                .scanActionStyle()

                Button("Retry without bounding box") {
                    startRequest(.retryRebuild(ignoreBoundingBox: true))
                }
                .scanSecondaryActionStyle()

                Button("Rescan object") {
                    startRequest(.fullScan)
                }
                .padding(.top, 4)
            } else if scanError != .cameraRestricted {
                Button("Try again") {
                    startRequest(.fullScan)
                }
                .scanActionStyle()
            }

            Button("Back to scans") {
                cleanupWorkspaceAsync(activeWorkspace)
                activeWorkspace = nil
                dismiss()
            }
            .padding(.top, 4)
        }
    }

    private func startRequest(_ mode: RunMode) {
        progress = nil
        processingStage = nil
        estimatedRemainingSeconds = nil
        curationSummary = nil
        stitchingIncompleteWarning = false
        isCancelling = false
        phase = .preparing
        runRequest = RunRequest(mode: mode)
    }

    private func runScan(mode: RunMode) async {
        var workspaceToKeepOnFailure: URL?
        var succeeded = false

        do {
            let wasIdleTimerDisabled = UIApplication.shared.isIdleTimerDisabled
            UIApplication.shared.isIdleTimerDisabled = true
            defer { UIApplication.shared.isIdleTimerDisabled = wasIdleTimerDisabled }

            let workspace: URL
            let images: URL
            let checkpoint: URL
            let output: URL

            switch mode {
            case .fullScan:
                cleanupWorkspaceAsync(activeWorkspace)
                activeWorkspace = nil
                preservedPhotoCount = 0

                try await checkCameraAccess()
                try Task.checkCancellation()

                workspace = try library.makeTemporaryWorkspace()
                activeWorkspace = workspace
                workspaceToKeepOnFailure = workspace

                images = workspace.appending(path: "Images", directoryHint: .isDirectory)
                checkpoint = workspace.appending(path: "Checkpoint", directoryHint: .isDirectory)
                output = workspace.appending(path: "Object.usdz")

                try FileManager.default.createDirectory(at: images, withIntermediateDirectories: true)
                try FileManager.default.createDirectory(at: checkpoint, withIntermediateDirectories: true)

                preservedPhotoCount = try await captureImages(in: images, checkpoint: checkpoint)
                try checkUserCancellation()

            case .retryRebuild:
                guard let existing = activeWorkspace else {
                    throw ScanError.interrupted
                }
                workspace = existing
                workspaceToKeepOnFailure = existing
                images = workspace.appending(path: "Images", directoryHint: .isDirectory)
                checkpoint = workspace.appending(path: "Checkpoint", directoryHint: .isDirectory)
                output = workspace.appending(path: "Object.usdz")
                try? FileManager.default.removeItem(at: output)
            }

            // Dismantle ObjectCaptureView and give ARSession/Metal time to release GPU heaps
            // before PhotogrammetrySession allocates reconstruction buffers.
            progress = nil
            estimatedRemainingSeconds = nil
            curationSummary = nil
            stitchingIncompleteWarning = false
            processingStage = "Scoring photo sharpness & angles…"
            let cancelHandle = ReconstructionCancelHandle()
            phase = .startingReconstruction(cancelHandle)
            await Task.yield()
            try? await Task.sleep(for: .milliseconds(250))
            try checkUserCancellation()

            let model: URL
            switch mode {
            case .fullScan:
                let targetDetail = detail
                let curation = await Task.detached(priority: .userInitiated) {
                    FrameCurator.curateCaptureDirectory(imagesDirectory: images, detail: targetDetail)
                }.value
                try checkUserCancellation()
                curationSummary = curation.summaryBadge
                processingStage = "Preparing photos…"

                model = try await reconstruct(
                    from: curation.inputDirectory,
                    fallbackUnprunedImages: curation.didPrune ? images : nil,
                    checkpoint: checkpoint,
                    output: output,
                    forceHighSensitivity: false,
                    ignoreBoundingBox: false,
                    allowCheckpoint: !curation.didPrune,
                    cancelHandle: cancelHandle
                )
            case .retryRebuild(let ignoreBox):
                processingStage = "Preparing photos…"
                model = try await reconstruct(
                    from: images,
                    fallbackUnprunedImages: nil,
                    checkpoint: checkpoint,
                    output: output,
                    forceHighSensitivity: true,
                    ignoreBoundingBox: ignoreBox,
                    allowCheckpoint: false,
                    cancelHandle: cancelHandle
                )
            }
            try checkUserCancellation()

            phase = .saving
            let saved = try await saveModelOffMainActor(model)
            if keepRawPhotosForMac {
                let targetLib = library
                await Task.detached(priority: .utility) {
                    targetLib.attachRawCapture(imagesFolder: images, to: saved)
                }.value
            }
            succeeded = true
            cleanupWorkspaceAsync(workspace)
            activeWorkspace = nil
            onSaved(saved)
            dismiss()
        } catch {
            if Task.isCancelled { return }
            if isCancelling {
                cleanupWorkspaceAsync(activeWorkspace)
                activeWorkspace = nil
                dismiss()
            } else if error is CancellationError {
                let canRetry = (workspaceToKeepOnFailure != nil && preservedPhotoCount > 0)
                phase = .failed(ScanError.interrupted, canRetryRebuild: canRetry)
            } else {
                let canRetry = (workspaceToKeepOnFailure != nil && preservedPhotoCount > 0 && !succeeded)
                phase = .failed(error, canRetryRebuild: canRetry)
            }
        }
    }

    private func cleanupWorkspaceAsync(_ url: URL?) {
        guard let url else { return }
        Task.detached(priority: .utility) {
            try? FileManager.default.removeItem(at: url)
        }
    }

    private func checkCameraAccess() async throws {
        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized:
            return
        case .notDetermined:
            let granted = await AVCaptureDevice.requestAccess(for: .video)
            if !granted { throw ScanError.cameraDenied }
        case .restricted:
            throw ScanError.cameraRestricted
        case .denied:
            throw ScanError.cameraDenied
        @unknown default:
            throw ScanError.cameraDenied
        }
    }

    private func captureImages(in images: URL, checkpoint: URL) async throws -> Int {
        let session = ObjectCaptureSession()
        let updates = session.stateUpdates

        var configuration = ObjectCaptureSession.Configuration()
        configuration.checkpointDirectory = checkpoint
        configuration.isOverCaptureEnabled = detail.isOverCaptureEnabled
        session.isAutoCaptureEnabled = true
        session.shouldPlayHaptics = true
        session.start(imagesDirectory: images, configuration: configuration)
        if case .failed(let error) = session.state { throw error }

        phase = .capturing(session)
        defer {
            switch session.state {
            case .completed, .failed: break
            default: session.cancel()
            }
        }

        // Check if session already reached a terminal state before iterator creation.
        switch session.state {
        case .completed: return session.numberOfShotsTaken
        case .failed(let error): throw error
        default: break
        }

        return try await withTaskCancellationHandler {
            for await state in updates {
                try Task.checkCancellation()
                switch state {
                case .completed:
                    return session.numberOfShotsTaken
                case .failed(let error):
                    throw error
                default:
                    break
                }
            }
            try Task.checkCancellation()
            throw ScanError.interrupted
        } onCancel: {
            Task { @MainActor in
                switch session.state {
                case .completed, .failed: break
                default: session.cancel()
                }
            }
        }
    }

    private func reconstruct(
        from images: URL,
        fallbackUnprunedImages: URL?,
        checkpoint: URL,
        output: URL,
        forceHighSensitivity: Bool,
        ignoreBoundingBox: Bool,
        allowCheckpoint: Bool,
        cancelHandle: ReconstructionCancelHandle
    ) async throws -> URL {
        phase = .reconstructing(cancelHandle)
        let firstAttempt = UUID()
        currentAttemptID = firstAttempt

        let useHighOnFirst = forceHighSensitivity || detail.usesHighFeatureSensitivity
        // Avoid passing a `.normal` checkpoint alongside `.high` feature sensitivity, curated subsets, or manual retry.
        let useCheckpointOnFirst = allowCheckpoint && !forceHighSensitivity && !useHighOnFirst && !ignoreBoundingBox

        do {
            return try await Self.runPhotogrammetryOffMainActor(
                images: images,
                checkpoint: checkpoint,
                output: output,
                highFeatureSensitivity: useHighOnFirst,
                useCheckpoint: useCheckpointOnFirst,
                ignoreBoundingBox: ignoreBoundingBox,
                cancelHandle: cancelHandle,
                onUpdate: { update in
                    Task { @MainActor in
                        guard self.currentAttemptID == firstAttempt else { return }
                        self.applyProgressUpdate(update)
                    }
                }
            )
        } catch {
            // If alignment fails on pass 1 (e.g. Error 6), automatically retry once with high sensitivity
            // on the full unpruned capture set (after giving GPU/ANE buffers a moment to free).
            guard !forceHighSensitivity, !Task.isCancelled, !isCancelling, !cancelHandle.isCancelled else {
                throw error
            }
            guard Self.isAlignmentError(error) else { throw error }

            let retryAttempt = UUID()
            currentAttemptID = retryAttempt
            progress = nil
            estimatedRemainingSeconds = nil
            curationSummary = nil
            stitchingIncompleteWarning = false
            processingStage = "Retrying alignment with high sensitivity…"
            try? FileManager.default.removeItem(at: output)
            await Task.yield()
            try? await Task.sleep(for: .milliseconds(250))
            try checkUserCancellation()

            return try await Self.runPhotogrammetryOffMainActor(
                images: fallbackUnprunedImages ?? images,
                checkpoint: checkpoint,
                output: output,
                highFeatureSensitivity: true,
                useCheckpoint: false,
                ignoreBoundingBox: false,
                cancelHandle: cancelHandle,
                onUpdate: { update in
                    Task { @MainActor in
                        guard self.currentAttemptID == retryAttempt else { return }
                        self.applyProgressUpdate(update)
                    }
                }
            )
        }
    }

    private func applyProgressUpdate(_ update: ProgressUpdate) {
        if let value = update.progress {
            progress = value
        }
        if let stage = update.stage {
            processingStage = stage
        }
        if let eta = update.estimatedRemaining {
            estimatedRemainingSeconds = eta
        }
        if update.stitchingIncomplete {
            stitchingIncompleteWarning = true
        }
    }

    private nonisolated static func isAlignmentError(_ error: Error) -> Bool {
        var current: NSError? = error as NSError
        while let err = current {
            if (err.domain.contains("PhotogrammetrySession") || err.domain.contains("CorePhotogrammetry")) && err.code == 6 {
                return true
            }
            current = err.userInfo[NSUnderlyingErrorKey] as? NSError
        }
        return false
    }

    private nonisolated static func runPhotogrammetryOffMainActor(
        images: URL,
        checkpoint: URL,
        output: URL,
        highFeatureSensitivity: Bool,
        useCheckpoint: Bool,
        ignoreBoundingBox: Bool,
        cancelHandle: ReconstructionCancelHandle,
        onUpdate: @escaping @Sendable (ProgressUpdate) -> Void
    ) async throws -> URL {
        var configuration = useCheckpoint
            ? PhotogrammetrySession.Configuration(checkpointDirectory: checkpoint)
            : PhotogrammetrySession.Configuration()
        configuration.featureSensitivity = highFeatureSensitivity ? .high : .normal
        configuration.sampleOrdering = .unordered
        configuration.ignoreBoundingBox = ignoreBoundingBox

        let session = try PhotogrammetrySession(input: images, configuration: configuration)
        let outputs = session.outputs
        cancelHandle.register(session)

        if cancelHandle.isCancelled {
            session.cancel()
            throw CancellationError()
        }

        try session.process(requests: [.modelFile(url: output, detail: .reduced)])
        defer {
            cancelHandle.clear()
            if session.isProcessing { session.cancel() }
        }

        return try await withTaskCancellationHandler {
            var model: URL?
            var requestError: Error?

            for try await update in outputs {
                try Task.checkCancellation()
                switch update {
                case .requestProgress(_, let fraction):
                    if fraction.isFinite {
                        onUpdate(ProgressUpdate(progress: min(max(fraction, 0), 1)))
                    }
                case .requestProgressInfo(_, let info):
                    let stageText = info.processingStage.map { Self.stageLabel(for: $0) }
                    let eta = info.estimatedRemainingTime.flatMap { $0.isFinite && $0 > 1 ? $0 : nil }
                    onUpdate(ProgressUpdate(stage: stageText, estimatedRemaining: eta))
                case .stitchingIncomplete:
                    onUpdate(ProgressUpdate(stitchingIncomplete: true))
                case .requestComplete(_, .modelFile(let url)):
                    model = url
                case .requestError(_, let error):
                    requestError = error
                case .processingComplete:
                    if cancelHandle.isCancelled { throw CancellationError() }
                    if let requestError { throw requestError }
                    guard let model else { throw ScanError.noModel }
                    return model
                case .processingCancelled:
                    throw CancellationError()
                default:
                    break
                }
            }

            if cancelHandle.isCancelled { throw CancellationError() }
            throw requestError ?? ScanError.interrupted
        } onCancel: {
            cancelHandle.cancel()
        }
    }

    private nonisolated func saveModelOffMainActor(_ model: URL) async throws -> SavedScan {
        try library.save(modelAt: model)
    }

    private func formattedETA(_ seconds: TimeInterval?) -> String? {
        guard let seconds, seconds.isFinite, seconds >= 2 else { return nil }
        let rounded = Int(seconds.rounded())
        if rounded < 60 {
            return "~\(rounded)s left"
        }
        let mins = rounded / 60
        let secs = rounded % 60
        return secs > 5 ? "~\(mins)m \(secs)s left" : "~\(mins)m left"
    }

    private nonisolated static func stageLabel(for stage: PhotogrammetrySession.Output.ProcessingStage) -> String {
        switch stage {
        case .preProcessing: "Preparing images…"
        case .imageAlignment: "Aligning camera angles…"
        case .pointCloudGeneration: "Building 3D point cloud…"
        case .meshGeneration: "Generating printable mesh…"
        case .textureMapping: "Mapping surface textures…"
        case .optimization: "Optimizing model…"
        @unknown default: "Building model…"
        }
    }

    private static func friendlyErrorMessage(for error: Error) -> String {
        if let scanError = error as? ScanError {
            return scanError.localizedDescription
        }
        if let captureError = error as? ObjectCaptureSession.Error {
            switch captureError {
            case .insufficientStorage(let requiredBytes):
                let size = ByteCountFormatter.string(fromByteCount: requiredBytes, countStyle: .file)
                return "Not enough free storage to scan. Free up at least \(size) and try again."
            case .sensorFailed:
                return "The camera or LiDAR sensor stopped responding. Try scanning again."
            case .trackingFailed:
                return "Lost spatial tracking of the object. Keep the object well-lit and move slowly."
            case .directoryNotEmpty:
                return "Couldn’t prepare temporary scan storage. Try again."
            case .cancelled:
                return "The scan was cancelled."
            @unknown default:
                return captureError.localizedDescription
            }
        }
        if let photoError = error as? PhotogrammetrySession.Error {
            switch photoError {
            case .insufficientStorage(let requiredBytes):
                let size = ByteCountFormatter.string(fromByteCount: requiredBytes, countStyle: .file)
                return "Not enough free storage to build the model. Free up at least \(size) and try again."
            case .invalidImages:
                return "Not enough usable photos to build a 3D model. Try better lighting and more angles."
            case .invalidOutput:
                return "Couldn’t write the 3D model file. Try again."
            @unknown default:
                return photoError.localizedDescription
            }
        }
        if isAlignmentError(error) {
            return "Couldn’t align the photos into a 3D model. Your photos are still saved — try retrying without the bounding box, or rescan with a full 360° orbit in bright light."
        }
        return error.localizedDescription
    }

    private func checkUserCancellation() throws {
        try Task.checkCancellation()
        if isCancelling { throw CancellationError() }
    }

    private func cancel() {
        guard !isCancelling else { return }
        switch phase {
        case .capturing(let session):
            isCancelling = true
            session.cancel()
            // Safety escape in case RealityKit stalls in `.initializing` without emitting a state update.
            Task {
                try? await Task.sleep(for: .seconds(2.5))
                if isCancelling {
                    cleanupWorkspaceAsync(activeWorkspace)
                    activeWorkspace = nil
                    dismiss()
                }
            }
        case .startingReconstruction(let handle), .reconstructing(let handle):
            isCancelling = true
            handle.cancel()
        case .saving:
            break
        case .preparing, .failed:
            cleanupWorkspaceAsync(activeWorkspace)
            activeWorkspace = nil
            dismiss()
        }
    }

    private struct RunRequest {
        let id = UUID()
        let mode: RunMode
    }

    private enum RunMode {
        case fullScan
        case retryRebuild(ignoreBoundingBox: Bool)
    }

    private struct ProgressUpdate: Sendable {
        var progress: Double?
        var stage: String?
        var estimatedRemaining: TimeInterval?
        var stitchingIncomplete: Bool = false
    }

    private enum Phase {
        case preparing
        case capturing(ObjectCaptureSession)
        case startingReconstruction(ReconstructionCancelHandle)
        case reconstructing(ReconstructionCancelHandle)
        case saving
        case failed(Error, canRetryRebuild: Bool)
    }

    private enum ScanError: LocalizedError, Equatable {
        case cameraDenied
        case cameraRestricted
        case interrupted
        case noModel

        var errorDescription: String? {
            switch self {
            case .cameraDenied:
                "Allow camera access in Settings, then start a new scan."
            case .cameraRestricted:
                "Camera access is restricted on this device and can’t be changed in Settings."
            case .interrupted:
                "The scan was interrupted before finishing. Keep 3D Scan open and try again."
            case .noModel:
                "A 3D model couldn’t be built. Try a well-lit object with more visible texture."
            }
        }
    }
}

private final class ReconstructionCancelHandle: @unchecked Sendable {
    private let lock = NSLock()
    private var cancelled = false
    private var session: PhotogrammetrySession?

    var isCancelled: Bool {
        lock.withLock { cancelled }
    }

    func register(_ session: PhotogrammetrySession) {
        let shouldCancelImmediately: Bool = lock.withLock {
            self.session = session
            return cancelled
        }
        if shouldCancelImmediately {
            session.cancel()
        }
    }

    func cancel() {
        let activeSession: PhotogrammetrySession? = lock.withLock {
            cancelled = true
            return session
        }
        activeSession?.cancel()
    }

    func clear() {
        lock.withLock {
            session = nil
        }
    }
}

/// Streams 30 Hz 6-DOF `CMDeviceMotion` into `CaptureMotionEngine` for blur-free stability gating
/// and real-time 36-sector (10°) 360° angular coverage tracking.
@MainActor
@Observable
private final class CaptureMotionController {
    private let manager = CMMotionManager()
    private var engine = CaptureMotionEngine()

    var coveredSectors: [Bool] = Array(repeating: false, count: CaptureMotionEngine.sectorCount)
    var currentSector: Int = 0
    var coverageFraction: Double = 0
    var isSteady: Bool = true

    func start(config: CaptureMotionEngine.TriggerConfig) {
        guard manager.isDeviceMotionAvailable, !manager.isDeviceMotionActive else { return }
        engine.reset()
        syncPublished(config: config)
        manager.deviceMotionUpdateInterval = 1.0 / 30.0
        manager.startDeviceMotionUpdates(using: .xArbitraryZVertical)
    }

    func stop() {
        if manager.isDeviceMotionActive {
            manager.stopDeviceMotionUpdates()
        }
        engine.reset()
    }

    func poll(config: CaptureMotionEngine.TriggerConfig) {
        guard let motion = manager.deviceMotion else { return }
        let q = motion.attitude.quaternion
        let r = motion.rotationRate
        let a = motion.userAcceleration
        let sample = CaptureMotionEngine.IMUSample(
            attitude: simd_quatd(ix: q.x, iy: q.y, iz: q.z, r: q.w),
            angularSpeedRadPerSec: sqrt(r.x * r.x + r.y * r.y + r.z * r.z),
            linearAccelG: sqrt(a.x * a.x + a.y * a.y + a.z * a.z),
            timestamp: Date.now.timeIntervalSinceReferenceDate
        )
        engine.update(with: sample)
        syncPublished(config: config)
    }

    func markShotCaptured() {
        engine.markShotCaptured(at: Date.now.timeIntervalSinceReferenceDate)
        coveredSectors = engine.coveredSectors
        coverageFraction = engine.coverageFraction
    }

    func resetForNewPass() {
        engine.resetSectorsForNewPass()
        coveredSectors = engine.coveredSectors
        coverageFraction = engine.coverageFraction
    }

    func shouldTriggerShot(config: CaptureMotionEngine.TriggerConfig) -> Bool {
        engine.shouldTriggerShot(at: Date.now.timeIntervalSinceReferenceDate, config: config)
    }

    private func syncPublished(config: CaptureMotionEngine.TriggerConfig) {
        coveredSectors = engine.coveredSectors
        currentSector = engine.currentSector
        coverageFraction = engine.coverageFraction
        isSteady = engine.isSteady(config: config)
    }
}

private struct CoverageRingHUD: View {
    let coveredSectors: [Bool]
    let currentSector: Int
    let isSteady: Bool
    let coveragePercent: Int

    var body: some View {
        ZStack {
            Canvas { ctx, size in
                let center = CGPoint(x: size.width * 0.5, y: size.height * 0.5)
                let radius = min(size.width, size.height) * 0.42
                let total = max(1, coveredSectors.count)
                let step = (2.0 * Double.pi) / Double(total)

                for i in 0..<total {
                    let startA = Double(i) * step - Double.pi * 0.5
                    let endA = startA + step * 0.72
                    var path = Path()
                    path.addArc(
                        center: center,
                        radius: radius,
                        startAngle: .radians(startA),
                        endAngle: .radians(endA),
                        clockwise: false
                    )
                    let isCur = (i == currentSector)
                    let isCovered = coveredSectors[i]
                    let color: Color = isCur
                        ? (isSteady ? .cyan : .orange)
                        : (isCovered ? .mint : .white.opacity(0.22))
                    ctx.stroke(path, with: .color(color), style: StrokeStyle(lineWidth: isCur ? 5 : 3.5, lineCap: .round))
                }
            }
            VStack(spacing: 0) {
                Text("\(coveragePercent)%")
                    .font(.system(size: 11, weight: .bold, design: .rounded).monospacedDigit())
                Text(isSteady ? "360°" : "Hold")
                    .font(.system(size: 8, weight: .semibold))
                    .foregroundStyle(isSteady ? .mint : .orange)
            }
        }
        .frame(width: 54, height: 54)
        .background(.black.opacity(0.55), in: .circle)
        .overlay(Circle().stroke(.white.opacity(0.18), lineWidth: 1))
        .accessibilityLabel("360 degree coverage \(coveragePercent) percent")
    }
}

private struct CaptureCameraView: View {
    let session: ObjectCaptureSession
    let detail: CaptureDetail
    let isCancelling: Bool
    let cancel: () -> Void

    @State private var detectionFailed = false
    @State private var rapidCaptureEnabled = true
    @State private var showPointCloudPreview = false
    @State private var isTorchOn = false
    @State private var passNumber = 1
    @State private var isFlippingForBottom = false
    @State private var showingEarlyBuildConfirm = false
    @State private var isFinishingTapPending = false

    @State private var lastShotDate = Date.distantPast
    @State private var shotPulse = false
    @State private var shotPulseTask: Task<Void, Never>?
    @State private var motionController = CaptureMotionController()

    private var triggerConfig: CaptureMotionEngine.TriggerConfig {
        CaptureMotionEngine.TriggerConfig.forDetail(detail)
    }

    var body: some View {
        ZStack {
            ObjectCaptureView(session: session)
                .ignoresSafeArea()

            VStack(spacing: 10) {
                topBar

                if let warning = activeBannerWarning {
                    HStack(spacing: 6) {
                        Image(systemName: warning.icon)
                        Text(warning.text)
                    }
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(.white)
                    .padding(.horizontal, 14)
                    .padding(.vertical, 8)
                    .background(warning.tint.opacity(0.88), in: .capsule)
                    .transition(.opacity.combined(with: .move(edge: .top)))
                    .padding(.horizontal, 20)
                }

                Spacer()

                if session.state == .capturing {
                    HStack(alignment: .bottom) {
                        CoverageRingHUD(
                            coveredSectors: motionController.coveredSectors,
                            currentSector: motionController.currentSector,
                            isSteady: motionController.isSteady,
                            coveragePercent: Int((motionController.coverageFraction * 100).rounded())
                        )
                        Spacer()
                        if showPointCloudPreview && session.numberOfShotsTaken > 0 {
                            ObjectCapturePointCloudView(session: session)
                                .showShotLocations(true)
                                .frame(width: 152, height: 152)
                                .background(.black.opacity(0.65), in: .rect(cornerRadius: 18))
                                .overlay(
                                    RoundedRectangle(cornerRadius: 18)
                                        .stroke(.white.opacity(0.25), lineWidth: 1)
                                )
                                .overlay(alignment: .topLeading) {
                                    Text("Coverage")
                                        .font(.caption2.weight(.semibold))
                                        .padding(.horizontal, 8)
                                        .padding(.vertical, 4)
                                        .background(.black.opacity(0.55), in: .capsule)
                                        .padding(8)
                                }
                                .transition(.scale.combined(with: .opacity))
                        }
                    }
                    .padding(.horizontal, 20)
                }

                VStack(spacing: 10) {
                    controls
                }
                .multilineTextAlignment(.center)
                .frame(maxWidth: 420)
                .padding(.horizontal, 24)
                .padding(.bottom, 14)
                .frame(maxWidth: .infinity)
                .background(alignment: .bottom) {
                    LinearGradient(colors: [.clear, .black.opacity(0.92)], startPoint: .top, endPoint: .bottom)
                        .padding(.top, -36)
                        .ignoresSafeArea(edges: .bottom)
                        .allowsHitTesting(false)
                }
            }
            .foregroundStyle(.white)
            .animation(.easeInOut(duration: 0.2), value: activeBannerWarning?.text)
            .animation(.easeInOut(duration: 0.2), value: showPointCloudPreview)
        }
        .onAppear { motionController.start(config: triggerConfig) }
        .onDisappear {
            setTorch(false)
            shotPulseTask?.cancel()
            motionController.stop()
        }
        .onChange(of: session.state) { _, newState in
            if newState != .ready {
                detectionFailed = false
            }
            if newState == .capturing {
                isFlippingForBottom = false
                lastShotDate = .now
                motionController.markShotCaptured()
            }
            if newState != .capturing {
                isFinishingTapPending = false
            }
        }
        .onChange(of: session.isPaused) { _, paused in
            if !paused {
                lastShotDate = .now
                motionController.markShotCaptured()
            }
        }
        .onChange(of: session.numberOfShotsTaken) { _, _ in
            lastShotDate = .now
            motionController.markShotCaptured()
            shotPulseTask?.cancel()
            withAnimation(.easeOut(duration: 0.12)) { shotPulse = true }
            shotPulseTask = Task {
                try? await Task.sleep(for: .milliseconds(160))
                guard !Task.isCancelled else { return }
                withAnimation(.easeIn(duration: 0.14)) { shotPulse = false }
            }
        }
        .alert("Build before finishing 360° pass?", isPresented: $showingEarlyBuildConfirm) {
            Button("Build anyway") { triggerFinish() }
            Button("Keep scanning", role: .cancel) {}
        } message: {
            Text("Completing a full 360° orbit gives much cleaner 3D-printable geometry and prevents alignment failures.")
        }
        // 6-DOF IMU stability + 36-sector (10°) angular-bin capture controller:
        // Snaps immediately (~280 ms) upon entering an uncovered 10° sector while steady,
        // blocks shutter during fast swings (preventing motion blur), and suppresses redundant angles.
        .task(id: RapidLoopKey(isCapturing: session.state == .capturing, rapidEnabled: rapidCaptureEnabled)) {
            guard session.state == .capturing else { return }
            let pollInterval = Duration.milliseconds(100)
            let config = triggerConfig

            while !Task.isCancelled && session.state == .capturing {
                try? await Task.sleep(for: pollInterval)
                guard !Task.isCancelled, session.state == .capturing else { break }

                motionController.poll(config: config)

                guard rapidCaptureEnabled else { continue }
                guard !isCancelling, !session.isPaused, !isFinishingTapPending else { continue }
                guard session.numberOfShotsTaken < session.maximumNumberOfInputImages else { continue }
                guard session.canRequestImageCapture, session.cameraTracking == .normal else { continue }

                let feedback = session.feedback
                let blocked = feedback.contains(.movingTooFast)
                    || feedback.contains(.outOfFieldOfView)
                    || feedback.contains(.environmentTooDark)
                    || feedback.contains(.environmentLowLight)
                    || feedback.contains(.objectTooClose)
                    || feedback.contains(.objectTooFar)
                    || feedback.contains(.objectNotDetected)
                    || feedback.contains(.overCapturing)
                guard !blocked else { continue }

                if motionController.shouldTriggerShot(config: config) {
                    lastShotDate = .now
                    motionController.markShotCaptured()
                    session.requestImageCapture()
                }
            }
        }
    }

    private var topBar: some View {
        HStack(spacing: 8) {
            closeButton
                .disabled(isCancelling || session.state == .finishing || session.state == .completed)

            Spacer()

            Button {
                isTorchOn.toggle()
                setTorch(isTorchOn)
            } label: {
                Image(systemName: isTorchOn ? "flashlight.on.fill" : "flashlight.off.fill")
                    .font(.caption.weight(.semibold))
                    .frame(width: 32, height: 32)
                    .background(isTorchOn ? AnyShapeStyle(.yellow.opacity(0.9)) : AnyShapeStyle(.ultraThinMaterial), in: .circle)
                    .foregroundStyle(isTorchOn ? .black : .white)
            }
            .accessibilityLabel(isTorchOn ? "Turn flashlight off" : "Turn flashlight on")

            if session.state == .capturing {
                Button {
                    showPointCloudPreview.toggle()
                } label: {
                    Label("3D", systemImage: "cube.transparent")
                        .font(.caption.weight(.semibold))
                        .padding(.horizontal, 11)
                        .padding(.vertical, 7)
                        .background(
                            showPointCloudPreview ? AnyShapeStyle(.tint.opacity(0.85)) : AnyShapeStyle(.ultraThinMaterial),
                            in: .capsule
                        )
                }
                .accessibilityLabel(showPointCloudPreview ? "Hide live 3D coverage" : "Show live 3D coverage")

                Button {
                    rapidCaptureEnabled.toggle()
                } label: {
                    Label(rapidCaptureEnabled ? "Rapid" : "Auto", systemImage: rapidCaptureEnabled ? "bolt.fill" : "camera.metering.center.weighted")
                        .font(.caption.weight(.semibold))
                        .padding(.horizontal, 11)
                        .padding(.vertical, 7)
                        .background(
                            rapidCaptureEnabled ? AnyShapeStyle(.mint.opacity(0.32)) : AnyShapeStyle(.ultraThinMaterial),
                            in: .capsule
                        )
                }
                .accessibilityLabel(rapidCaptureEnabled ? "Rapid capture enabled" : "Auto capture only")

                Button {
                    session.pause()
                } label: {
                    Image(systemName: "pause.fill")
                        .font(.caption.weight(.semibold))
                        .frame(width: 32, height: 32)
                        .background(.ultraThinMaterial, in: .circle)
                }
                .accessibilityLabel("Pause scan")
            } else {
                Text(detail.title)
                    .font(.caption.weight(.semibold))
                    .foregroundStyle(.white.opacity(0.85))
                    .padding(.horizontal, 10)
                    .padding(.vertical, 5)
                    .background(.black.opacity(0.45), in: .capsule)
            }
        }
        .padding(.horizontal, 20)
        .padding(.top, 8)
    }

    @ViewBuilder
    private var closeButton: some View {
        let button = Button("Cancel scan", systemImage: "xmark", role: .cancel, action: cancel)
            .labelStyle(.iconOnly)
            .buttonBorderShape(.circle)
            .controlSize(.large)
        if #available(iOS 26, *) {
            button.buttonStyle(.glass)
        } else {
            button.buttonStyle(.bordered)
        }
    }

    @ViewBuilder
    private var controls: some View {
        if isCancelling {
            ProgressView("Cancelling…")
        } else if session.isPaused {
            pausedControls
        } else {
            switch session.state {
            case .initializing:
                ProgressView("Getting the camera ready…")
            case .ready:
                readyControls
            case .detecting:
                Text("Check the outline").font(.title3.bold())
                Text("Tighten the box closely around the object you want to print.")
                    .font(.subheadline)
                Button("Start capture") { session.startCapturing() }
                    .scanActionStyle()
                Button("Reset box") { session.resetDetection() }
                    .padding(.vertical, 6)
            case .capturing:
                captureControls
            case .finishing, .completed:
                ProgressView("Saving photos…")
            case .failed:
                EmptyView()
            @unknown default:
                ProgressView()
            }
        }
    }

    private var pausedControls: some View {
        let shots = session.numberOfShotsTaken
        let canFinish = shots >= detail.minimumShots
        return VStack(spacing: 10) {
            Text("Scan paused · \(shots) photos").font(.title3.bold())
            Text("Point the camera back at your object to resume.")
                .font(.subheadline)
            Button("Resume scan") { session.resume() }
                .scanActionStyle()
            if canFinish {
                Button("Build model now") { triggerFinish() }
                    .font(.subheadline.weight(.semibold))
                    .padding(.vertical, 6)
            }
        }
    }

    private var readyControls: some View {
        let canDetect = session.cameraTracking == .normal && !session.feedback.contains(.environmentTooDark)
        return VStack(spacing: 10) {
            if isFlippingForBottom {
                Text("Flip object for bottom").font(.title3.bold())
                Text("\(session.numberOfShotsTaken) photos saved · Turn the object so its underside faces up, then tap Detect object.")
                    .font(.subheadline)
            } else {
                Text("Frame the object").font(.title3.bold())
                Text(
                    detectionFailed || session.feedback.contains(.objectNotDetected)
                        ? "Hold still with the object centred in bright light, then try again."
                        : "Centre a well-lit object with visible texture on a clear surface."
                )
                .font(.subheadline)
            }

            Button("Detect object") {
                detectionFailed = !session.startDetecting()
            }
            .scanActionStyle()
            .disabled(!canDetect)
        }
    }

    private var captureControls: some View {
        let shots = session.numberOfShotsTaken
        let passCompleted = session.userCompletedScanPass
        let hasRoomForMorePhotos = shots < session.maximumNumberOfInputImages
        let canFinish = shots >= detail.minimumShots && !isFinishingTapPending
        let canFlip = passCompleted && hasRoomForMorePhotos && !session.feedback.contains(.objectNotFlippable)

        return VStack(spacing: 10) {
            HStack(spacing: 10) {
                Circle()
                    .fill(shotPulse ? .mint : .white.opacity(0.35))
                    .frame(width: 8, height: 8)
                    .scaleEffect(shotPulse ? 1.5 : 1.0)
                    .accessibilityHidden(true)

                Text(shots < detail.recommendedShots
                    ? "\(shots) / \(detail.recommendedShots) photos"
                    : "\(shots) photos")
                    .font(.headline.monospacedDigit())

                if passCompleted {
                    Label("360° pass done", systemImage: "checkmark.circle.fill")
                        .font(.caption.weight(.semibold))
                        .foregroundStyle(.mint)
                } else if passNumber > 1 {
                    Text("Pass \(passNumber)")
                        .font(.caption.weight(.semibold))
                        .foregroundStyle(.white.opacity(0.8))
                }
            }

            Text(steadyCaptureInstruction(shots: shots, passCompleted: passCompleted, hasRoomForMorePhotos: hasRoomForMorePhotos))
                .font(.subheadline)
                .foregroundStyle(.white.opacity(0.88))

            HStack(spacing: 12) {
                if hasRoomForMorePhotos {
                    Button {
                        lastShotDate = .now
                        motionController.markShotCaptured()
                        UIImpactFeedbackGenerator(style: .light).impactOccurred()
                        session.requestImageCapture()
                    } label: {
                        Image(systemName: "camera.aperture")
                            .font(.title3.weight(.semibold))
                            .frame(width: 50, height: 50)
                            .background(.ultraThinMaterial, in: .circle)
                    }
                    .disabled(!session.canRequestImageCapture || isFinishingTapPending)
                    .opacity(session.canRequestImageCapture ? 1.0 : 0.45)
                    .accessibilityLabel("Snap photo now")
                }

                if passCompleted {
                    Button("Build model") { triggerFinish() }
                        .scanActionStyle()
                        .disabled(!canFinish)
                } else {
                    Button("Build model") {
                        showingEarlyBuildConfirm = true
                    }
                    .scanSecondaryActionStyle()
                    .disabled(!canFinish)
                }
            }

            if passCompleted && hasRoomForMorePhotos {
                HStack(spacing: 16) {
                    Button(passNumber == 1 ? "Scan higher angle" : "Add another angle") {
                        passNumber += 1
                        lastShotDate = .now
                        motionController.resetForNewPass()
                        motionController.markShotCaptured()
                        session.beginNewScanPass()
                    }
                    if canFlip {
                        Button("Flip for bottom") {
                            passNumber += 1
                            isFlippingForBottom = true
                            lastShotDate = .now
                            motionController.resetForNewPass()
                            motionController.markShotCaptured()
                            session.beginNewScanPassAfterFlip()
                        }
                    }
                }
                .font(.subheadline.weight(.medium))
                .padding(.vertical, 4)
            }
        }
    }

    private func triggerFinish() {
        guard !isFinishingTapPending else { return }
        isFinishingTapPending = true
        session.finish()
    }

    private func steadyCaptureInstruction(shots: Int, passCompleted: Bool, hasRoomForMorePhotos: Bool) -> String {
        if !hasRoomForMorePhotos {
            return "Maximum photos reached. Tap Build model."
        }
        if passCompleted {
            return "Ready to build, or tilt higher / flip the object for a closed 3D print."
        }
        if passNumber > 1 {
            return "Tilt ~45° higher to capture the top surface."
        }
        if shots < detail.minimumShots {
            return "Orbit steadily around the whole object (\(detail.minimumShots - shots) more to unlock build)."
        }
        return "Keep walking around to complete the 360° ring."
    }

    private struct BannerWarning {
        let icon: String
        let text: String
        let tint: Color
    }

    private var activeBannerWarning: BannerWarning? {
        guard !isCancelling, !session.isPaused else { return nil }
        let feedback = session.feedback
        if feedback.contains(.outOfFieldOfView) {
            return BannerWarning(icon: "viewfinder", text: "Keep the object centred in view", tint: .orange)
        }
        if feedback.contains(.environmentTooDark) {
            return BannerWarning(icon: "sun.max.fill", text: "Too dark — add more light", tint: .red)
        }
        if feedback.contains(.movingTooFast) {
            return BannerWarning(icon: "tortoise.fill", text: "Move more slowly", tint: .orange)
        }
        if feedback.contains(.objectTooClose) {
            return BannerWarning(icon: "arrow.down.left.and.arrow.up.right", text: "Move back slightly", tint: .orange)
        }
        if feedback.contains(.objectTooFar) {
            return BannerWarning(icon: "arrow.up.right.and.arrow.down.left", text: "Move a little closer", tint: .orange)
        }
        if feedback.contains(.environmentLowLight) {
            return BannerWarning(icon: "sun.min.fill", text: "Low light — brighter lighting improves detail", tint: .orange)
        }
        if feedback.contains(.objectNotDetected) {
            return BannerWarning(icon: "cube.transparent", text: "Hold steady so the object stays detected", tint: .orange)
        }
        if feedback.contains(.overCapturing) {
            return BannerWarning(icon: "arrow.triangle.2.circlepath", text: "Move to an uncovered angle", tint: .blue)
        }

        switch session.cameraTracking {
        case .normal:
            return nil
        case .notAvailable:
            return BannerWarning(icon: "exclamationmark.triangle.fill", text: "Camera tracking unavailable", tint: .red)
        case .limited(let reason):
            switch reason {
            case .excessiveMotion: return BannerWarning(icon: "tortoise.fill", text: "Move more slowly for tracking", tint: .orange)
            case .insufficientFeatures: return BannerWarning(icon: "sparkles", text: "Add light or a textured mat under the object", tint: .orange)
            case .relocalizing: return BannerWarning(icon: "arrow.uturn.backward", text: "Return to a previous angle to resume tracking", tint: .orange)
            case .initializing: return BannerWarning(icon: "camera.aperture", text: "Initializing spatial tracking…", tint: .blue)
            @unknown default: return BannerWarning(icon: "exclamationmark.triangle.fill", text: "Tracking limited — move slowly", tint: .orange)
            }
        @unknown default:
            return nil
        }
    }

    private func setTorch(_ on: Bool) {
        guard let device = AVCaptureDevice.default(for: .video), device.hasTorch else { return }
        do {
            try device.lockForConfiguration()
            if on {
                try device.setTorchModeOn(level: 0.65)
            } else {
                device.torchMode = .off
            }
            device.unlockForConfiguration()
        } catch {}
    }

    private struct RapidLoopKey: Equatable {
        let isCapturing: Bool
        let rapidEnabled: Bool
    }
}
#endif
