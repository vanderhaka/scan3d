import RealityKit
import simd
import SwiftUI
import UIKit

struct ScanPreviewView: View {
    let scan: SavedScan
    let library: ScanLibrary

    @Environment(\.dismiss) private var dismiss

    // Viewer state
    @State private var cannotRender = false
    @State private var viewMode: PreviewMode = .textured
    @State private var polishTexturedView = true
    @State private var isPolishingTextured = false
    @State private var hasPolishedTextured = false
    @State private var highlightOverhangs = true
    @State private var showBoundingBox = false
    @State private var isMeasureMode = false
    @State private var showingARPreview = false
    @State private var cameraResetID = UUID()
    @State private var selectedTab: InspectorTab = .presets
    @State private var referenceExtentMeters: Float?
    @State private var hasAutoSwitchedToPrint = false

    // 2-Point Caliper Calibration (stored in preparedMesh Z-up mm space!)
    @State private var caliperPointA: SIMD3<Float>?
    @State private var caliperPointB: SIMD3<Float>?
    @State private var showingCaliperAlert = false
    @State private var caliperDraftMM = ""

    // Source mesh & texture colors
    @State private var sourceMesh: PrintMesh?
    @State private var textureColorSource: TextureColorSource?
    @State private var sourceRevision = UUID()
    @State private var sourceTriangleCount: Int = 0
    @State private var meshLoadError: String?

    // Print prep controls
    @State private var activePreset: AutoPrintPreset? = .fdmStandard
    @State private var resolution: PrintResolution = .toleranceMM(0.06)
    @State private var toleranceSliderMM: Double = 0.06
    @State private var scalePercent: Double = 100
    @State private var removeFloatingDebris = true
    @State private var fillOpenHoles = true
    @State private var autoOrient = false
    @State private var symmetry: SymmetryMode = .none
    @State private var xyFitOffsetMM: Double = 0.0
    @State private var subdivideSmooth = true
    @State private var embossReliefMM: Double = 0.0
    @State private var sdfWatertight = false
    @State private var hollowEnabled = false
    @State private var hollowWallMM: Double = 2.5
    @State private var hollowDrainHole = true
    @State private var flatBaseCutMM: Double = 0.0
    @State private var cutPlaneDraftMM: Double = 0.0
    @State private var isDraggingCutPlane = false
    @State private var cadSliceFraction: Double = 0.5
    @State private var isDraggingCADSlice = false
    @State private var smoothing: SmoothingLevel = .medium
    @State private var printerBed: PrinterBedPreset = .bambu256
    @State private var exportFormat: PrintExportFormat = .threeMF

    // Multi-Color AMS/MMU 3MF export
    @State private var multiColorEnabled = false
    @State private var multiColorCount = 4
    @State private var multiColorAssignment: MultiColorAssignment?

    // Target height dialog
    @State private var showingTargetHeightAlert = false
    @State private var targetHeightDraft = ""

    // Rebuilt mesh & preview resources
    @State private var preparedMesh: PrintMesh?
    @State private var preparedRevision = UUID()
    @State private var diagnostics: PrintMeshDiagnostics?
    @State private var previewMesh: PreviewMeshState?
    @State private var previewBuildFailed = false
    @State private var isUpdatingMesh = false
    @State private var isBuildingPreviewMesh = false

    // Export state & haptics
    @State private var isExporting = false
    @State private var exportItem: ExportedFile?
    @State private var exportError: String?
    @State private var hapticSelectionTick = 0
    @State private var hapticSuccessTick = 0

    private var prepOptions: PrintPrepOptions {
        PrintPrepOptions(
            resolution: resolution,
            scale: Float(scalePercent / 100.0),
            removeFloatingDebris: removeFloatingDebris,
            fillOpenHoles: fillOpenHoles,
            flatBaseCutMM: Float(flatBaseCutMM),
            smoothing: smoothing,
            subdivideSmooth: subdivideSmooth,
            embossReliefMM: Float(embossReliefMM),
            autoOrient: autoOrient,
            symmetry: symmetry,
            xyFitOffsetMM: Float(xyFitOffsetMM),
            sdfWatertightRemesh: sdfWatertight,
            hollowWallMM: hollowEnabled ? Float(hollowWallMM) : 0,
            hollowDrainHole: hollowEnabled && hollowDrainHole,
            seatOnBuildPlate: true
        )
    }

    private var untrimmedHeightMM: Double {
        guard let sourceMesh else { return 40 }
        let rawZ = sourceMesh.isZUp ? sourceMesh.dimensionsMM.z : sourceMesh.dimensionsMM.y
        return max(4.0, Double(rawZ) * (scalePercent / 100.0))
    }

    private var maxCutSliderMM: Double {
        max(2.0, min(40.0, (untrimmedHeightMM * 0.45 * 2.0).rounded() / 2.0))
    }

    private var fitsSelectedBed: Bool {
        guard let dims = diagnostics?.dimensionsMM else { return true }
        return printerBed.fits(dims)
    }

    private var measuredCaliperDistanceMM: Float? {
        guard let a = caliperPointA, let b = caliperPointB else { return nil }
        return simd_distance(a, b)
    }

    private var lockedPlateScale: Float {
        0.34 / max(sourceMesh?.maxExtentMM ?? 100.0, 20.0)
    }

    var body: some View {
        GeometryReader { proxy in
            let viewportHeight = max(260, min(proxy.size.height * 0.50, 440))

            VStack(spacing: 0) {
                studioViewport
                    .frame(height: viewportHeight)

                inspectorPanel
            }
            .background(Color(uiColor: .systemGroupedBackground))
        }
        .ignoresSafeArea(edges: .top)
        .interactiveDismissDisabled()
        .sensoryFeedback(.selection, trigger: hapticSelectionTick)
        .sensoryFeedback(.success, trigger: hapticSuccessTick)
        .task(id: scan.url) {
            await loadSourceMeshAndTextureOnce()
        }
        .onChange(of: referenceExtentMeters) { _, newExtent in
            guard let newExtent, let current = sourceMesh else { return }
            let calibrated = current.calibrated(toReferenceExtentMeters: newExtent)
            if calibrated != current {
                sourceMesh = calibrated
                sourceRevision = UUID()
            }
        }
        .task(id: PrintPrepKey(sourceRevision: sourceRevision, options: prepOptions)) {
            await rebuildPreparedMesh()
        }
        .task(id: PreviewRenderKey(
            preparedRevision: preparedRevision,
            isPrintMeshMode: viewMode == .printMesh,
            highlightOverhangs: highlightOverhangs
        )) {
            await rebuildPreviewMeshIfNeeded()
        }
        .task(id: MultiColorKey(
            preparedRevision: preparedRevision,
            enabled: multiColorEnabled && exportFormat == .threeMF,
            colorCount: multiColorCount
        )) {
            await rebuildMultiColorPaletteIfNeeded()
        }
        .sheet(item: $exportItem) { item in
            ActivitySheet(activityItems: [item.url])
                .presentationDetents([.medium, .large])
                .ignoresSafeArea()
        }
        .sheet(isPresented: $showingARPreview) {
            ARQuickLookView(url: scan.url, title: scan.displayName)
                .ignoresSafeArea()
        }
        .alert("Set target height (mm)", isPresented: $showingTargetHeightAlert) {
            TextField("Height in mm", text: $targetHeightDraft)
                .keyboardType(.decimalPad)
            Button("Apply") { applyTargetHeight() }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text("Uniformly scales the model so its Z height matches your target in millimeters (25%–300%).")
        }
        .alert("Calibrate with real calipers", isPresented: $showingCaliperAlert) {
            TextField("True distance (mm)", text: $caliperDraftMM)
                .keyboardType(.decimalPad)
            Button("Calibrate scale") { applyCaliperCalibration() }
            Button("Cancel", role: .cancel) {}
        } message: {
            Text("Enter the real millimeter distance between the two tapped points to calibrate the entire mesh for exact mechanical tolerances.")
        }
        .alert(
            "Couldn’t export model",
            isPresented: Binding(
                get: { exportError != nil },
                set: { if !$0 { exportError = nil } }
            )
        ) {
            Button("OK", role: .cancel) { exportError = nil }
        } message: {
            Text(exportError ?? "")
        }
    }

    // MARK: - Locked Full-Bleed Studio 3D Viewport

    private var studioViewport: some View {
        ZStack {
            LinearGradient(
                colors: [
                    Color(red: 0.08, green: 0.11, blue: 0.15),
                    Color(red: 0.04, green: 0.06, blue: 0.09),
                ],
                startPoint: .top,
                endPoint: .bottom
            )

            viewer

            VStack(spacing: 8) {
                viewportTopBar

                if isMeasureMode {
                    caliperBanner
                }

                Spacer()
                viewportBottomHUD
            }
            .padding(.top, 56)
            .padding(.horizontal, 14)
            .padding(.bottom, 12)
        }
        .clipped()
    }

    private var caliperBanner: some View {
        HStack(spacing: 8) {
            Image(systemName: "ruler.fill")
                .foregroundStyle(.mint)
            if let dist = measuredCaliperDistanceMM {
                Text("\(dist.formatted(.number.precision(.fractionLength(1)))) mm")
                    .font(.caption.weight(.bold).monospacedDigit())
                Button("Calibrate…") {
                    caliperDraftMM = dist.formatted(
                        FloatingPointFormatStyle<Float>(locale: Locale(identifier: "en_US_POSIX"))
                            .precision(.fractionLength(1))
                    )
                    showingCaliperAlert = true
                }
                .font(.caption.weight(.bold))
                .padding(.horizontal, 8)
                .padding(.vertical, 4)
                .background(.tint, in: .capsule)
                Button("Clear") {
                    caliperPointA = nil
                    caliperPointB = nil
                }
                .font(.caption)
                .foregroundStyle(.white.opacity(0.8))
            } else {
                Text(caliperPointA == nil ? "Tap 1st point on model" : "Tap 2nd point on model")
                    .font(.caption.weight(.semibold))
            }
        }
        .foregroundStyle(.white)
        .padding(.horizontal, 12)
        .padding(.vertical, 7)
        .background(.black.opacity(0.72), in: .capsule)
    }

    private var viewportTopBar: some View {
        HStack(spacing: 10) {
            Button {
                dismiss()
            } label: {
                Image(systemName: "xmark")
                    .font(.subheadline.weight(.semibold))
                    .foregroundStyle(.white)
                    .frame(width: 36, height: 36)
                    .background(.ultraThinMaterial, in: .circle)
            }
            .accessibilityLabel("Close studio")

            VStack(alignment: .leading, spacing: 1) {
                Text(scan.displayName)
                    .font(.subheadline.weight(.semibold))
                    .foregroundStyle(.white)
                    .lineLimit(1)
                if let stats = diagnostics {
                    Text(formattedDimensions(stats.dimensionsMM))
                        .font(.caption2.monospacedDigit())
                        .foregroundStyle(.white.opacity(0.75))
                }
            }

            Spacer()

            Button {
                showingARPreview = true
            } label: {
                Image(systemName: "arkit")
                    .font(.subheadline.weight(.semibold))
                    .foregroundStyle(.white)
                    .frame(width: 34, height: 34)
                    .background(.ultraThinMaterial, in: .circle)
            }
            .accessibilityLabel("Preview actual size in AR")

            Button {
                Task { await exportModel() }
            } label: {
                HStack(spacing: 5) {
                    if isExporting {
                        ProgressView()
                            .controlSize(.mini)
                            .tint(.white)
                    } else {
                        Image(systemName: "square.and.arrow.up")
                    }
                    Text(exportFormat.shortTitle)
                }
                .font(.caption.weight(.bold))
                .foregroundStyle(.white)
                .padding(.horizontal, 12)
                .padding(.vertical, 8)
                .background(.tint, in: .capsule)
            }
            .disabled(isExporting || isUpdatingMesh || (exportFormat != .usdz && (diagnostics?.triangleCount ?? 0) == 0))
            .accessibilityLabel("Export \(exportFormat.shortTitle)")
        }
    }

    private var viewportBottomHUD: some View {
        HStack(alignment: .bottom, spacing: 8) {
            HStack(spacing: 6) {
                Button {
                    withAnimation(.easeInOut(duration: 0.2)) {
                        viewMode = (viewMode == .textured) ? .printMesh : .textured
                        if viewMode == .textured { isMeasureMode = false }
                    }
                    hapticSelectionTick += 1
                } label: {
                    Label(viewMode == .textured ? "Textured" : "Mesh", systemImage: viewMode == .textured ? "paintpalette" : "cube.fill")
                        .font(.caption.weight(.semibold))
                        .lineLimit(1)
                        .fixedSize(horizontal: true, vertical: false)
                        .foregroundStyle(.white)
                        .padding(.horizontal, 10)
                        .padding(.vertical, 7)
                        .background(
                            viewMode == .printMesh ? AnyShapeStyle(.tint.opacity(0.85)) : AnyShapeStyle(.ultraThinMaterial),
                            in: .capsule
                        )
                }
                .disabled(sourceMesh == nil)

                if viewMode == .textured {
                    Button {
                        withAnimation(.easeInOut(duration: 0.15)) {
                            polishTexturedView.toggle()
                        }
                        hapticSelectionTick += 1
                    } label: {
                        HStack(spacing: 4) {
                            if isPolishingTextured {
                                ProgressView().controlSize(.mini).tint(.white)
                            } else {
                                Image(systemName: polishTexturedView ? "sparkles" : "cube")
                            }
                            Text(polishTexturedView ? "Smooth" : "Raw")
                        }
                        .font(.caption.weight(.semibold))
                        .foregroundStyle(.white)
                        .padding(.horizontal, 10)
                        .padding(.vertical, 7)
                        .background(
                            polishTexturedView ? AnyShapeStyle(.mint.opacity(0.45)) : AnyShapeStyle(.ultraThinMaterial),
                            in: .capsule
                        )
                    }
                    .disabled(!hasPolishedTextured && !isPolishingTextured)
                    .accessibilityLabel(polishTexturedView ? "Showing smoothed textured scan" : "Showing raw textured scan")
                }

                if viewMode == .printMesh {
                    Button {
                        highlightOverhangs.toggle()
                        hapticSelectionTick += 1
                    } label: {
                        Label("45°", systemImage: "exclamationmark.triangle.fill")
                            .font(.caption.weight(.semibold))
                            .lineLimit(1)
                            .fixedSize(horizontal: true, vertical: false)
                            .foregroundStyle(.white)
                            .padding(.horizontal, 9)
                            .padding(.vertical, 7)
                            .background(
                                highlightOverhangs ? AnyShapeStyle(.orange.opacity(0.88)) : AnyShapeStyle(.ultraThinMaterial),
                                in: .capsule
                            )
                    }
                    .accessibilityLabel("Toggle 45 degree overhang highlight")

                    Button {
                        isMeasureMode.toggle()
                        if !isMeasureMode {
                            caliperPointA = nil
                            caliperPointB = nil
                        }
                        hapticSelectionTick += 1
                    } label: {
                        Image(systemName: "ruler")
                            .font(.caption.weight(.semibold))
                            .foregroundStyle(.white)
                            .frame(width: 30, height: 30)
                            .background(
                                isMeasureMode ? AnyShapeStyle(.mint.opacity(0.85)) : AnyShapeStyle(.ultraThinMaterial),
                                in: .circle
                            )
                    }
                    .accessibilityLabel("2-point caliper measure")

                    Button {
                        showBoundingBox.toggle()
                        hapticSelectionTick += 1
                    } label: {
                        Image(systemName: "viewfinder")
                            .font(.caption.weight(.semibold))
                            .foregroundStyle(.white)
                            .frame(width: 30, height: 30)
                            .background(
                                showBoundingBox ? AnyShapeStyle(.tint.opacity(0.85)) : AnyShapeStyle(.ultraThinMaterial),
                                in: .circle
                            )
                    }
                    .accessibilityLabel("Toggle 3D bounding box")
                }

                Button {
                    cameraResetID = UUID()
                    hapticSelectionTick += 1
                } label: {
                    Image(systemName: "arrow.counterclockwise")
                        .font(.caption.weight(.semibold))
                        .foregroundStyle(.white)
                        .frame(width: 30, height: 30)
                        .background(.ultraThinMaterial, in: .circle)
                }
                .accessibilityLabel("Reset camera angle")
            }

            Spacer()

            if let stats = diagnostics {
                HStack(spacing: 6) {
                    Circle()
                        .fill(stats.isWatertight ? .green : .orange)
                        .frame(width: 7, height: 7)
                    Text(Self.compactCount(stats.triangleCount) + " tris")
                        .font(.caption2.weight(.semibold).monospacedDigit())
                        .foregroundStyle(.white)
                    if !fitsSelectedBed {
                        Image(systemName: "exclamationmark.octagon.fill")
                            .font(.caption2)
                            .foregroundStyle(.red)
                    }
                }
                .padding(.horizontal, 10)
                .padding(.vertical, 6)
                .background(.black.opacity(0.55), in: .capsule)
            }
        }
    }

    private var viewer: some View {
        RealityView { content in
            content.camera = .virtual

            let root = Entity()
            root.name = "PreviewRoot"
            content.add(root)

            // Balanced 4-light studio rig (key, fill, rim, and under-bounce).
            let keyLight = DirectionalLight()
            keyLight.light.intensity = 1500
            keyLight.light.color = .white
            keyLight.look(at: .zero, from: [0.8, 1.1, 1.0], relativeTo: nil)
            content.add(keyLight)

            let fillLight = DirectionalLight()
            fillLight.light.intensity = 1000
            fillLight.light.color = UIColor(red: 0.92, green: 0.96, blue: 1.0, alpha: 1.0)
            fillLight.look(at: .zero, from: [-1.0, 0.5, 0.8], relativeTo: nil)
            content.add(fillLight)

            let rimLight = DirectionalLight()
            rimLight.light.intensity = 900
            rimLight.light.color = .white
            rimLight.look(at: .zero, from: [0.0, 0.8, -1.2], relativeTo: nil)
            content.add(rimLight)

            let bounceLight = DirectionalLight()
            bounceLight.light.intensity = 550
            bounceLight.light.color = UIColor(white: 0.9, alpha: 1.0)
            bounceLight.look(at: .zero, from: [0.0, -1.0, 0.3], relativeTo: nil)
            content.add(bounceLight)

            let cutPlane = Self.makeCutPlaneEntity()
            cutPlane.name = "LiveCutPlane"
            cutPlane.isEnabled = false
            content.add(cutPlane)

            do {
                let model = try await Entity(contentsOf: scan.url)
                let bounds = model.visualBounds(relativeTo: nil)
                let extent = max(bounds.extents.x, bounds.extents.y, bounds.extents.z)
                guard extent.isFinite, extent > 0 else {
                    cannotRender = true
                    return
                }

                referenceExtentMeters = extent
                model.position -= bounds.center

                let rawContainer = Entity()
                rawContainer.name = "TexturedModelRaw"
                rawContainer.addChild(model)
                rawContainer.scale = SIMD3(repeating: 0.34 / extent)
                rawContainer.orientation = simd_quatf(angle: .pi / 8, axis: [0, 1, 0])
                root.addChild(rawContainer)
                content.cameraTarget = rawContainer

                // Build de-spiked, bilateral-denoised, 4× Loop-subdivided textured clone in background!
                isPolishingTextured = true
                let polishedModel = await TexturedMeshPolisher.makePolishedClone(of: model)
                guard !Task.isCancelled else { return }
                let polishedContainer = Entity()
                polishedContainer.name = "TexturedModelPolished"
                polishedContainer.addChild(polishedModel)
                polishedContainer.scale = SIMD3(repeating: 0.34 / extent)
                polishedContainer.orientation = simd_quatf(angle: .pi / 8, axis: [0, 1, 0])
                polishedContainer.isEnabled = (viewMode == .textured && polishTexturedView)
                rawContainer.isEnabled = (viewMode == .textured && !polishTexturedView)
                root.addChild(polishedContainer)
                isPolishingTextured = false
                hasPolishedTextured = true
            } catch {
                if !Task.isCancelled { cannotRender = true }
            }
        } update: { content in
            guard let root = content.entities.first(where: { $0.name == "PreviewRoot" }) else { return }
            let texturedRaw = root.children.first(where: { $0.name == "TexturedModelRaw" })
            let texturedPolished = root.children.first(where: { $0.name == "TexturedModelPolished" })
            let existingPlate = content.entities.first(where: { $0.name.hasPrefix("BuildPlate") })
            let cutPlane = content.entities.first(where: { $0.name == "LiveCutPlane" })
            let existingPrint = root.children.first(where: { $0.name.hasPrefix("PrintMesh-") })
            let existingBox = content.entities.first(where: { $0.name.hasPrefix("WireBox-") })
            let existingCaliper = root.children.first(where: { $0.name == "CaliperOverlay" })

            switch viewMode {
            case .textured:
                let showPolished = polishTexturedView && texturedPolished != nil
                texturedPolished?.isEnabled = showPolished
                texturedRaw?.isEnabled = !showPolished
                existingPlate?.isEnabled = false
                existingPrint?.isEnabled = false
                existingBox?.isEnabled = false
                existingCaliper?.isEnabled = false
                cutPlane?.isEnabled = false

            case .printMesh:
                texturedRaw?.isEnabled = false
                texturedPolished?.isEnabled = false

                let plateScale = lockedPlateScale
                let currentHeightM = (diagnostics?.dimensionsMM.z ?? 50.0) * plateScale
                let plateY: Float = -currentHeightM * 0.5 - 0.002

                let plateTag = "BuildPlate-\(printerBed.rawValue)-\(fitsSelectedBed)-\(Int((plateScale * 10000).rounded()))"
                if let existingPlate, existingPlate.name == plateTag {
                    existingPlate.isEnabled = true
                    existingPlate.position = SIMD3(0, plateY, 0)
                } else {
                    existingPlate?.removeFromParent()
                    let newPlate = Self.makeBuildPlateEntity(bed: printerBed, scaleMetersPerMM: plateScale, fits: fitsSelectedBed)
                    newPlate.name = plateTag
                    newPlate.position = SIMD3(0, plateY, 0)
                    content.add(newPlate)
                }

                var activeContainer: Entity? = existingPrint
                if let previewMesh {
                    let expectedName = "PrintMesh-\(previewMesh.id.uuidString)-\(Int((plateScale * 10000).rounded()))"
                    if let existingPrint, existingPrint.name == expectedName {
                        existingPrint.isEnabled = true
                        existingPrint.position = SIMD3(0, plateY + 0.002, 0)
                        activeContainer = existingPrint
                    } else {
                        let filamentMaterial = SimpleMaterial(
                            color: UIColor(red: 0.78, green: 0.86, blue: 0.90, alpha: 1.0),
                            roughness: 0.48,
                            isMetallic: false
                        )
                        let overhangMaterial = SimpleMaterial(
                            color: UIColor(red: 0.98, green: 0.36, blue: 0.12, alpha: 1.0),
                            roughness: 0.42,
                            isMetallic: false
                        )
                        let materials: [RealityKit.Material] = previewMesh.highlightOverhangs
                            ? [filamentMaterial, overhangMaterial]
                            : [filamentMaterial]

                        let modelEntity = ModelEntity(mesh: previewMesh.resource, materials: materials)
                        modelEntity.name = "PrintSurfaceEntity"
                        modelEntity.generateCollisionShapes(recursive: false)
                        let bounds = modelEntity.visualBounds(relativeTo: nil)
                        let worldScale = 1000.0 * plateScale
                        modelEntity.position = SIMD3(-bounds.center.x, -bounds.min.y, -bounds.center.z)

                        let container = Entity()
                        container.name = expectedName
                        container.addChild(modelEntity)
                        container.scale = SIMD3(repeating: worldScale)
                        container.position = SIMD3(0, plateY + 0.002, 0)
                        container.orientation = simd_quatf(angle: .pi / 8, axis: [0, 1, 0])
                        existingPrint?.removeFromParent()
                        root.addChild(container)
                        activeContainer = container
                    }

                    // Render 2-Point Caliper Pins & Line in container's local space!
                    existingCaliper?.removeFromParent()
                    if isMeasureMode, let container = activeContainer, (caliperPointA != nil || caliperPointB != nil) {
                        let overlay = Self.makeCaliperOverlayEntity(
                            pointA: caliperPointA,
                            pointB: caliperPointB,
                            container: container,
                            plateScale: plateScale
                        )
                        overlay.name = "CaliperOverlay"
                        root.addChild(overlay)
                    }

                    if showBoundingBox, let dims = diagnostics?.dimensionsMM {
                        let boxTag = "WireBox-\(Int(dims.x * 10))-\(Int(dims.y * 10))-\(Int(dims.z * 10))"
                        if let existingBox, existingBox.name == boxTag {
                            existingBox.isEnabled = true
                            existingBox.position = SIMD3(0, plateY + 0.002 + (dims.z * plateScale * 0.5), 0)
                        } else {
                            existingBox?.removeFromParent()
                            let wire = Self.makeWireframeBoxEntity(
                                width: dims.x * plateScale,
                                height: dims.z * plateScale,
                                depth: dims.y * plateScale
                            )
                            wire.name = boxTag
                            wire.position = SIMD3(0, plateY + 0.002 + (dims.z * plateScale * 0.5), 0)
                            wire.orientation = simd_quatf(angle: .pi / 8, axis: [0, 1, 0])
                            content.add(wire)
                        }
                    } else {
                        existingBox?.isEnabled = false
                    }
                }

                if isDraggingCutPlane && cutPlaneDraftMM > 0.05 {
                    let deltaMM = max(0, Float(cutPlaneDraftMM - flatBaseCutMM))
                    cutPlane?.isEnabled = true
                    cutPlane?.position = SIMD3(0, plateY + 0.003 + deltaMM * plateScale, 0)
                } else if isDraggingCADSlice, let hMM = diagnostics?.dimensionsMM.z, hMM > 1 {
                    let sliceZMM = Float(cadSliceFraction) * hMM
                    cutPlane?.isEnabled = true
                    cutPlane?.position = SIMD3(0, plateY + 0.003 + sliceZMM * plateScale, 0)
                } else {
                    cutPlane?.isEnabled = false
                }
            }
        } placeholder: {
            ProgressView("Loading model…")
                .tint(.white)
                .foregroundStyle(.white)
        }
        .gesture(
            SpatialTapGesture()
                .targetedToAnyEntity()
                .onEnded { value in
                    guard isMeasureMode, viewMode == .printMesh else { return }
                    guard let hit = value.hitTest(point: value.location, in: .local)
                        .first(where: { $0.entity.name == "PrintSurfaceEntity" }) else { return }
                    let localMeters = hit.entity.convert(position: hit.position, from: nil)
                    let zUpMM = SIMD3<Float>(localMeters.x, -localMeters.z, localMeters.y) * 1000.0
                    if caliperPointA == nil || caliperPointB != nil {
                        caliperPointA = zUpMM
                        caliperPointB = nil
                    } else {
                        caliperPointB = zUpMM
                    }
                    hapticSelectionTick += 1
                }
        )
        .id("\(scan.url.absoluteString)-\(cameraResetID.uuidString)")
        .realityViewCameraControls(.orbit)
        .accessibilityLabel("3D model preview")
        .accessibilityHidden(cannotRender)
        .overlay {
            if cannotRender {
                ContentUnavailableView(
                    "Couldn’t display model",
                    systemImage: "cube.transparent",
                    description: Text("You can still try exporting the scan file.")
                )
                .foregroundStyle(.white)
            } else if viewMode == .printMesh && previewBuildFailed {
                ContentUnavailableView(
                    "Nothing left to display",
                    systemImage: "scissors",
                    description: Text("Reduce the flat base cut or reset your repair settings.")
                )
                .foregroundStyle(.white)
            } else if viewMode == .printMesh && (isBuildingPreviewMesh || previewMesh == nil) {
                ProgressView("Updating print mesh…")
                    .tint(.white)
                    .foregroundStyle(.white)
                    .padding(14)
                    .background(.ultraThinMaterial, in: .rect(cornerRadius: 12))
            }
        }
    }

    // MARK: - Procedural Studio Entities

    @MainActor
    private static func makeCaliperOverlayEntity(
        pointA: SIMD3<Float>?,
        pointB: SIMD3<Float>?,
        container: Entity,
        plateScale: Float
    ) -> Entity {
        let overlay = Entity()
        guard let modelEntity = container.children.first else { return overlay }

        func toWorld(_ zUpMM: SIMD3<Float>) -> SIMD3<Float> {
            let localMeters = SIMD3<Float>(zUpMM.x, zUpMM.z, -zUpMM.y) * 0.001
            return modelEntity.convert(position: localMeters, to: nil)
        }

        let pinMat = UnlitMaterial(color: UIColor(red: 0.18, green: 0.90, blue: 0.80, alpha: 1.0))
        let pinMesh = MeshResource.generateSphere(radius: 0.008)

        var worldA: SIMD3<Float>?
        var worldB: SIMD3<Float>?

        if let a = pointA {
            let wa = toWorld(a)
            worldA = wa
            let e = ModelEntity(mesh: pinMesh, materials: [pinMat])
            e.position = wa
            overlay.addChild(e)
        }
        if let b = pointB {
            let wb = toWorld(b)
            worldB = wb
            let e = ModelEntity(mesh: pinMesh, materials: [pinMat])
            e.position = wb
            overlay.addChild(e)
        }
        if let wa = worldA, let wb = worldB {
            let diff = wb - wa
            let len = simd_length(diff)
            if len > 1e-4 {
                let lineMesh = MeshResource.generateCylinder(height: len, radius: 0.0028)
                let line = ModelEntity(mesh: lineMesh, materials: [pinMat])
                line.position = (wa + wb) * 0.5
                line.orientation = simd_quatf(from: SIMD3(0, 1, 0), to: diff / len)
                overlay.addChild(line)
            }
        }
        _ = plateScale
        return overlay
    }

    @MainActor
    private static func makeBuildPlateEntity(bed: PrinterBedPreset, scaleMetersPerMM: Float, fits: Bool) -> Entity {
        let parent = Entity()
        let plateW = min(1.2, max(0.32, bed.volumeMM.x * scaleMetersPerMM))
        let plateD = min(1.2, max(0.32, bed.volumeMM.y * scaleMetersPerMM))

        let baseMesh = MeshResource.generateBox(width: plateW, height: 0.003, depth: plateD, cornerRadius: 0.001)
        var baseMat = SimpleMaterial(color: UIColor(red: 0.14, green: 0.17, blue: 0.21, alpha: 1.0), roughness: 0.85, isMetallic: false)
        if let gridTex = makeGridTexture(fits: fits) {
            baseMat.color = .init(tint: .white, texture: .init(gridTex))
        }
        parent.addChild(ModelEntity(mesh: baseMesh, materials: [baseMat]))
        return parent
    }

    @MainActor
    private static func makeGridTexture(fits: Bool) -> TextureResource? {
        let size = 512
        let renderer = UIGraphicsImageRenderer(size: CGSize(width: size, height: size))
        let img = renderer.image { ctx in
            let cg = ctx.cgContext
            cg.setFillColor(UIColor(red: 0.13, green: 0.16, blue: 0.20, alpha: 1.0).cgColor)
            cg.fill(CGRect(x: 0, y: 0, width: size, height: size))

            cg.setStrokeColor(UIColor.white.withAlphaComponent(0.14).cgColor)
            cg.setLineWidth(1.5)
            let step = CGFloat(size) / 10.0
            for i in 1..<10 {
                let p = CGFloat(i) * step
                cg.move(to: CGPoint(x: p, y: 0))
                cg.addLine(to: CGPoint(x: p, y: CGFloat(size)))
                cg.move(to: CGPoint(x: 0, y: p))
                cg.addLine(to: CGPoint(x: CGFloat(size), y: p))
            }
            cg.strokePath()

            let borderColor = fits
                ? UIColor(red: 0.18, green: 0.83, blue: 0.75, alpha: 0.85)
                : UIColor(red: 0.95, green: 0.28, blue: 0.24, alpha: 0.95)
            cg.setStrokeColor(borderColor.cgColor)
            cg.setLineWidth(10)
            cg.stroke(CGRect(x: 5, y: 5, width: size - 10, height: size - 10))
        }
        guard let cgImage = img.cgImage else { return nil }
        return try? TextureResource(image: cgImage, options: .init(semantic: .color))
    }

    @MainActor
    private static func makeCutPlaneEntity() -> Entity {
        let mesh = MeshResource.generatePlane(width: 0.60, depth: 0.60)
        var mat = UnlitMaterial(color: UIColor(red: 0.18, green: 0.83, blue: 0.75, alpha: 0.35))
        mat.blending = .transparent(opacity: .init(floatLiteral: 0.38))
        return ModelEntity(mesh: mesh, materials: [mat])
    }

    @MainActor
    private static func makeWireframeBoxEntity(width: Float, height: Float, depth: Float) -> Entity {
        let parent = Entity()
        let thickness: Float = 0.0022
        let mat = UnlitMaterial(color: UIColor(red: 0.25, green: 0.88, blue: 0.80, alpha: 0.9))

        let hx = width * 0.5, hy = height * 0.5, hz = depth * 0.5
        let barX = MeshResource.generateBox(width: width, height: thickness, depth: thickness)
        let barY = MeshResource.generateBox(width: thickness, height: height, depth: thickness)
        let barZ = MeshResource.generateBox(width: thickness, height: thickness, depth: depth)

        for sy in [-hy, hy] {
            for sz in [-hz, hz] {
                let e = ModelEntity(mesh: barX, materials: [mat])
                e.position = SIMD3(0, sy, sz)
                parent.addChild(e)
            }
        }
        for sx in [-hx, hx] {
            for sz in [-hz, hz] {
                let e = ModelEntity(mesh: barY, materials: [mat])
                e.position = SIMD3(sx, 0, sz)
                parent.addChild(e)
            }
        }
        for sx in [-hx, hx] {
            for sy in [-hy, hy] {
                let e = ModelEntity(mesh: barZ, materials: [mat])
                e.position = SIMD3(sx, sy, 0)
                parent.addChild(e)
            }
        }
        return parent
    }

    // MARK: - 4-Tab Studio Inspector

    private var inspectorPanel: some View {
        VStack(spacing: 0) {
            Picker("Studio tool", selection: $selectedTab) {
                ForEach(InspectorTab.allCases) { tab in
                    Text(tab.title).tag(tab)
                }
            }
            .pickerStyle(.segmented)
            .padding(.horizontal, 16)
            .padding(.top, 12)
            .padding(.bottom, 10)

            Divider()

            ScrollView {
                VStack(alignment: .leading, spacing: 14) {
                    if let meshLoadError {
                        Text(meshLoadError)
                            .font(.subheadline)
                            .foregroundStyle(.secondary)
                    } else if let diagnostics {
                        switch selectedTab {
                        case .presets:
                            presetsTab(diagnostics)
                        case .repair:
                            repairTab
                        case .scale:
                            scaleTab(diagnostics)
                        case .export:
                            exportTab(diagnostics)
                        }
                    } else {
                        HStack(spacing: 10) {
                            ProgressView().controlSize(.small)
                            Text("Analyzing mesh geometry…")
                                .font(.subheadline)
                                .foregroundStyle(.secondary)
                        }
                        .padding(.vertical, 12)
                    }
                }
                .padding(16)
            }
        }
        .background(Color(uiColor: .systemGroupedBackground))
    }

    // MARK: Tab 1 — Presets, Detail Boost & Print Health

    private func presetsTab(_ stats: PrintMeshDiagnostics) -> some View {
        VStack(alignment: .leading, spacing: 14) {
            HStack {
                Text("One-Tap Print Presets")
                    .font(.subheadline.weight(.semibold))
                Spacer()
                if isUpdatingMesh {
                    ProgressView().controlSize(.mini)
                }
                Button("Reset") {
                    applyAutoPreset(.rawOriginal)
                    scalePercent = 100
                    flatBaseCutMM = 0
                    cutPlaneDraftMM = 0
                    subdivideSmooth = false
                    embossReliefMM = 0
                    autoOrient = false
                    symmetry = .none
                    xyFitOffsetMM = 0
                    sdfWatertight = false
                    hollowEnabled = false
                }
                .font(.caption.weight(.semibold))
            }

            LazyVGrid(columns: [GridItem(.flexible(), spacing: 8), GridItem(.flexible(), spacing: 8)], spacing: 8) {
                ForEach(AutoPrintPreset.allCases) { preset in
                    let selected = activePreset == preset
                    Button {
                        applyAutoPreset(preset)
                        ensurePrintMeshVisible()
                    } label: {
                        VStack(alignment: .leading, spacing: 3) {
                            Text(preset.title)
                                .font(.subheadline.weight(.semibold))
                                .lineLimit(1)
                            Text(preset.subtitle)
                                .font(.caption2)
                                .foregroundStyle(selected ? AnyShapeStyle(.white.opacity(0.88)) : AnyShapeStyle(.secondary))
                                .lineLimit(2)
                                .multilineTextAlignment(.leading)
                        }
                        .frame(maxWidth: .infinity, alignment: .leading)
                        .padding(10)
                        .background(
                            selected ? AnyShapeStyle(.tint) : AnyShapeStyle(Color(uiColor: .secondarySystemGroupedBackground)),
                            in: .rect(cornerRadius: 14)
                        )
                        .foregroundStyle(selected ? .white : .primary)
                    }
                    .buttonStyle(.plain)
                }
            }

            // QEM Resolution & Loop Subdivision / Texture Relief Boost
            VStack(alignment: .leading, spacing: 10) {
                HStack {
                    Text("QEM Resolution Tolerance")
                        .font(.subheadline.weight(.semibold))
                    Spacer()
                    Text(resolution.label)
                        .font(.subheadline.weight(.semibold).monospacedDigit())
                        .foregroundStyle(.tint)
                }

                Slider(
                    value: $toleranceSliderMM,
                    in: PrintResolution.sliderRange,
                    step: PrintResolution.sliderStep
                ) {
                    Text("QEM tolerance in millimeters")
                } minimumValueLabel: {
                    Text("Fine").font(.caption2).foregroundStyle(.secondary)
                } maximumValueLabel: {
                    Text("Draft").font(.caption2).foregroundStyle(.secondary)
                }
                .opacity(resolution == .original ? 0.45 : 1.0)
                .onChange(of: toleranceSliderMM) { _, newValue in
                    activePreset = nil
                    resolution = .toleranceMM(newValue)
                    ensurePrintMeshVisible()
                }

                Divider()

                Toggle("Loop smooth subdivision (4× curved detail)", isOn: $subdivideSmooth)
                    .font(.subheadline)
                    .onChange(of: subdivideSmooth) { _, _ in
                        activePreset = nil
                        ensurePrintMeshVisible()
                    }

                if textureColorSource != nil {
                    VStack(alignment: .leading, spacing: 4) {
                        HStack {
                            Text("Emboss texture relief")
                                .font(.subheadline)
                            Spacer()
                            Text(embossReliefMM < 0.03 ? "Off" : "\(embossReliefMM.formatted(.number.precision(.fractionLength(2)))) mm")
                                .font(.caption.weight(.semibold).monospacedDigit())
                                .foregroundStyle(.tint)
                        }
                        Slider(value: $embossReliefMM, in: 0...0.8, step: 0.05) {
                            Text("Texture relief emboss depth")
                        }
                        .onChange(of: embossReliefMM) { _, _ in
                            activePreset = nil
                            ensurePrintMeshVisible()
                        }
                    }
                }
            }
            .padding(12)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            // Print health & time/cost strip
            VStack(alignment: .leading, spacing: 8) {
                HStack(spacing: 8) {
                    metricPill(title: "Triangles", value: formattedTriangleSummary(current: stats.triangleCount, original: sourceTriangleCount))
                    metricPill(title: "Est. Print", value: "\(stats.formattedPrintTime) · ~\(stats.estimatedPLAWeightGrams.formatted(.number.precision(.fractionLength(0))))g")
                    metricPill(title: "Overhangs", value: "\(Int((stats.overhangFraction * 100).rounded()))%")
                }

                HStack {
                    Label(
                        stats.statusSummary,
                        systemImage: stats.isWatertight ? "checkmark.seal.fill" : "exclamationmark.triangle.fill"
                    )
                    .font(.caption.weight(.medium))
                    .foregroundStyle(stats.isWatertight ? .green : .orange)
                    Spacer()
                    Text("~\(stats.estimatedPLACostUSD.formatted(.currency(code: "USD"))) PLA")
                        .font(.caption2.monospacedDigit())
                        .foregroundStyle(.secondary)
                }
            }
            .padding(12)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))
        }
    }

    private func metricPill(title: String, value: String) -> some View {
        VStack(alignment: .leading, spacing: 2) {
            Text(title)
                .font(.caption2)
                .foregroundStyle(.secondary)
            Text(value)
                .font(.caption.weight(.semibold).monospacedDigit())
                .lineLimit(1)
                .minimumScaleFactor(0.75)
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(8)
        .background(Color(uiColor: .tertiarySystemGroupedBackground), in: .rect(cornerRadius: 10))
    }

    // MARK: Tab 2 — Repair, Auto-Orient, Flat Base Cut & SDF Hollowing

    private var repairTab: some View {
        VStack(alignment: .leading, spacing: 14) {
            VStack(spacing: 12) {
                Toggle("Remove floating debris", isOn: $removeFloatingDebris)
                    .font(.subheadline)
                    .onChange(of: removeFloatingDebris) { _, _ in
                        activePreset = nil
                        ensurePrintMeshVisible()
                    }
                Divider()
                Toggle("Fill open holes (watertight)", isOn: $fillOpenHoles)
                    .font(.subheadline)
                    .onChange(of: fillOpenHoles) { _, _ in
                        activePreset = nil
                        ensurePrintMeshVisible()
                    }
                Divider()
                Toggle("Auto-orient for minimum supports", isOn: $autoOrient)
                    .font(.subheadline)
                    .onChange(of: autoOrient) { _, _ in
                        activePreset = nil
                        ensurePrintMeshVisible()
                        hapticSelectionTick += 1
                    }
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            // Mirror & Broken-Part Symmetry Reconstruction
            VStack(alignment: .leading, spacing: 8) {
                Text("Mirror & Symmetry Repair")
                    .font(.subheadline.weight(.semibold))
                Picker("Symmetry", selection: $symmetry) {
                    ForEach(SymmetryMode.allCases) { mode in
                        Text(mode.title).tag(mode)
                    }
                }
                .pickerStyle(.segmented)
                .onChange(of: symmetry) { _, _ in
                    activePreset = nil
                    ensurePrintMeshVisible()
                    hapticSelectionTick += 1
                }
                Text(symmetry.hint)
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            // Flat Base Cut
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Text("Flat Base Cut")
                        .font(.subheadline.weight(.semibold))
                    Spacer()
                    Text(cutPlaneDraftMM < 0.05 ? "Off" : "\(cutPlaneDraftMM.formatted(.number.precision(.fractionLength(1)))) mm")
                        .font(.subheadline.weight(.semibold).monospacedDigit())
                        .foregroundStyle(cutPlaneDraftMM < 0.05 ? AnyShapeStyle(.secondary) : AnyShapeStyle(.tint))
                }

                Slider(
                    value: $cutPlaneDraftMM,
                    in: 0...maxCutSliderMM,
                    step: 0.5
                ) {
                    Text("Flat base cut in millimeters")
                } minimumValueLabel: {
                    Text("0").font(.caption2).foregroundStyle(.secondary)
                } maximumValueLabel: {
                    Text("\(Int(maxCutSliderMM)) mm").font(.caption2).foregroundStyle(.secondary)
                } onEditingChanged: { editing in
                    isDraggingCutPlane = editing
                    if editing {
                        ensurePrintMeshVisible()
                    } else {
                        flatBaseCutMM = cutPlaneDraftMM
                        hapticSelectionTick += 1
                    }
                }

                Text("Drag to preview the cut plane in 3D. Slices and caps an uneven base flat on Z = 0.")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            // SDF Watertight Solid & Hollow Shell
            VStack(alignment: .leading, spacing: 10) {
                Toggle("Guaranteed Watertight SDF Remesh", isOn: $sdfWatertight)
                    .font(.subheadline.weight(.semibold))
                    .onChange(of: sdfWatertight) { _, _ in
                        activePreset = nil
                        ensurePrintMeshVisible()
                    }

                Divider()

                Toggle("Hollow interior (save resin / filament)", isOn: $hollowEnabled)
                    .font(.subheadline)
                    .onChange(of: hollowEnabled) { _, _ in
                        activePreset = nil
                        ensurePrintMeshVisible()
                    }

                if hollowEnabled {
                    HStack {
                        Text("Wall thickness")
                            .font(.caption)
                            .foregroundStyle(.secondary)
                        Spacer()
                        Text("\(hollowWallMM.formatted(.number.precision(.fractionLength(1)))) mm")
                            .font(.caption.weight(.semibold).monospacedDigit())
                            .foregroundStyle(.tint)
                    }
                    Slider(value: $hollowWallMM, in: 1.5...5.0, step: 0.5) {
                        Text("Hollow wall thickness in millimeters")
                    }
                    Toggle("Add 7 mm bottom drain hole", isOn: $hollowDrainHole)
                        .font(.caption)
                }
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            // Edge-preserving Bilateral Normal Filtering (Zheng et al.)
            VStack(alignment: .leading, spacing: 8) {
                Text("Edge-Preserving Bilateral Denoise")
                    .font(.subheadline.weight(.semibold))
                Picker("Surface smoothing", selection: $smoothing) {
                    ForEach(SmoothingLevel.allCases) { level in
                        Text(level.title).tag(level)
                    }
                }
                .pickerStyle(.segmented)
                .onChange(of: smoothing) { _, _ in
                    activePreset = nil
                    ensurePrintMeshVisible()
                    hapticSelectionTick += 1
                }
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))
        }
    }

    // MARK: Tab 3 — Scale, 2-Point Caliper & Printer Bed

    private func scaleTab(_ stats: PrintMeshDiagnostics) -> some View {
        VStack(alignment: .leading, spacing: 14) {
            // 2-Point Caliper Calibration Card
            VStack(alignment: .leading, spacing: 8) {
                HStack {
                    Label("2-Point Caliper Calibration", systemImage: "ruler")
                        .font(.subheadline.weight(.semibold))
                    Spacer()
                    Button(isMeasureMode ? "Done" : "Measure on 3D") {
                        ensurePrintMeshVisible()
                        isMeasureMode.toggle()
                        if !isMeasureMode {
                            caliperPointA = nil
                            caliperPointB = nil
                        }
                        hapticSelectionTick += 1
                    }
                    .font(.caption.weight(.bold))
                    .padding(.horizontal, 10)
                    .padding(.vertical, 6)
                    .background(isMeasureMode ? AnyShapeStyle(.mint) : AnyShapeStyle(.tint), in: .capsule)
                    .foregroundStyle(isMeasureMode ? .black : .white)
                }
                Text("Tap two points on the 3D print mesh and enter your real caliper measurement for sub-0.1 mm mechanical accuracy.")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            VStack(alignment: .leading, spacing: 10) {
                HStack {
                    Text("Print Scale")
                        .font(.subheadline.weight(.semibold))
                    Spacer()
                    Button("Set height…") {
                        targetHeightDraft = stats.dimensionsMM.z.formatted(
                            FloatingPointFormatStyle<Float>(locale: Locale(identifier: "en_US_POSIX"))
                                .precision(.fractionLength(1))
                        )
                        showingTargetHeightAlert = true
                    }
                    .font(.caption.weight(.semibold))

                    Text("\(Int(scalePercent.rounded()))%")
                        .font(.subheadline.weight(.semibold).monospacedDigit())
                        .foregroundStyle(.tint)
                }

                Slider(value: $scalePercent, in: 25...300, step: 1) {
                    Text("Print scale percentage")
                } minimumValueLabel: {
                    Text("25%").font(.caption2).foregroundStyle(.secondary)
                } maximumValueLabel: {
                    Text("300%").font(.caption2).foregroundStyle(.secondary)
                }

                HStack(spacing: 8) {
                    ForEach([50.0, 100.0, 150.0, 200.0], id: \.self) { preset in
                        let isSelected = abs(scalePercent - preset) < 0.5
                        Button("\(Int(preset))%") {
                            scalePercent = preset
                            hapticSelectionTick += 1
                        }
                        .font(.caption.weight(.semibold).monospacedDigit())
                        .padding(.vertical, 7)
                        .frame(maxWidth: .infinity)
                        .background(
                            isSelected ? AnyShapeStyle(.tint) : AnyShapeStyle(Color(uiColor: .tertiarySystemGroupedBackground)),
                            in: .capsule
                        )
                        .foregroundStyle(isSelected ? .white : .primary)
                    }
                }

                Divider()

                // XY Fit Clearance / Horizontal Expansion for snap-fit parts
                HStack {
                    Text("XY Fit Tolerance")
                        .font(.subheadline.weight(.semibold))
                    Spacer()
                    let signPrefix = xyFitOffsetMM > 0.005 ? "+" : ""
                    Text("\(signPrefix)\(xyFitOffsetMM.formatted(.number.precision(.fractionLength(2)))) mm")
                        .font(.caption.weight(.semibold).monospacedDigit())
                        .foregroundStyle(abs(xyFitOffsetMM) < 0.005 ? AnyShapeStyle(.secondary) : AnyShapeStyle(.tint))
                }
                Slider(value: $xyFitOffsetMM, in: -0.5...0.5, step: 0.05) {
                    Text("XY horizontal fit expansion in millimeters")
                } minimumValueLabel: {
                    Text("Looser").font(.caption2).foregroundStyle(.secondary)
                } maximumValueLabel: {
                    Text("Tighter").font(.caption2).foregroundStyle(.secondary)
                }
                .onChange(of: xyFitOffsetMM) { _, _ in
                    ensurePrintMeshVisible()
                }
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            VStack(alignment: .leading, spacing: 10) {
                HStack {
                    Text("Printer Build Plate")
                        .font(.subheadline.weight(.semibold))
                    Spacer()
                    Menu {
                        Picker("Printer bed", selection: $printerBed) {
                            ForEach(PrinterBedPreset.allCases) { bed in
                                Text(bed.name).tag(bed)
                            }
                        }
                    } label: {
                        Label(printerBed.name, systemImage: "square.grid.3x3")
                            .font(.caption.weight(.semibold))
                    }
                }

                HStack {
                    Label(
                        fitsSelectedBed ? "Fits \(printerBed.name)" : "Exceeds \(printerBed.name) build volume",
                        systemImage: fitsSelectedBed ? "checkmark.circle.fill" : "exclamationmark.octagon.fill"
                    )
                    .font(.subheadline.weight(.medium))
                    .foregroundStyle(fitsSelectedBed ? .green : .red)

                    Spacer()

                    if !fitsSelectedBed {
                        Button("Fit to bed") {
                            fitToSelectedBed(stats.dimensionsMM)
                            hapticSelectionTick += 1
                        }
                        .font(.caption.weight(.bold))
                        .padding(.horizontal, 10)
                        .padding(.vertical, 6)
                        .background(.tint, in: .capsule)
                        .foregroundStyle(.white)
                    }
                }

                Text("Dimensions: \(formattedDimensions(stats.dimensionsMM))")
                    .font(.caption.monospacedDigit())
                    .foregroundStyle(.secondary)
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))
        }
    }

    // MARK: Tab 4 — Export (Multi-Color 3MF, STL, OBJ, USDZ, Mac Raw Photos)

    private func exportTab(_ stats: PrintMeshDiagnostics) -> some View {
        let estBytes = stats.estimatedBytes(for: exportFormat, originalUSDZBytes: scan.fileSize)
        return VStack(alignment: .leading, spacing: 14) {
            VStack(alignment: .leading, spacing: 10) {
                Text("Export Format")
                    .font(.subheadline.weight(.semibold))

                Picker("Export format", selection: $exportFormat) {
                    ForEach(PrintExportFormat.allCases) { format in
                        Text(format.shortTitle).tag(format)
                    }
                }
                .pickerStyle(.segmented)

                Text(exportFormat.subtitle)
                    .font(.caption)
                    .foregroundStyle(.secondary)

                if exportFormat == .threeMF && textureColorSource != nil {
                    Divider()
                    Toggle("Multi-Color AMS / MMU 3MF", isOn: $multiColorEnabled)
                        .font(.subheadline.weight(.medium))

                    if multiColorEnabled {
                        HStack {
                            Text("Filament slots")
                                .font(.caption)
                                .foregroundStyle(.secondary)
                            Spacer()
                            Picker("Filament colors", selection: $multiColorCount) {
                                Text("2").tag(2)
                                Text("4").tag(4)
                                Text("6").tag(6)
                                Text("8").tag(8)
                            }
                            .pickerStyle(.segmented)
                            .frame(width: 170)
                        }

                        if let palette = multiColorAssignment?.palette {
                            HStack(spacing: 8) {
                                ForEach(palette) { color in
                                    Circle()
                                        .fill(Color(red: Double(color.r) / 255, green: Double(color.g) / 255, blue: Double(color.b) / 255))
                                        .frame(width: 24, height: 24)
                                        .overlay(Circle().stroke(.primary.opacity(0.2), lineWidth: 1))
                                }
                                Spacer()
                                Text("Ready for Bambu / Orca")
                                    .font(.caption2)
                                    .foregroundStyle(.secondary)
                            }
                        }
                    }
                }

                Divider()

                HStack {
                    Text("Estimated file size")
                        .font(.caption)
                        .foregroundStyle(.secondary)
                    Spacer()
                    Text("~\(ByteCountFormatter.string(fromByteCount: estBytes, countStyle: .file))")
                        .font(.caption.weight(.semibold).monospacedDigit())
                }
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            Button {
                Task { await exportModel() }
            } label: {
                HStack(spacing: 8) {
                    if isExporting {
                        ProgressView().tint(.white)
                    } else {
                        Image(systemName: "square.and.arrow.up")
                    }
                    Text(isExporting ? "Preparing \(exportFormat.shortTitle)…" : "Export \(exportFormat.title)")
                }
                .font(.headline)
                .frame(maxWidth: .infinity)
            }
            .scanActionStyle()
            .disabled(isExporting || isUpdatingMesh || (exportFormat != .usdz && stats.triangleCount == 0))

            if let rawFolder = library.rawCaptureFolder(for: scan) {
                Button {
                    exportItem = ExportedFile(url: rawFolder)
                } label: {
                    Label("AirDrop Raw Photos to Mac (.full / 250k+ tris)", systemImage: "laptopcomputer.and.iphone")
                        .font(.subheadline.weight(.semibold))
                        .frame(maxWidth: .infinity)
                }
                .scanSecondaryActionStyle()
            }

            // Split-in-Two Multi-Object 3MF (for small build plates or support-free printing)
            VStack(alignment: .leading, spacing: 10) {
                Label("Split into Two Printable Halves (3MF)", systemImage: "rectangle.split.2x1")
                    .font(.subheadline.weight(.semibold))
                Text("Cuts the model in half, caps both cut faces watertight, and lays them flat side-by-side on Z = 0 for support-free printing.")
                    .font(.caption)
                    .foregroundStyle(.secondary)
                HStack(spacing: 8) {
                    Button {
                        Task { await exportSplit3MF(alongZ: true) }
                    } label: {
                        Label("Split Horizontal", systemImage: "rectangle.split.1x2")
                            .font(.caption.weight(.semibold))
                            .frame(maxWidth: .infinity)
                    }
                    .scanSecondaryActionStyle()
                    .disabled(isExporting || isUpdatingMesh || stats.triangleCount == 0)

                    Button {
                        Task { await exportSplit3MF(alongZ: false) }
                    } label: {
                        Label("Split Vertical", systemImage: "rectangle.split.2x1")
                            .font(.caption.weight(.semibold))
                            .frame(maxWidth: .infinity)
                    }
                    .scanSecondaryActionStyle()
                    .disabled(isExporting || isUpdatingMesh || stats.triangleCount == 0)
                }
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))

            // 2D CAD Cross-Section Export (Fusion 360 / Onshape / FreeCAD / Laser)
            let sliceZMM = Float(cadSliceFraction) * max(1.0, stats.dimensionsMM.z)
            VStack(alignment: .leading, spacing: 10) {
                HStack {
                    Label("2D CAD Cross-Section (1:1 mm)", systemImage: "square.on.square.dashed")
                        .font(.subheadline.weight(.semibold))
                    Spacer()
                    Text("Z = \(sliceZMM.formatted(.number.precision(.fractionLength(1)))) mm")
                        .font(.caption.weight(.semibold).monospacedDigit())
                        .foregroundStyle(.tint)
                }

                Slider(value: $cadSliceFraction, in: 0.05...0.95, step: 0.02) {
                    Text("Cross-section height")
                } onEditingChanged: { editing in
                    isDraggingCADSlice = editing
                    if editing { ensurePrintMeshVisible() }
                }

                Text("Drag to position the cyan slice plane in 3D, then export an exact 1:1 mm profile for Fusion 360, Onshape, FreeCAD, or laser cutting.")
                    .font(.caption)
                    .foregroundStyle(.secondary)

                HStack(spacing: 8) {
                    Button {
                        Task { await exportCADCrossSection(asDXF: false, zMM: sliceZMM) }
                    } label: {
                        Label("Export SVG", systemImage: "scribble.variable")
                            .font(.caption.weight(.semibold))
                            .frame(maxWidth: .infinity)
                    }
                    .scanSecondaryActionStyle()
                    .disabled(isExporting || isUpdatingMesh || stats.triangleCount == 0)

                    Button {
                        Task { await exportCADCrossSection(asDXF: true, zMM: sliceZMM) }
                    } label: {
                        Label("Export DXF (CAD)", systemImage: "ruler")
                            .font(.caption.weight(.semibold))
                            .frame(maxWidth: .infinity)
                    }
                    .scanSecondaryActionStyle()
                    .disabled(isExporting || isUpdatingMesh || stats.triangleCount == 0)
                }
            }
            .padding(14)
            .background(Color(uiColor: .secondarySystemGroupedBackground), in: .rect(cornerRadius: 14))
        }
    }

    // MARK: - Helpers & Async Pipeline

    private func applyAutoPreset(_ preset: AutoPrintPreset) {
        activePreset = preset
        resolution = preset.resolution
        if case .toleranceMM(let mm) = preset.resolution {
            toleranceSliderMM = mm
        }
        removeFloatingDebris = preset.removeFloatingDebris
        fillOpenHoles = preset.fillOpenHoles
        subdivideSmooth = preset.subdivideSmooth
        smoothing = preset.smoothing
        hapticSelectionTick += 1
    }

    private func ensurePrintMeshVisible() {
        if !hasAutoSwitchedToPrint && viewMode == .textured && sourceMesh != nil {
            hasAutoSwitchedToPrint = true
            withAnimation(.easeInOut(duration: 0.2)) {
                viewMode = .printMesh
            }
        }
    }

    private func applyTargetHeight() {
        let normalized = targetHeightDraft.replacingOccurrences(of: ",", with: ".")
        guard let desiredHeight = Double(normalized), desiredHeight > 1,
              let currentHeight = diagnostics?.dimensionsMM.z, currentHeight > 0.1 else { return }
        let ratio = desiredHeight / Double(currentHeight)
        scalePercent = max(25, min(300, (scalePercent * ratio).rounded()))
        hapticSelectionTick += 1
    }

    private func applyCaliperCalibration() {
        let normalized = caliperDraftMM.replacingOccurrences(of: ",", with: ".")
        guard let desiredMM = Double(normalized), desiredMM > 0.5,
              let currentMM = measuredCaliperDistanceMM, currentMM > 0.1 else { return }
        let ratio = desiredMM / Double(currentMM)
        scalePercent = max(25, min(300, (scalePercent * ratio).rounded()))
        caliperPointA = nil
        caliperPointB = nil
        hapticSuccessTick += 1
    }

    private func fitToSelectedBed(_ dims: SIMD3<Float>) {
        let bed = printerBed.volumeMM
        guard dims.x > 0, dims.y > 0, dims.z > 0 else { return }
        let ratioNormal = min(bed.x / dims.x, min(bed.y / dims.y, bed.z / dims.z))
        let ratioRotated = min(bed.x / dims.y, min(bed.y / dims.x, bed.z / dims.z))
        let bestRatio = max(ratioNormal, ratioRotated) * 0.96
        scalePercent = max(25, min(300, (scalePercent * Double(bestRatio)).rounded(.down)))
    }

    private func loadSourceMeshAndTextureOnce() async {
        let url = scan.url
        let initialExtent = referenceExtentMeters
        do {
            let (loaded, colors) = try await Self.loadAssetsOffMainActor(url: url, referenceExtentMeters: initialExtent)
            guard !Task.isCancelled else { return }
            var finalMesh = loaded
            if let latestExtent = referenceExtentMeters {
                finalMesh = finalMesh.calibrated(toReferenceExtentMeters: latestExtent)
            }
            sourceMesh = finalMesh
            textureColorSource = colors
            sourceTriangleCount = finalMesh.triangles.count
            sourceRevision = UUID()
            meshLoadError = nil
        } catch {
            guard !Task.isCancelled else { return }
            meshLoadError = error.localizedDescription
        }
    }

    private func rebuildPreparedMesh() async {
        guard let sourceMesh else { return }
        isUpdatingMesh = true
        defer { isUpdatingMesh = false }

        if preparedMesh != nil {
            try? await Task.sleep(for: .milliseconds(90))
            guard !Task.isCancelled else { return }
        }

        let currentOptions = prepOptions
        let colors = textureColorSource
        let result = await Self.prepareMeshOffMainActor(source: sourceMesh, options: currentOptions, colorSource: colors)
        guard !Task.isCancelled else { return }

        preparedMesh = result.mesh
        diagnostics = result.diagnostics
        preparedRevision = UUID()
    }

    private func rebuildPreviewMeshIfNeeded() async {
        guard viewMode == .printMesh, let mesh = preparedMesh else { return }
        if previewMesh?.preparedRevision == preparedRevision && previewMesh?.highlightOverhangs == highlightOverhangs {
            return
        }

        isBuildingPreviewMesh = true
        previewBuildFailed = false
        defer { isBuildingPreviewMesh = false }

        let targetRevision = preparedRevision
        let showOverhangs = highlightOverhangs
        guard let buffers = await Self.buildPreviewBuffersOffMainActor(mesh: mesh) else {
            if !Task.isCancelled {
                previewMesh = nil
                previewBuildFailed = true
            }
            return
        }
        guard !Task.isCancelled else { return }

        if let resource = try? buffers.makeRealityKitMesh(highlightOverhangs: showOverhangs) {
            previewMesh = PreviewMeshState(
                preparedRevision: targetRevision,
                highlightOverhangs: showOverhangs,
                resource: resource
            )
            previewBuildFailed = false
        } else {
            previewMesh = nil
            previewBuildFailed = true
        }
    }

    private func rebuildMultiColorPaletteIfNeeded() async {
        guard multiColorEnabled, exportFormat == .threeMF,
              let mesh = preparedMesh, let colors = textureColorSource else {
            multiColorAssignment = nil
            return
        }
        let count = multiColorCount
        let scale = Float(scalePercent / 100.0)
        let assignment = await Self.quantizeColorsOffMainActor(mesh: mesh, colors: colors, count: count, scale: scale)
        guard !Task.isCancelled else { return }
        multiColorAssignment = assignment
    }

    private nonisolated static func loadAssetsOffMainActor(
        url: URL,
        referenceExtentMeters: Float?
    ) async throws -> (PrintMesh, TextureColorSource?) {
        let mesh = try PrintMesh.load(from: url, referenceExtentMeters: referenceExtentMeters)
        let colors = TextureColorSource.load(from: url, referenceExtentMeters: referenceExtentMeters)
        return (mesh, colors)
    }

    private nonisolated static func prepareMeshOffMainActor(
        source: PrintMesh,
        options: PrintPrepOptions,
        colorSource: TextureColorSource?
    ) async -> (mesh: PrintMesh, diagnostics: PrintMeshDiagnostics) {
        let mesh = source.preparedForPrinting(options: options, colorSource: colorSource)
        let stats = mesh.diagnostics()
        return (mesh, stats)
    }

    private nonisolated static func buildPreviewBuffersOffMainActor(
        mesh: PrintMesh
    ) async -> PreviewMeshBuffers? {
        try? mesh.makePreviewMeshBuffers()
    }

    private nonisolated static func quantizeColorsOffMainActor(
        mesh: PrintMesh,
        colors: TextureColorSource,
        count: Int,
        scale: Float
    ) async -> MultiColorAssignment? {
        colors.quantizeColors(for: mesh, colorCount: count, scale: scale)
    }

    private func exportModel() async {
        if exportFormat == .usdz {
            hapticSuccessTick += 1
            exportItem = ExportedFile(url: scan.url)
            return
        }

        guard let mesh = preparedMesh, !isUpdatingMesh else { return }
        isExporting = true
        defer { isExporting = false }

        let format = exportFormat
        let currentResolution = resolution
        let currentScale = Int(scalePercent.rounded())
        let baseName = scan.exportBaseName
        let displayName = scan.displayName
        let targetLibrary = library
        let colorData = (format == .threeMF && multiColorEnabled) ? multiColorAssignment : nil

        do {
            let exportedURL = try await Self.writeExportOffMainActor(
                mesh: mesh,
                format: format,
                resolution: currentResolution,
                scalePercent: currentScale,
                baseName: baseName,
                displayName: displayName,
                multiColor: colorData,
                library: targetLibrary
            )
            guard !Task.isCancelled else { return }
            hapticSuccessTick += 1
            exportItem = ExportedFile(url: exportedURL)
        } catch {
            if !Task.isCancelled {
                exportError = error.localizedDescription
            }
        }
    }

    private nonisolated static func writeExportOffMainActor(
        mesh: PrintMesh,
        format: PrintExportFormat,
        resolution: PrintResolution,
        scalePercent: Int,
        baseName: String,
        displayName: String,
        multiColor: MultiColorAssignment?,
        library: ScanLibrary
    ) async throws -> URL {
        let data: Data
        switch format {
        case .threeMF:
            data = try mesh.encode3MF(modelName: displayName, multiColor: multiColor)
        case .stl:
            data = try mesh.encodeBinarySTL()
        case .obj:
            data = try mesh.encodeOBJ()
        case .usdz:
            throw PrintMeshError.unreadableAsset
        }
        return try library.writeExport(
            data: data,
            baseName: baseName,
            resolution: resolution,
            scalePercent: scalePercent,
            format: format
        )
    }

    private func exportSplit3MF(alongZ: Bool) async {
        guard let mesh = preparedMesh, !isUpdatingMesh else { return }
        isExporting = true
        defer { isExporting = false }

        let base = ScanLibrary.sanitizeFilename(scan.exportBaseName)
        let stem = base.isEmpty ? "Object-scan" : base
        let axisTag = alongZ ? "split-Z" : "split-X"
        let displayName = scan.displayName
        let targetLibrary = library

        do {
            let url = try await Task.detached(priority: .userInitiated) {
                guard let halves = mesh.splitIntoTwoPrintableHalves(alongZ: alongZ) else {
                    throw PrintMeshError.emptyMesh
                }
                let data = try ThreeMFEncoder.encodeMultiObject(parts: [
                    ("\(displayName) - Part A", halves.partA),
                    ("\(displayName) - Part B", halves.partB),
                ])
                return try targetLibrary.writeRawExport(data: data, filename: "\(stem)-\(axisTag).3mf")
            }.value

            guard !Task.isCancelled else { return }
            hapticSuccessTick += 1
            exportItem = ExportedFile(url: url)
        } catch {
            if !Task.isCancelled { exportError = error.localizedDescription }
        }
    }

    private func exportCADCrossSection(asDXF: Bool, zMM: Float) async {
        guard let mesh = preparedMesh, !isUpdatingMesh else { return }
        isExporting = true
        defer { isExporting = false }

        let base = ScanLibrary.sanitizeFilename(scan.exportBaseName)
        let stem = base.isEmpty ? "Object-scan" : base
        let zTag = String(format: "%.1fmm", zMM)
        let ext = asDXF ? "dxf" : "svg"
        let targetLibrary = library

        do {
            let url = try await Task.detached(priority: .userInitiated) {
                let slice = mesh.crossSection(atZ: zMM)
                guard !slice.isEmpty else { throw PrintMeshError.emptyMesh }
                let data = asDXF ? slice.encodeDXF() : slice.encodeSVG(name: stem)
                return try targetLibrary.writeRawExport(data: data, filename: "\(stem)-section-Z\(zTag).\(ext)")
            }.value

            guard !Task.isCancelled else { return }
            hapticSuccessTick += 1
            exportItem = ExportedFile(url: url)
        } catch {
            if !Task.isCancelled { exportError = error.localizedDescription }
        }
    }

    private func formattedDimensions(_ dims: SIMD3<Float>) -> String {
        let format = FloatingPointFormatStyle<Float>.number.precision(.fractionLength(1))
        return "\(dims.x.formatted(format)) × \(dims.y.formatted(format)) × \(dims.z.formatted(format)) mm"
    }

    private func formattedVolumeWeight(volumeCM3: Double, grams: Double) -> String {
        let vol = volumeCM3.formatted(.number.precision(.fractionLength(1)))
        let wt = grams.formatted(.number.precision(.fractionLength(0)))
        return "\(vol) cm³ · ~\(wt)g"
    }

    private func formattedTriangleSummary(current: Int, original: Int) -> String {
        let currentText = Self.compactCount(current)
        if original > 0 && current != original {
            return "\(Self.compactCount(original))→\(currentText)"
        }
        return currentText
    }

    private static func compactCount(_ count: Int) -> String {
        if count >= 1_000_000 {
            return (Double(count) / 1_000_000).formatted(.number.precision(.fractionLength(1))) + "M"
        }
        if count >= 1_000 {
            return (Double(count) / 1_000).formatted(.number.precision(.fractionLength(1))) + "k"
        }
        return "\(count)"
    }

    private enum PreviewMode: String, CaseIterable, Identifiable {
        case textured
        case printMesh

        var id: String { rawValue }

        var title: String {
            switch self {
            case .textured: "Textured"
            case .printMesh: "Print"
            }
        }
    }

    private enum InspectorTab: String, CaseIterable, Identifiable {
        case presets
        case repair
        case scale
        case export

        var id: String { rawValue }

        var title: String {
            switch self {
            case .presets: "Presets"
            case .repair: "Repair"
            case .scale: "Scale"
            case .export: "Export"
            }
        }
    }

    private struct PrintPrepKey: Equatable {
        let sourceRevision: UUID
        let options: PrintPrepOptions
    }

    private struct PreviewRenderKey: Equatable {
        let preparedRevision: UUID
        let isPrintMeshMode: Bool
        let highlightOverhangs: Bool
    }

    private struct MultiColorKey: Equatable {
        let preparedRevision: UUID
        let enabled: Bool
        let colorCount: Int
    }

    private struct PreviewMeshState {
        let id = UUID()
        let preparedRevision: UUID
        let highlightOverhangs: Bool
        let resource: MeshResource
    }

    private struct ExportedFile: Identifiable {
        let id = UUID()
        let url: URL
    }
}

private struct ActivitySheet: UIViewControllerRepresentable {
    let activityItems: [Any]

    func makeUIViewController(context: Context) -> UIActivityViewController {
        UIActivityViewController(activityItems: activityItems, applicationActivities: nil)
    }

    func updateUIViewController(_ uiViewController: UIActivityViewController, context: Context) {}
}
