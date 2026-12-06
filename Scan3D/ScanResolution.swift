import Foundation
import simd

/// Controls capture-time speed and photogrammetry settings for LiDAR Object Capture.
enum CaptureDetail: String, CaseIterable, Identifiable, Sendable {
    case fast
    case standard
    case high

    var id: String { rawValue }

    var title: String {
        switch self {
        case .fast: "Fast"
        case .standard: "Standard"
        case .high: "High Detail"
        }
    }

    var shortSummary: String {
        switch self {
        case .fast: "Quick 1-pass scan for simple, textured objects."
        case .standard: "Balanced coverage and reliability for everyday FDM prints."
        case .high: "Higher feature sensitivity and denser coverage for smooth or fine parts."
        }
    }

    /// Enable over-capture on High Detail for denser angular coverage on dark/smooth objects.
    var isOverCaptureEnabled: Bool {
        self == .high
    }

    /// Use high feature sensitivity on Standard & High Detail so dark/matte surfaces (e.g. black plastic) align cleanly.
    var usesHighFeatureSensitivity: Bool {
        self != .fast
    }

    var minimumShots: Int {
        switch self {
        case .fast: 14
        case .standard: 18
        case .high: 24
        }
    }

    var recommendedShots: Int {
        switch self {
        case .fast: 24
        case .standard: 36
        case .high: 55
        }
    }

    /// Minimum interval in milliseconds between motion-gated Rapid Capture assist shots.
    var rapidAssistIntervalMS: Int {
        switch self {
        case .fast: 650
        case .standard: 750
        case .high: 850
        }
    }

    /// Minimum camera attitude rotation (in degrees) required since the previous shot
    /// before Rapid Capture assist snaps another frame (prevents zero-parallax Error 6).
    var minRotationDeltaDegrees: Double {
        switch self {
        case .fast: 3.5
        case .standard: 4.0
        case .high: 3.0
        }
    }
}

/// Adjustable QEM surface tolerance for 3D-print mesh export (powered by MIT `meshoptimizer`).
enum PrintResolution: Equatable, Hashable, Sendable {
    case original
    case toleranceMM(Double)

    static let sliderRange: ClosedRange<Double> = 0.02...1.0
    static let sliderStep: Double = 0.02

    static let presets: [PrintResolution] = [
        .original,
        .toleranceMM(0.06),
        .toleranceMM(0.15),
        .toleranceMM(0.40),
    ]

    var maxErrorMM: Float? {
        switch self {
        case .original: nil
        case .toleranceMM(let mm): Float(max(0.01, mm))
        }
    }

    var label: String {
        switch self {
        case .original:
            "Original"
        case .toleranceMM(let mm):
            mm.formatted(.number.precision(.fractionLength(0...2))) + " mm"
        }
    }

    var presetTitle: String {
        switch self {
        case .original: "Original"
        case .toleranceMM(let mm) where mm <= 0.15: "Fine"
        case .toleranceMM(let mm) where mm <= 0.45: "Medium"
        default: "Draft"
        }
    }

    var posixTag: String {
        switch self {
        case .original:
            "original"
        case .toleranceMM(let mm):
            mm.formatted(
                FloatingPointFormatStyle<Double>(locale: Locale(identifier: "en_US_POSIX"))
                    .precision(.fractionLength(0...2))
            ) + "mm"
        }
    }

    var detailDescription: String {
        switch self {
        case .original:
            "Full repaired mesh with no QEM decimation."
        case .toleranceMM(let mm) where mm <= 0.15:
            "Fine QEM tolerance (≤ \(label) deviation) — ideal for resin & 0.2–0.4 mm FDM nozzles."
        case .toleranceMM(let mm) where mm <= 0.50:
            "Balanced QEM simplification (≤ \(label) deviation) — sharp edges, lighter slicer files."
        default:
            "Aggressive QEM simplification (≤ \(label) deviation) — fast slicing & quick drafts."
        }
    }
}

enum SmoothingLevel: Int, CaseIterable, Identifiable, Sendable {
    case off = 0
    case light = 2
    case medium = 4
    case strong = 6

    var id: Int { rawValue }

    var title: String {
        switch self {
        case .off: "Off"
        case .light: "Light"
        case .medium: "Medium"
        case .strong: "Strong"
        }
    }
}

/// One-tap flagship print preparation presets tailored to common 3D printing workflows.
enum AutoPrintPreset: String, CaseIterable, Identifiable, Sendable {
    case fdmStandard
    case resinFine
    case quickDraft
    case rawOriginal

    var id: String { rawValue }

    var title: String {
        switch self {
        case .fdmStandard: "FDM 0.4mm"
        case .resinFine: "Resin Fine"
        case .quickDraft: "Quick Draft"
        case .rawOriginal: "Raw Scan"
        }
    }

    var subtitle: String {
        switch self {
        case .fdmStandard: "4× Smooth curves · De-spiked · Bilateral"
        case .resinFine: "4× Smooth curves · Full mesh · Crisp edges"
        case .quickDraft: "0.35 mm QEM · Lighter mesh · Smooth"
        case .rawOriginal: "Unmodified scan geometry · Full triangles"
        }
    }

    var resolution: PrintResolution {
        switch self {
        case .fdmStandard: .toleranceMM(0.06)
        case .resinFine: .original
        case .quickDraft: .toleranceMM(0.35)
        case .rawOriginal: .original
        }
    }

    var removeFloatingDebris: Bool {
        self != .rawOriginal
    }

    var fillOpenHoles: Bool {
        self != .rawOriginal
    }

    var subdivideSmooth: Bool {
        self == .fdmStandard || self == .resinFine
    }

    var smoothing: SmoothingLevel {
        switch self {
        case .fdmStandard: .medium
        case .resinFine: .light
        case .quickDraft: .light
        case .rawOriginal: .off
        }
    }
}

enum SymmetryMode: String, CaseIterable, Identifiable, Sendable {
    case none
    case mirrorX
    case symmetrizeRight
    case symmetrizeLeft

    var id: String { rawValue }

    var title: String {
        switch self {
        case .none: "Off"
        case .mirrorX: "Mirror"
        case .symmetrizeRight: "Fix L←R"
        case .symmetrizeLeft: "Fix L→R"
        }
    }

    var hint: String {
        switch self {
        case .none: "Original scan symmetry."
        case .mirrorX: "Flips left ↔ right (scan a left bracket, print a right replacement)."
        case .symmetrizeRight: "Mirrors the intact right side onto the left to rebuild a broken half."
        case .symmetrizeLeft: "Mirrors the intact left side onto the right to rebuild a broken half."
        }
    }
}

struct PrintPrepOptions: Equatable, Hashable, Sendable {
    var resolution: PrintResolution = .toleranceMM(0.06)
    var scale: Float = 1.0
    var removeFloatingDebris: Bool = true
    var fillOpenHoles: Bool = true
    var flatBaseCutMM: Float = 0.0
    var smoothing: SmoothingLevel = .medium
    var subdivideSmooth: Bool = true
    var embossReliefMM: Float = 0.0
    var autoOrient: Bool = false
    var symmetry: SymmetryMode = .none
    var xyFitOffsetMM: Float = 0.0
    var sdfWatertightRemesh: Bool = false
    var hollowWallMM: Float = 0.0
    var hollowDrainHole: Bool = false
    var seatOnBuildPlate: Bool = true
}

enum PrinterBedPreset: String, CaseIterable, Identifiable, Sendable {
    case bambu256
    case prusaMK4
    case ender3
    case mini180

    var id: String { rawValue }

    var name: String {
        switch self {
        case .bambu256: "Bambu X1/P1/A1"
        case .prusaMK4: "Prusa MK4"
        case .ender3: "Ender 3"
        case .mini180: "A1 / Prusa Mini"
        }
    }

    /// Build volume in millimeters (X width, Y depth, Z height).
    var volumeMM: SIMD3<Float> {
        switch self {
        case .bambu256: SIMD3(256, 256, 256)
        case .prusaMK4: SIMD3(250, 210, 220)
        case .ender3: SIMD3(220, 220, 250)
        case .mini180: SIMD3(180, 180, 180)
        }
    }

    func fits(_ dimensionsMM: SIMD3<Float>) -> Bool {
        let fitsNormal = dimensionsMM.x <= volumeMM.x && dimensionsMM.y <= volumeMM.y && dimensionsMM.z <= volumeMM.z
        let fitsRotated90 = dimensionsMM.y <= volumeMM.x && dimensionsMM.x <= volumeMM.y && dimensionsMM.z <= volumeMM.z
        return fitsNormal || fitsRotated90
    }
}

enum PrintExportFormat: String, CaseIterable, Identifiable, Sendable {
    case threeMF = "3mf"
    case stl
    case obj
    case usdz

    var id: String { rawValue }

    var title: String {
        switch self {
        case .threeMF: "3MF (Recommended)"
        case .stl: "STL (Binary)"
        case .obj: "OBJ Mesh"
        case .usdz: "USDZ (Textured)"
        }
    }

    var shortTitle: String {
        switch self {
        case .threeMF: "3MF"
        case .stl: "STL"
        case .obj: "OBJ"
        case .usdz: "USDZ"
        }
    }

    var fileExtension: String { rawValue }

    var subtitle: String {
        switch self {
        case .threeMF: "Compact 3MF with embedded millimeter units for Bambu Studio, PrusaSlicer, Orca & Cura."
        case .stl: "Universal binary STL in millimeters, Z-up, seated flat on build plate."
        case .obj: "Wavefront OBJ in millimeters, Z-up, seated flat on build plate."
        case .usdz: "Original textured Apple 3D scan."
        }
    }
}
