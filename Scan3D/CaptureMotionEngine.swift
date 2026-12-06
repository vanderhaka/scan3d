import Foundation
import simd

/// 6-DOF IMU stability gate + 36-sector (10°) 360° angular-bin coverage controller.
///
/// Solves two core photogrammetry bottlenecks simultaneously:
/// 1. **Accuracy (Anti-Blur):** Blocks rapid shutter assist while the phone is actively swinging
///    (`angularSpeed > maxAngularSpeedRadPerSec` or `linearAccel > maxLinearAccelG`), waiting for
///    natural micro-steadiness so every captured frame is razor-sharp.
/// 2. **Speed (Smart Uncovered-Sector Trigger):** Fires in ~280 ms the moment you enter a new
///    uncovered 10° azimuth sector instead of waiting on a blind 750–850 ms timer, while suppressing
///    wasteful duplicate shots in already-covered sectors.
struct CaptureMotionEngine: Sendable {
    static let sectorCount = 36 // 10 degrees per sector around 360°

    struct IMUSample: Sendable {
        let attitude: simd_quatd
        /// Instantaneous rotation rate magnitude in rad/s.
        let angularSpeedRadPerSec: Double
        /// Instantaneous linear user acceleration magnitude in g.
        let linearAccelG: Double
        let timestamp: TimeInterval
    }

    struct TriggerConfig: Sendable {
        let uncoveredMinGapSeconds: Double
        let coveredMinGapSeconds: Double
        let minRotationDeltaDegrees: Double
        let maxAngularSpeedRadPerSec: Double
        let maxLinearAccelG: Double

        static func forDetail(_ detail: CaptureDetail) -> TriggerConfig {
            switch detail {
            case .fast:
                TriggerConfig(
                    uncoveredMinGapSeconds: 0.26,
                    coveredMinGapSeconds: 1.15,
                    minRotationDeltaDegrees: 3.5,
                    maxAngularSpeedRadPerSec: 0.78,
                    maxLinearAccelG: 0.22
                )
            case .standard:
                TriggerConfig(
                    uncoveredMinGapSeconds: 0.30,
                    coveredMinGapSeconds: 1.25,
                    minRotationDeltaDegrees: 3.5,
                    maxAngularSpeedRadPerSec: 0.65,
                    maxLinearAccelG: 0.18
                )
            case .high:
                TriggerConfig(
                    uncoveredMinGapSeconds: 0.34,
                    coveredMinGapSeconds: 1.10,
                    minRotationDeltaDegrees: 2.8,
                    maxAngularSpeedRadPerSec: 0.55,
                    maxLinearAccelG: 0.16
                )
            }
        }
    }

    private(set) var coveredSectors: [Bool] = Array(repeating: false, count: sectorCount)
    private(set) var currentSector: Int = 0
    private(set) var smoothedAngularSpeed: Double = 0
    private(set) var smoothedLinearAccel: Double = 0
    private(set) var lastAttitude: simd_quatd?
    private(set) var lastShotAttitude: simd_quatd?
    private(set) var lastShotTimestamp: TimeInterval = -.infinity
    private var referenceYawRadians: Double?

    var coveredSectorCount: Int {
        coveredSectors.reduce(0) { $0 + ($1 ? 1 : 0) }
    }

    var coverageFraction: Double {
        Double(coveredSectorCount) / Double(Self.sectorCount)
    }

    mutating func reset() {
        coveredSectors = Array(repeating: false, count: Self.sectorCount)
        currentSector = 0
        smoothedAngularSpeed = 0
        smoothedLinearAccel = 0
        lastAttitude = nil
        lastShotAttitude = nil
        lastShotTimestamp = -.infinity
        referenceYawRadians = nil
    }

    mutating func resetSectorsForNewPass() {
        coveredSectors = Array(repeating: false, count: Self.sectorCount)
        referenceYawRadians = nil
    }

    /// Feeds a fresh 30–60 Hz `CMDeviceMotion` sample.
    mutating func update(with sample: IMUSample) {
        let alpha = 0.35
        smoothedAngularSpeed = smoothedAngularSpeed * (1.0 - alpha) + sample.angularSpeedRadPerSec * alpha
        smoothedLinearAccel = smoothedLinearAccel * (1.0 - alpha) + sample.linearAccelG * alpha
        lastAttitude = sample.attitude

        let yaw = Self.horizontalYawRadians(from: sample.attitude)
        if referenceYawRadians == nil {
            referenceYawRadians = yaw
        }
        let relYaw = yaw - (referenceYawRadians ?? 0)
        currentSector = Self.sectorIndex(forYawRadians: relYaw)
    }

    /// Marks that a shot was captured (either auto-captured by RealityKit or manually/rapid triggered).
    mutating func markShotCaptured(at timestamp: TimeInterval) {
        lastShotTimestamp = timestamp
        if let att = lastAttitude {
            lastShotAttitude = att
            coveredSectors[currentSector] = true
        }
    }

    func isSteady(config: TriggerConfig) -> Bool {
        smoothedAngularSpeed <= config.maxAngularSpeedRadPerSec
            && smoothedLinearAccel <= config.maxLinearAccelG
    }

    func rotationDeltaDegreesSinceLastShot() -> Double {
        guard let current = lastAttitude else { return 0 }
        guard let previous = lastShotAttitude else { return 90 }
        let dot = min(1.0, abs(simd_dot(current.vector, previous.vector)))
        return 2.0 * acos(dot) * (180.0 / .pi)
    }

    /// Returns true when the Rapid Capture controller should snap a frame RIGHT NOW.
    func shouldTriggerShot(at timestamp: TimeInterval, config: TriggerConfig) -> Bool {
        guard lastAttitude != nil else { return false }
        guard isSteady(config: config) else { return false }

        let elapsed = timestamp - lastShotTimestamp
        let rotDelta = rotationDeltaDegreesSinceLastShot()
        let inUncoveredSector = !coveredSectors[currentSector]

        if inUncoveredSector {
            return elapsed >= config.uncoveredMinGapSeconds && rotDelta >= config.minRotationDeltaDegrees
        } else {
            // Already have this 10° sector: only snap again if camera moved significantly in pitch/elevation.
            return elapsed >= config.coveredMinGapSeconds && rotDelta >= max(7.5, config.minRotationDeltaDegrees * 2.0)
        }
    }

    /// Extracts gravity-referenced horizontal heading (yaw around world Z) from a CoreMotion quaternion.
    static func horizontalYawRadians(from q: simd_quatd) -> Double {
        // Project device's -Z (camera look ray) onto the horizontal XY plane in CoreMotion's Z-up world frame.
        let look = q.act(SIMD3<Double>(0, 0, -1))
        if look.x * look.x + look.y * look.y > 1e-6 {
            return atan2(look.y, look.x)
        }
        // Fallback when pointing straight down/up: use device's +Y axis projected onto XY.
        let up = q.act(SIMD3<Double>(0, 1, 0))
        return atan2(up.y, up.x)
    }

    static func sectorIndex(forYawRadians yaw: Double) -> Int {
        var norm = yaw.truncatingRemainder(dividingBy: 2.0 * .pi)
        if norm < 0 { norm += 2.0 * .pi }
        let bin = Int((norm / (2.0 * .pi)) * Double(sectorCount))
        return max(0, min(sectorCount - 1, bin))
    }
}
