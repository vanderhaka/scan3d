import Foundation
import simd

/// Thread-safe Swift wrapper around the C++17 KinectFusion-style volumetric TSDF LiDAR depth integrator.
///
/// Fuses dozens to hundreds of 60 Hz ARKit `smoothedSceneDepth` frames (filtering strictly by
/// confidence & silhouette edge discontinuities) into a 2.5–6.5 mm voxel SDF grid, then extracts
/// a clean outward-oriented triangle mesh via C++17 Marching Tetrahedra.
final class TSDFVolumeEngine: @unchecked Sendable {
    let originMeters: SIMD3<Float>
    let voxelSizeMeters: Float
    let dimensions: SIMD3<Int32>
    let truncationMeters: Float

    private let lock = NSLock()
    private var handle: OpaquePointer?

    /// Creates a centered cubic TSDF volume around `centerMeters` with half-extent `halfExtentMeters`.
    init?(
        centerMeters: SIMD3<Float>,
        halfExtentMeters: Float,
        gridResolution: Int = 128
    ) {
        let clampedRes = max(24, min(160, gridResolution))
        let side = max(0.10, halfExtentMeters * 2.0)
        let voxel = side / Float(clampedRes)
        let origin = centerMeters - SIMD3(repeating: side * 0.5)
        let trunc = max(voxel * 3.0, 0.014)

        guard let ptr = scan3d_tsdf_create(
            origin.x, origin.y, origin.z,
            voxel,
            Int32(clampedRes), Int32(clampedRes), Int32(clampedRes),
            trunc
        ) else {
            return nil
        }

        self.originMeters = origin
        self.voxelSizeMeters = voxel
        self.dimensions = SIMD3(Int32(clampedRes), Int32(clampedRes), Int32(clampedRes))
        self.truncationMeters = trunc
        self.handle = ptr
    }

    deinit {
        lock.withLock {
            if let handle {
                scan3d_tsdf_destroy(handle)
                self.handle = nil
            }
        }
    }

    var integratedFrameCount: Int {
        lock.withLock {
            guard let handle else { return 0 }
            return Int(scan3d_tsdf_frame_count(handle))
        }
    }

    /// Integrates one float32 depth frame (in meters) and optional uint8 ARKit confidence map (`0=low, 1=med, 2=high`).
    func integrate(
        depthMeters: UnsafePointer<Float>,
        confidenceMap: UnsafePointer<UInt8>?,
        width: Int,
        height: Int,
        worldToCamera: simd_float4x4,
        fx: Float,
        fy: Float,
        cx: Float,
        cy: Float,
        acceptMediumConfidence: Bool = false
    ) {
        var matrix = worldToCamera
        lock.withLock {
            guard let handle else { return }
            withUnsafePointer(to: &matrix) { matPtr in
                matPtr.withMemoryRebound(to: Float.self, capacity: 16) { floatPtr in
                    scan3d_tsdf_integrate(
                        handle,
                        depthMeters,
                        confidenceMap,
                        Int32(width),
                        Int32(height),
                        floatPtr,
                        fx,
                        fy,
                        cx,
                        cy,
                        acceptMediumConfidence ? 1 : 0
                    )
                }
            }
        }
    }

    /// Extracts the fused mesh in **meters** (Y-up ARKit world coordinates, ready for USDZ export or `PrintMesh`!).
    func extractMeshMeters(minWeight: Float = 2.0) -> (vertices: [SIMD3<Float>], triangles: [SIMD3<UInt32>])? {
        let raw: Scan3DMeshBuffer = lock.withLock {
            guard let handle else { return Scan3DMeshBuffer(verticesXYZ: nil, uvsXY: nil, indices: nil, vertexCount: 0, triangleCount: 0) }
            return scan3d_tsdf_extract_mesh(handle, minWeight)
        }
        defer { scan3d_free_mesh_buffer(raw) }
        guard raw.vertexCount > 0, raw.triangleCount > 0,
              let vPtr = raw.verticesXYZ, let iPtr = raw.indices else {
            return nil
        }

        var verts = [SIMD3<Float>]()
        verts.reserveCapacity(raw.vertexCount)
        for i in 0..<raw.vertexCount {
            verts.append(SIMD3(vPtr[i * 3 + 0], vPtr[i * 3 + 1], vPtr[i * 3 + 2]))
        }

        var tris = [SIMD3<UInt32>]()
        tris.reserveCapacity(raw.triangleCount)
        for t in 0..<raw.triangleCount {
            tris.append(SIMD3(iPtr[t * 3 + 0], iPtr[t * 3 + 1], iPtr[t * 3 + 2]))
        }
        return (verts, tris)
    }
}
