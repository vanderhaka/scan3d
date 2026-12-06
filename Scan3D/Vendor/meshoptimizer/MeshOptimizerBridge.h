#ifndef MeshOptimizerBridge_h
#define MeshOptimizerBridge_h

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/// Simplifies a triangle mesh in-place using meshoptimizer's Garland-Heckbert QEM
/// edge-collapse simplifier with optimal vertex placement (`meshopt_simplifyWithUpdate`).
///
/// - Parameters:
///   - indices: In/out triangle index buffer (3 * triangleCount entries).
///   - indexCount: Number of indices in `indices` (must be a multiple of 3).
///   - positionsXYZ: In/out packed float3 vertex positions (3 * vertexCount floats, in mm).
///   - vertexCount: Number of vertices.
///   - vertexLock: Optional per-vertex lock mask (`1` = lock vertex in place, e.g. flat print base).
///   - targetIndexCount: Minimum desired index count (clamped to `<= indexCount`).
///   - maxErrorMM: Maximum allowed geometric deviation in millimeters (absolute error).
///   - lockBorder: Non-zero to lock open boundary edges so holes are preserved/not torn.
///   - outResultErrorMM: Optional output pointer receiving achieved geometric error in mm.
/// - Returns: Resulting index count (always a multiple of 3).
size_t scan3d_simplify_mesh_qem(
    uint32_t *indices,
    size_t indexCount,
    float *positionsXYZ,
    size_t vertexCount,
    const uint8_t *vertexLock,
    size_t targetIndexCount,
    float maxErrorMM,
    int lockBorder,
    float *outResultErrorMM
);

#ifdef __cplusplus
}
#endif

#endif /* MeshOptimizerBridge_h */
