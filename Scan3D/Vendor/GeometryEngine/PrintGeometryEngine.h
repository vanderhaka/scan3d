#ifndef PrintGeometryEngine_h
#define PrintGeometryEngine_h

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float *verticesXYZ;     // 3 * vertexCount floats (caller frees via scan3d_free_mesh_buffer)
    float *uvsXY;           // 2 * vertexCount floats, or NULL if no UVs
    uint32_t *indices;      // 3 * triangleCount uint32s
    size_t vertexCount;
    size_t triangleCount;
} Scan3DMeshBuffer;

void scan3d_free_mesh_buffer(Scan3DMeshBuffer buffer);

/// Performs one pass of Loop Subdivision (1 triangle -> 4 triangles) with exact Loop
/// interior/boundary weights and smooth UV interpolation.
Scan3DMeshBuffer scan3d_loop_subdivide(
    const float *verticesXYZ,
    const float *uvsXY,
    size_t vertexCount,
    const uint32_t *indices,
    size_t triangleCount
);

/// Voxelizes the mesh into an exact narrow-band Signed Distance Field (SDF) and extracts
/// a guaranteed 100% watertight, manifold Marching Cubes surface.
///
/// - Parameters:
///   - gridResolution: Voxel count along the longest bounding-box axis (e.g. 96..180).
///   - wallThicknessMM: If > 0, hollows the solid to an exact wall thickness in mm (`max(sdf, -(sdf + wall))`).
///   - drainHoleRadiusMM: If > 0 and hollowing is active, carves a circular bottom drain hole centered in XY.
Scan3DMeshBuffer scan3d_sdf_remesh_and_hollow(
    const float *verticesXYZ,
    size_t vertexCount,
    const uint32_t *indices,
    size_t triangleCount,
    int gridResolution,
    float wallThicknessMM,
    float drainHoleRadiusMM
);

/// Edge-preserving Bilateral Normal Filtering + iterative vertex fitting (Zheng et al. 2011).
/// Smooths photogrammetry surface chatter on flat and curved walls while preserving sharp
/// creases, 90-degree edges, and embossed surface relief.
///
/// Writes denoised positions into `outVerticesXYZ` (3 * vertexCount floats, allocated by caller).
void scan3d_bilateral_denoise(
    const float *verticesXYZ,
    size_t vertexCount,
    const uint32_t *indices,
    size_t triangleCount,
    int normalIterations,
    int vertexIterations,
    float sigmaRange,
    int lockFlatBaseZ,
    float *outVerticesXYZ
);

/// Opaque C++17 Truncated Signed Distance Field (TSDF) volume for real-time 60 Hz LiDAR depth fusion.
typedef struct Scan3DTSDFVolume Scan3DTSDFVolume;

Scan3DTSDFVolume *scan3d_tsdf_create(
    float originX,
    float originY,
    float originZ,
    float voxelSizeMeters,
    int dimX,
    int dimY,
    int dimZ,
    float truncationMeters
);

/// Fuses one LiDAR depth frame (ARKit camera convention: +X right, +Y up, -Z forward; +u right, +v down).
/// `worldToCameraColMajor` is a 16-float column-major 4x4 matrix (`simd_float4x4` layout).
void scan3d_tsdf_integrate(
    Scan3DTSDFVolume *volume,
    const float *depthMeters,
    const uint8_t *confidenceMap,
    int depthWidth,
    int depthHeight,
    const float *worldToCameraColMajor,
    float fx,
    float fy,
    float cx,
    float cy,
    int acceptMediumConfidence
);

int scan3d_tsdf_frame_count(const Scan3DTSDFVolume *volume);

/// Extracts a clean manifold triangle mesh from observed voxels (`weight >= minWeight`) via Marching Tetrahedra.
Scan3DMeshBuffer scan3d_tsdf_extract_mesh(
    const Scan3DTSDFVolume *volume,
    float minWeight
);

void scan3d_tsdf_destroy(Scan3DTSDFVolume *volume);

#ifdef __cplusplus
}
#endif

#endif /* PrintGeometryEngine_h */
