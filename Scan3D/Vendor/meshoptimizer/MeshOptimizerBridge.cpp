#include "MeshOptimizerBridge.h"
#include "meshoptimizer.h"
#include <math.h>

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
) {
    if (!indices || !positionsXYZ || indexCount < 3 || (indexCount % 3) != 0 || vertexCount < 3) {
        return indexCount;
    }
    if (!isfinite(maxErrorMM) || maxErrorMM <= 0.0f) {
        return indexCount;
    }

    size_t safeTarget = targetIndexCount;
    if (safeTarget > indexCount) {
        safeTarget = indexCount;
    }
    safeTarget -= (safeTarget % 3);

    unsigned int options = meshopt_SimplifyErrorAbsolute | meshopt_SimplifyPreserveFolds;
    if (lockBorder != 0) {
        options |= meshopt_SimplifyLockBorder;
    }

    float resultError = 0.0f;
    size_t simplifiedCount = meshopt_simplifyWithUpdate(
        indices,
        indexCount,
        positionsXYZ,
        vertexCount,
        sizeof(float) * 3,
        nullptr,
        0,
        nullptr,
        0,
        vertexLock,
        safeTarget,
        maxErrorMM,
        options,
        &resultError
    );

    if (outResultErrorMM) {
        *outResultErrorMM = resultError;
    }

    return simplifiedCount;
}
