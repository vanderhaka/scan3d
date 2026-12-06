#include "PrintGeometryEngine.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <unordered_map>
#include <vector>

namespace {

struct Vec3 {
    float x, y, z;
};

struct Vec2 {
    float u, v;
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float lengthSq(Vec3 a) { return dot(a, a); }
inline float length(Vec3 a) { return std::sqrt(lengthSq(a)); }

inline uint64_t edgeKey(uint32_t a, uint32_t b) {
    uint32_t lo = a < b ? a : b;
    uint32_t hi = a < b ? b : a;
    return (uint64_t(lo) << 32) | uint64_t(hi);
}

Scan3DMeshBuffer makeOutputBuffer(
    const std::vector<Vec3> &verts,
    const std::vector<Vec2> &uvs,
    const std::vector<uint32_t> &indices
) {
    Scan3DMeshBuffer out = {nullptr, nullptr, nullptr, 0, 0};
    if (verts.empty() || indices.size() < 3) return out;

    out.vertexCount = verts.size();
    out.triangleCount = indices.size() / 3;
    out.verticesXYZ = static_cast<float *>(std::malloc(verts.size() * 3 * sizeof(float)));
    out.indices = static_cast<uint32_t *>(std::malloc(indices.size() * sizeof(uint32_t)));
    if (!out.verticesXYZ || !out.indices) {
        scan3d_free_mesh_buffer(out);
        return {nullptr, nullptr, nullptr, 0, 0};
    }

    for (size_t i = 0; i < verts.size(); ++i) {
        out.verticesXYZ[i * 3 + 0] = verts[i].x;
        out.verticesXYZ[i * 3 + 1] = verts[i].y;
        out.verticesXYZ[i * 3 + 2] = verts[i].z;
    }
    std::memcpy(out.indices, indices.data(), indices.size() * sizeof(uint32_t));

    if (uvs.size() == verts.size()) {
        out.uvsXY = static_cast<float *>(std::malloc(uvs.size() * 2 * sizeof(float)));
        if (out.uvsXY) {
            for (size_t i = 0; i < uvs.size(); ++i) {
                out.uvsXY[i * 2 + 0] = uvs[i].u;
                out.uvsXY[i * 2 + 1] = uvs[i].v;
            }
        }
    }

    return out;
}

// MARK: - Exact Point-to-Triangle Distance & Angle-Weighted Pseudonormal (Baerentzen & Aanaes 2005)

inline float pointToTriangleDistSq(Vec3 p, Vec3 a, Vec3 b, Vec3 c, int &outFeature) {
    // Returns squared distance and which Voronoi feature is closest:
    // 0=A, 1=B, 2=C, 3=AB, 4=BC, 5=CA, 6=face interior.
    Vec3 ab = b - a;
    Vec3 ac = c - a;
    Vec3 ap = p - a;
    float d1 = dot(ab, ap);
    float d2 = dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) { outFeature = 0; return lengthSq(ap); }

    Vec3 bp = p - b;
    float d3 = dot(ab, bp);
    float d4 = dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) { outFeature = 1; return lengthSq(bp); }

    float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        float v = d1 / (d1 - d3);
        outFeature = 3;
        return lengthSq(p - (a + ab * v));
    }

    Vec3 cp = p - c;
    float d5 = dot(ab, cp);
    float d6 = dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) { outFeature = 2; return lengthSq(cp); }

    float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        float w = d2 / (d2 - d6);
        outFeature = 5;
        return lengthSq(p - (a + ac * w));
    }

    float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        outFeature = 4;
        return lengthSq(p - (b + (c - b) * w));
    }

    float denom = 1.0f / (va + vb + vc);
    float v = vb * denom;
    float w = vc * denom;
    outFeature = 6;
    return lengthSq(p - (a + ab * v + ac * w));
}

// MARK: - Marching Tetrahedra (Guaranteed Crack-Free, 100% Manifold Isosurface Extraction)
//
// Each cube cell is decomposed into 6 Kuhn tetrahedra sharing consistent cube-diagonal edges,
// guaranteeing 100% watertight, ambiguity-free triangle meshes (unlike classic Marching Cubes
// which suffers from asymptotic-decider face ambiguity cracks on thin hollow walls!).

static const int kCubeCorners[8][3] = {
    {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
    {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1},
};

// 6 tetrahedra decomposing the unit cube along main diagonal (0 -> 6), all positively oriented.
static const int kKuhnTets[6][4] = {
    {0, 5, 1, 6},
    {0, 1, 2, 6},
    {0, 2, 3, 6},
    {0, 3, 7, 6},
    {0, 7, 4, 6},
    {0, 4, 5, 6},
};

// Tetrahedron edge list (6 edges connecting 4 vertices)
static const int kTetEdges[6][2] = {
    {0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}
};

// Marching Tetrahedra triangle table: for each 4-bit inside mask (bit i = vertex i has sdf < 0),
// up to 2 triangles given as edge indices into kTetEdges (-1 terminates).
// Oriented CCW when viewed from OUTSIDE (positive SDF side).
static const int kTetTriTable[16][7] = {
    {-1},                       // 0000
    {0, 3, 2, -1},              // 0001 (v0 inside)
    {0, 1, 4, -1},              // 0010 (v1 inside)
    {1, 4, 2, 2, 4, 3, -1},     // 0011 (v0, v1 inside)
    {1, 2, 5, -1},              // 0100 (v2 inside)
    {0, 3, 5, 0, 5, 1, -1},     // 0101 (v0, v2 inside)
    {0, 2, 5, 0, 5, 4, -1},     // 0110 (v1, v2 inside)
    {3, 5, 4, -1},              // 0111 (v3 outside)
    {3, 4, 5, -1},              // 1000 (v3 inside)
    {0, 4, 5, 0, 5, 2, -1},     // 1001 (v0, v3 inside)
    {0, 1, 5, 0, 5, 3, -1},     // 1010 (v1, v3 inside)
    {1, 5, 2, -1},              // 1011 (v2 outside)
    {1, 2, 3, 1, 3, 4, -1},     // 1100 (v2, v3 inside)
    {0, 4, 1, -1},              // 1101 (v1 outside)
    {0, 2, 3, -1},              // 1110 (v0 outside)
    {-1},                       // 1111
};

} // namespace

void scan3d_free_mesh_buffer(Scan3DMeshBuffer buffer) {
    if (buffer.verticesXYZ) std::free(buffer.verticesXYZ);
    if (buffer.uvsXY) std::free(buffer.uvsXY);
    if (buffer.indices) std::free(buffer.indices);
}

Scan3DMeshBuffer scan3d_loop_subdivide(
    const float *verticesXYZ,
    const float *uvsXY,
    size_t vertexCount,
    const uint32_t *indices,
    size_t triangleCount
) {
    if (!verticesXYZ || !indices || vertexCount < 3 || triangleCount < 1) {
        return {nullptr, nullptr, nullptr, 0, 0};
    }

    const bool hasUV = (uvsXY != nullptr);

    std::vector<Vec3> verts(vertexCount);
    for (size_t i = 0; i < vertexCount; ++i) {
        verts[i] = {verticesXYZ[i * 3 + 0], verticesXYZ[i * 3 + 1], verticesXYZ[i * 3 + 2]};
    }
    std::vector<Vec2> uvs;
    if (hasUV) {
        uvs.resize(vertexCount);
        for (size_t i = 0; i < vertexCount; ++i) {
            uvs[i] = {uvsXY[i * 2 + 0], uvsXY[i * 2 + 1]};
        }
    }

    struct EdgeInfo {
        uint32_t a, b;
        uint32_t opp0 = UINT32_MAX;
        uint32_t opp1 = UINT32_MAX;
        uint32_t count = 0;
        uint32_t midIndex = UINT32_MAX;
    };

    std::unordered_map<uint64_t, EdgeInfo> edges;
    edges.reserve(triangleCount * 2);

    std::vector<std::vector<uint32_t>> neighbors(vertexCount);
    std::vector<std::vector<uint32_t>> boundaryNeighbors(vertexCount);

    for (size_t t = 0; t < triangleCount; ++t) {
        uint32_t i0 = indices[t * 3 + 0];
        uint32_t i1 = indices[t * 3 + 1];
        uint32_t i2 = indices[t * 3 + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;
        if (i0 == i1 || i1 == i2 || i0 == i2) continue;

        const uint32_t triE[3][3] = {{i0, i1, i2}, {i1, i2, i0}, {i2, i0, i1}};
        for (int e = 0; e < 3; ++e) {
            uint32_t u = triE[e][0], v = triE[e][1], opp = triE[e][2];
            uint64_t key = edgeKey(u, v);
            auto it = edges.find(key);
            if (it == edges.end()) {
                EdgeInfo info{std::min(u, v), std::max(u, v), opp, UINT32_MAX, 1, UINT32_MAX};
                edges.emplace(key, info);
                neighbors[u].push_back(v);
                neighbors[v].push_back(u);
            } else {
                if (it->second.count == 1) {
                    it->second.opp1 = opp;
                }
                it->second.count += 1;
            }
        }
    }

    for (const auto &kv : edges) {
        if (kv.second.count == 1) {
            boundaryNeighbors[kv.second.a].push_back(kv.second.b);
            boundaryNeighbors[kv.second.b].push_back(kv.second.a);
        }
    }

    // 1. Reposition original (even) vertices using Loop/Warren weights.
    std::vector<Vec3> outVerts(vertexCount);
    std::vector<Vec2> outUVs = uvs;

    for (size_t i = 0; i < vertexCount; ++i) {
        if (boundaryNeighbors[i].size() == 2) {
            uint32_t b0 = boundaryNeighbors[i][0];
            uint32_t b1 = boundaryNeighbors[i][1];
            outVerts[i] = verts[i] * 0.75f + (verts[b0] + verts[b1]) * 0.125f;
        } else if (!boundaryNeighbors[i].empty()) {
            // Non-manifold / corner boundary vertex — keep pinned.
            outVerts[i] = verts[i];
        } else {
            const auto &nb = neighbors[i];
            size_t n = nb.size();
            if (n < 3) {
                outVerts[i] = verts[i];
            } else {
                float beta = (n == 3) ? (3.0f / 16.0f) : (3.0f / (8.0f * float(n)));
                Vec3 sum{0, 0, 0};
                for (uint32_t j : nb) sum = sum + verts[j];
                outVerts[i] = verts[i] * (1.0f - float(n) * beta) + sum * beta;
            }
        }
    }

    // 2. Create odd (edge midpoint) vertices.
    outVerts.reserve(vertexCount + edges.size());
    if (hasUV) outUVs.reserve(vertexCount + edges.size());

    for (auto &kv : edges) {
        auto &info = kv.second;
        info.midIndex = static_cast<uint32_t>(outVerts.size());

        Vec3 pos;
        if (info.count == 2 && info.opp0 != UINT32_MAX && info.opp1 != UINT32_MAX) {
            pos = (verts[info.a] + verts[info.b]) * 0.375f + (verts[info.opp0] + verts[info.opp1]) * 0.125f;
        } else {
            pos = (verts[info.a] + verts[info.b]) * 0.5f;
        }
        outVerts.push_back(pos);

        if (hasUV) {
            outUVs.push_back({
                0.5f * (uvs[info.a].u + uvs[info.b].u),
                0.5f * (uvs[info.a].v + uvs[info.b].v),
            });
        }
    }

    // 3. Emit 4 child triangles per input triangle preserving CCW winding.
    std::vector<uint32_t> outIndices;
    outIndices.reserve(triangleCount * 12);

    for (size_t t = 0; t < triangleCount; ++t) {
        uint32_t i0 = indices[t * 3 + 0];
        uint32_t i1 = indices[t * 3 + 1];
        uint32_t i2 = indices[t * 3 + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;
        if (i0 == i1 || i1 == i2 || i0 == i2) continue;

        uint32_t m01 = edges[edgeKey(i0, i1)].midIndex;
        uint32_t m12 = edges[edgeKey(i1, i2)].midIndex;
        uint32_t m20 = edges[edgeKey(i2, i0)].midIndex;

        outIndices.push_back(i0);  outIndices.push_back(m01); outIndices.push_back(m20);
        outIndices.push_back(m01); outIndices.push_back(i1);  outIndices.push_back(m12);
        outIndices.push_back(m20); outIndices.push_back(m12); outIndices.push_back(i2);
        outIndices.push_back(m01); outIndices.push_back(m12); outIndices.push_back(m20);
    }

    return makeOutputBuffer(outVerts, outUVs, outIndices);
}

Scan3DMeshBuffer scan3d_sdf_remesh_and_hollow(
    const float *verticesXYZ,
    size_t vertexCount,
    const uint32_t *indices,
    size_t triangleCount,
    int gridResolution,
    float wallThicknessMM,
    float drainHoleRadiusMM
) {
    if (!verticesXYZ || !indices || vertexCount < 3 || triangleCount < 1) {
        return {nullptr, nullptr, nullptr, 0, 0};
    }

    const int maxDim = std::max(24, std::min(gridResolution, 160));

    std::vector<Vec3> verts(vertexCount);
    Vec3 bmin{std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    Vec3 bmax{-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()};

    for (size_t i = 0; i < vertexCount; ++i) {
        Vec3 v{verticesXYZ[i * 3 + 0], verticesXYZ[i * 3 + 1], verticesXYZ[i * 3 + 2]};
        verts[i] = v;
        bmin.x = std::min(bmin.x, v.x); bmin.y = std::min(bmin.y, v.y); bmin.z = std::min(bmin.z, v.z);
        bmax.x = std::max(bmax.x, v.x); bmax.y = std::max(bmax.y, v.y); bmax.z = std::max(bmax.z, v.z);
    }

    Vec3 extent = bmax - bmin;
    float longest = std::max(extent.x, std::max(extent.y, extent.z));
    if (!std::isfinite(longest) || longest <= 1e-4f) {
        return {nullptr, nullptr, nullptr, 0, 0};
    }

    const float h = longest / float(maxDim);
    const int pad = 3;
    Vec3 origin{bmin.x - pad * h, bmin.y - pad * h, bmin.z - pad * h};

    const int nx = std::max(8, int(std::ceil(extent.x / h)) + 2 * pad + 1);
    const int ny = std::max(8, int(std::ceil(extent.y / h)) + 2 * pad + 1);
    const int nz = std::max(8, int(std::ceil(extent.z / h)) + 2 * pad + 1);
    const size_t totalNodes = size_t(nx) * size_t(ny) * size_t(nz);

    // Precompute face normals, vertex angle-weighted pseudonormals, and edge pseudonormals.
    std::vector<Vec3> faceNormals(triangleCount, {0, 0, 1});
    std::vector<Vec3> vertNormals(vertexCount, {0, 0, 0});
    std::unordered_map<uint64_t, Vec3> edgeNormals;
    edgeNormals.reserve(triangleCount * 2);

    for (size_t t = 0; t < triangleCount; ++t) {
        uint32_t i0 = indices[t * 3 + 0];
        uint32_t i1 = indices[t * 3 + 1];
        uint32_t i2 = indices[t * 3 + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;
        Vec3 a = verts[i0], b = verts[i1], c = verts[i2];
        Vec3 n = cross(b - a, c - a);
        float len = length(n);
        if (len <= 1e-10f) continue;
        Vec3 fn = n * (1.0f / len);
        faceNormals[t] = fn;

        // Angle-weighted vertex normals for exact SDF sign on convex/concave corners.
        auto angleAt = [](Vec3 p, Vec3 q, Vec3 r) -> float {
            Vec3 e1 = q - p, e2 = r - p;
            float l1 = length(e1), l2 = length(e2);
            if (l1 <= 1e-10f || l2 <= 1e-10f) return 0.0f;
            float cosA = std::max(-1.0f, std::min(1.0f, dot(e1, e2) / (l1 * l2)));
            return std::acos(cosA);
        };
        vertNormals[i0] = vertNormals[i0] + fn * angleAt(a, b, c);
        vertNormals[i1] = vertNormals[i1] + fn * angleAt(b, c, a);
        vertNormals[i2] = vertNormals[i2] + fn * angleAt(c, a, b);

        edgeNormals[edgeKey(i0, i1)] = edgeNormals[edgeKey(i0, i1)] + fn;
        edgeNormals[edgeKey(i1, i2)] = edgeNormals[edgeKey(i1, i2)] + fn;
        edgeNormals[edgeKey(i2, i0)] = edgeNormals[edgeKey(i2, i0)] + fn;
    }

    // 1. Narrow-band exact triangle distance + ray-parity sign along +Z for interior classification.
    //    We also track exact signed distance in a generous narrow band around the surface
    //    (wide enough to cover wallThicknessMM + 2 voxels!).
    const float bandRadius = std::max(h * 3.5f, (wallThicknessMM > 0.0f ? wallThicknessMM + h * 3.0f : h * 3.5f));
    const int bandCells = std::max(2, int(std::ceil(bandRadius / h)));

    std::vector<float> distSq(totalNodes, std::numeric_limits<float>::max());
    std::vector<int8_t> signField(totalNodes, 1);

    // Parity crossing counter along Z columns for robust inside/outside sign even on noisy scans.
    std::vector<int32_t> zCrossings(totalNodes, 0);

    auto nodeIdx = [nx, ny](int ix, int iy, int iz) -> size_t {
        return (size_t(iz) * size_t(ny) + size_t(iy)) * size_t(nx) + size_t(ix);
    };

    for (size_t t = 0; t < triangleCount; ++t) {
        uint32_t i0 = indices[t * 3 + 0];
        uint32_t i1 = indices[t * 3 + 1];
        uint32_t i2 = indices[t * 3 + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;
        Vec3 a = verts[i0], b = verts[i1], c = verts[i2];

        // A. Exact distance inside narrow band around triangle AABB.
        float txMin = std::min(a.x, std::min(b.x, c.x));
        float tyMin = std::min(a.y, std::min(b.y, c.y));
        float tzMin = std::min(a.z, std::min(b.z, c.z));
        float txMax = std::max(a.x, std::max(b.x, c.x));
        float tyMax = std::max(a.y, std::max(b.y, c.y));
        float tzMax = std::max(a.z, std::max(b.z, c.z));

        int ix0 = std::max(0, int(std::floor((txMin - origin.x) / h)) - bandCells);
        int iy0 = std::max(0, int(std::floor((tyMin - origin.y) / h)) - bandCells);
        int iz0 = std::max(0, int(std::floor((tzMin - origin.z) / h)) - bandCells);
        int ix1 = std::min(nx - 1, int(std::ceil((txMax - origin.x) / h)) + bandCells);
        int iy1 = std::min(ny - 1, int(std::ceil((tyMax - origin.y) / h)) + bandCells);
        int iz1 = std::min(nz - 1, int(std::ceil((tzMax - origin.z) / h)) + bandCells);

        for (int iz = iz0; iz <= iz1; ++iz) {
            float pz = origin.z + float(iz) * h;
            for (int iy = iy0; iy <= iy1; ++iy) {
                float py = origin.y + float(iy) * h;
                for (int ix = ix0; ix <= ix1; ++ix) {
                    float px = origin.x + float(ix) * h;
                    int feat = 6;
                    float d2 = pointToTriangleDistSq({px, py, pz}, a, b, c, feat);
                    size_t idx = nodeIdx(ix, iy, iz);
                    if (d2 < distSq[idx]) {
                        distSq[idx] = d2;
                        Vec3 pn;
                        switch (feat) {
                            case 0: pn = vertNormals[i0]; break;
                            case 1: pn = vertNormals[i1]; break;
                            case 2: pn = vertNormals[i2]; break;
                            case 3: pn = edgeNormals[edgeKey(i0, i1)]; break;
                            case 4: pn = edgeNormals[edgeKey(i1, i2)]; break;
                            case 5: pn = edgeNormals[edgeKey(i2, i0)]; break;
                            default: pn = faceNormals[t]; break;
                        }
                        Vec3 ref = (feat == 1) ? b : ((feat == 2) ? c : a);
                        signField[idx] = (dot(Vec3{px, py, pz} - ref, pn) >= 0.0f) ? 1 : -1;
                    }
                }
            }
        }

        // B. 2D XY triangle rasterization for Z-ray parity inside/outside determination.
        //    Slightly perturb grid XY by irrational epsilon to avoid exact edge hits.
        int rx0 = std::max(0, int(std::floor((txMin - origin.x) / h)));
        int ry0 = std::max(0, int(std::floor((tyMin - origin.y) / h)));
        int rx1 = std::min(nx - 1, int(std::ceil((txMax - origin.x) / h)));
        int ry1 = std::min(ny - 1, int(std::ceil((tyMax - origin.y) / h)));

        float denom = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
        if (std::abs(denom) <= 1e-10f) continue;
        float invDenom = 1.0f / denom;

        for (int iy = ry0; iy <= ry1; ++iy) {
            float py = origin.y + float(iy) * h + 1.37e-5f * h;
            for (int ix = rx0; ix <= rx1; ++ix) {
                float px = origin.x + float(ix) * h + 2.91e-5f * h;
                float w0 = ((b.y - c.y) * (px - c.x) + (c.x - b.x) * (py - c.y)) * invDenom;
                float w1 = ((c.y - a.y) * (px - c.x) + (a.x - c.x) * (py - c.y)) * invDenom;
                float w2 = 1.0f - w0 - w1;
                if (w0 >= 0.0f && w1 >= 0.0f && w2 >= 0.0f) {
                    float hitZ = w0 * a.z + w1 * b.z + w2 * c.z;
                    int iz = int(std::ceil((hitZ - origin.z) / h));
                    if (iz >= 0 && iz < nz) {
                        zCrossings[nodeIdx(ix, iy, iz)] += 1;
                    }
                }
            }
        }
    }

    // Build final SDF combining exact narrow-band distance with Z-parity interior sign.
    std::vector<float> sdf(totalNodes, bandRadius);
    for (int iy = 0; iy < ny; ++iy) {
        for (int ix = 0; ix < nx; ++ix) {
            int parity = 0;
            for (int iz = 0; iz < nz; ++iz) {
                size_t idx = nodeIdx(ix, iy, iz);
                parity ^= (zCrossings[idx] & 1);
                float d = (distSq[idx] < std::numeric_limits<float>::max())
                    ? std::sqrt(distSq[idx])
                    : bandRadius;
                float s = (parity != 0) ? -1.0f : 1.0f;
                sdf[idx] = s * d;
            }
        }
    }

    // Optional Hollowing + Bottom Drain Hole!
    // Solid shell of exact thickness `wallThicknessMM`:
    //   outer surface: sdf <= 0
    //   inner cavity:  sdf < -wallThicknessMM  =>  shell = max(sdf, -(sdf + wallThicknessMM))
    if (wallThicknessMM > 0.2f) {
        float cx = 0.5f * (bmin.x + bmax.x);
        float cy = 0.5f * (bmin.y + bmax.y);
        float drainTopZ = bmin.z + wallThicknessMM + h * 2.5f;

        for (int iz = 0; iz < nz; ++iz) {
            float pz = origin.z + float(iz) * h;
            for (int iy = 0; iy < ny; ++iy) {
                float py = origin.y + float(iy) * h;
                for (int ix = 0; ix < nx; ++ix) {
                    float px = origin.x + float(ix) * h;
                    size_t idx = nodeIdx(ix, iy, iz);
                    float outer = sdf[idx];
                    float inner = -(outer + wallThicknessMM);
                    float shell = std::max(outer, inner);

                    if (drainHoleRadiusMM > 0.5f && pz <= drainTopZ) {
                        float dx = px - cx;
                        float dy = py - cy;
                        float cylDist = std::sqrt(dx * dx + dy * dy) - drainHoleRadiusMM;
                        // Subtract drain cylinder from bottom wall: max(shell, -cylDist)
                        float drainCap = pz - drainTopZ;
                        float drainSDF = std::max(cylDist, drainCap);
                        shell = std::max(shell, -drainSDF);
                    }

                    sdf[idx] = shell;
                }
            }
        }
    }

    // 2. Extract 100% watertight manifold mesh via Marching Tetrahedra!
    std::vector<Vec3> outVerts;
    std::vector<uint32_t> outIndices;
    std::unordered_map<uint64_t, uint32_t> edgeVertCache;
    edgeVertCache.reserve(totalNodes / 4);

    auto getEdgeVertex = [&](size_t n0, size_t n1, Vec3 p0, Vec3 p1, float v0, float v1) -> uint32_t {
        uint64_t lo = uint64_t(n0 < n1 ? n0 : n1);
        uint64_t hi = uint64_t(n0 < n1 ? n1 : n0);
        uint64_t key = (lo << 32) | hi;
        auto it = edgeVertCache.find(key);
        if (it != edgeVertCache.end()) return it->second;

        float denom = v1 - v0;
        float t = (std::abs(denom) > 1e-9f) ? std::max(0.0f, std::min(1.0f, -v0 / denom)) : 0.5f;
        Vec3 pos = p0 + (p1 - p0) * t;
        uint32_t idx = static_cast<uint32_t>(outVerts.size());
        outVerts.push_back(pos);
        edgeVertCache.emplace(key, idx);
        return idx;
    };

    for (int iz = 0; iz < nz - 1; ++iz) {
        for (int iy = 0; iy < ny - 1; ++iy) {
            for (int ix = 0; ix < nx - 1; ++ix) {
                size_t cIdx[8];
                float cVal[8];
                Vec3 cPos[8];
                int insideCount = 0;

                for (int c = 0; c < 8; ++c) {
                    int gx = ix + kCubeCorners[c][0];
                    int gy = iy + kCubeCorners[c][1];
                    int gz = iz + kCubeCorners[c][2];
                    size_t id = nodeIdx(gx, gy, gz);
                    cIdx[c] = id;
                    cVal[c] = sdf[id];
                    cPos[c] = {origin.x + gx * h, origin.y + gy * h, origin.z + gz * h};
                    if (cVal[c] < 0.0f) insideCount += 1;
                }
                if (insideCount == 0 || insideCount == 8) continue;

                for (int t = 0; t < 6; ++t) {
                    int mask = 0;
                    for (int k = 0; k < 4; ++k) {
                        if (cVal[kKuhnTets[t][k]] < 0.0f) mask |= (1 << k);
                    }
                    if (mask == 0 || mask == 15) continue;

                    const int *triList = kTetTriTable[mask];
                    for (int ti = 0; triList[ti] != -1; ti += 3) {
                        uint32_t triVerts[3];
                        for (int k = 0; k < 3; ++k) {
                            int e = triList[ti + k];
                            int vA = kKuhnTets[t][kTetEdges[e][0]];
                            int vB = kKuhnTets[t][kTetEdges[e][1]];
                            triVerts[k] = getEdgeVertex(cIdx[vA], cIdx[vB], cPos[vA], cPos[vB], cVal[vA], cVal[vB]);
                        }
                        if (triVerts[0] != triVerts[1] && triVerts[1] != triVerts[2] && triVerts[0] != triVerts[2]) {
                            outIndices.push_back(triVerts[0]);
                            outIndices.push_back(triVerts[1]);
                            outIndices.push_back(triVerts[2]);
                        }
                    }
                }
            }
        }
    }

    std::vector<Vec2> emptyUVs;
    return makeOutputBuffer(outVerts, emptyUVs, outIndices);
}

// MARK: - Edge-Preserving Bilateral Normal Filtering (Zheng et al. 2011)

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
) {
    if (!verticesXYZ || !indices || !outVerticesXYZ || vertexCount == 0 || triangleCount == 0) {
        return;
    }

    std::vector<Vec3> verts(vertexCount);
    float minZ = std::numeric_limits<float>::max();
    for (size_t i = 0; i < vertexCount; ++i) {
        Vec3 v = {verticesXYZ[i * 3 + 0], verticesXYZ[i * 3 + 1], verticesXYZ[i * 3 + 2]};
        verts[i] = v;
        if (std::isfinite(v.z) && v.z < minZ) minZ = v.z;
    }

    std::vector<uint8_t> lockedZ(vertexCount, 0);
    if (lockFlatBaseZ) {
        for (size_t i = 0; i < vertexCount; ++i) {
            if (verts[i].z <= minZ + 0.15f) lockedZ[i] = 1;
        }
    }

    // Build vertex -> incident faces table (flat CSR-like offsets).
    std::vector<std::vector<uint32_t>> vertFaces(vertexCount);
    for (size_t f = 0; f < triangleCount; ++f) {
        uint32_t a = indices[f * 3 + 0];
        uint32_t b = indices[f * 3 + 1];
        uint32_t c = indices[f * 3 + 2];
        if (a >= vertexCount || b >= vertexCount || c >= vertexCount) continue;
        vertFaces[a].push_back(uint32_t(f));
        vertFaces[b].push_back(uint32_t(f));
        vertFaces[c].push_back(uint32_t(f));
    }

    // Compute initial face centroids, areas, normals, and average edge length for automatic sigma_s.
    std::vector<Vec3> centroids(triangleCount);
    std::vector<Vec3> normals(triangleCount);
    std::vector<float> areas(triangleCount, 0.0f);
    double edgeLenSum = 0.0;
    size_t edgeLenCount = 0;

    for (size_t f = 0; f < triangleCount; ++f) {
        uint32_t a = indices[f * 3 + 0];
        uint32_t b = indices[f * 3 + 1];
        uint32_t c = indices[f * 3 + 2];
        if (a >= vertexCount || b >= vertexCount || c >= vertexCount) {
            centroids[f] = {0, 0, 0};
            normals[f] = {0, 0, 1};
            continue;
        }
        Vec3 va = verts[a], vb = verts[b], vc = verts[c];
        centroids[f] = (va + vb + vc) * (1.0f / 3.0f);
        Vec3 cr = cross(vb - va, vc - va);
        float len = length(cr);
        areas[f] = 0.5f * len;
        normals[f] = (len > 1e-10f) ? (cr * (1.0f / len)) : Vec3{0, 0, 1};

        edgeLenSum += length(vb - va) + length(vc - vb) + length(va - vc);
        edgeLenCount += 3;
    }

    float avgEdge = (edgeLenCount > 0) ? float(edgeLenSum / double(edgeLenCount)) : 1.0f;
    float sigmaS = std::max(1e-4f, avgEdge * 1.25f);
    float invTwoSigmaSSq = 1.0f / (2.0f * sigmaS * sigmaS);
    float clampedSigmaR = std::max(0.08f, std::min(1.0f, sigmaRange));
    float invTwoSigmaRSq = 1.0f / (2.0f * clampedSigmaR * clampedSigmaR);

    // Build deduplicated 1-ring face neighbors (faces sharing at least one vertex).
    std::vector<std::vector<uint32_t>> faceNeighbors(triangleCount);
    std::vector<uint32_t> tmpNbrs;
    for (size_t f = 0; f < triangleCount; ++f) {
        uint32_t a = indices[f * 3 + 0];
        uint32_t b = indices[f * 3 + 1];
        uint32_t c = indices[f * 3 + 2];
        if (a >= vertexCount || b >= vertexCount || c >= vertexCount) continue;
        tmpNbrs.clear();
        for (uint32_t nf : vertFaces[a]) if (nf != f) tmpNbrs.push_back(nf);
        for (uint32_t nf : vertFaces[b]) if (nf != f) tmpNbrs.push_back(nf);
        for (uint32_t nf : vertFaces[c]) if (nf != f) tmpNbrs.push_back(nf);
        std::sort(tmpNbrs.begin(), tmpNbrs.end());
        tmpNbrs.erase(std::unique(tmpNbrs.begin(), tmpNbrs.end()), tmpNbrs.end());
        faceNeighbors[f] = tmpNbrs;
    }

    // Step 1: Iterative Bilateral Normal Filtering.
    int nIter = std::max(1, std::min(30, normalIterations));
    std::vector<Vec3> nextNormals(triangleCount);
    for (int iter = 0; iter < nIter; ++iter) {
        for (size_t f = 0; f < triangleCount; ++f) {
            Vec3 ni = normals[f];
            Vec3 ci = centroids[f];
            float ai = areas[f];
            if (ai <= 1e-12f) {
                nextNormals[f] = ni;
                continue;
            }
            Vec3 accum = ni * ai;
            for (uint32_t j : faceNeighbors[f]) {
                float aj = areas[j];
                if (aj <= 1e-12f) continue;
                Vec3 nj = normals[j];
                float spatialSq = lengthSq(ci - centroids[j]);
                float rangeSq = lengthSq(ni - nj);
                float ws = std::exp(-spatialSq * invTwoSigmaSSq);
                float wr = std::exp(-rangeSq * invTwoSigmaRSq);
                float w = aj * ws * wr;
                accum = accum + nj * w;
            }
            float len = length(accum);
            nextNormals[f] = (len > 1e-10f) ? (accum * (1.0f / len)) : ni;
        }
        normals.swap(nextNormals);
    }

    // Step 2: Iterative Vertex Position Update to align geometry with filtered normals (Sun/Zheng).
    int vIter = std::max(1, std::min(25, vertexIterations));
    float maxStep = avgEdge * 0.45f;
    std::vector<Vec3> nextVerts(vertexCount);
    for (int iter = 0; iter < vIter; ++iter) {
        // Recompute current centroids.
        for (size_t f = 0; f < triangleCount; ++f) {
            uint32_t a = indices[f * 3 + 0];
            uint32_t b = indices[f * 3 + 1];
            uint32_t c = indices[f * 3 + 2];
            if (a < vertexCount && b < vertexCount && c < vertexCount) {
                centroids[f] = (verts[a] + verts[b] + verts[c]) * (1.0f / 3.0f);
            }
        }

        for (size_t v = 0; v < vertexCount; ++v) {
            const auto &inc = vertFaces[v];
            if (inc.empty()) {
                nextVerts[v] = verts[v];
                continue;
            }
            Vec3 delta = {0, 0, 0};
            for (uint32_t f : inc) {
                Vec3 nf = normals[f];
                float proj = dot(nf, centroids[f] - verts[v]);
                delta = delta + nf * proj;
            }
            delta = delta * (1.0f / float(inc.size()));
            float dLen = length(delta);
            if (dLen > maxStep && dLen > 1e-9f) {
                delta = delta * (maxStep / dLen);
            }
            Vec3 updated = verts[v] + delta;
            if (lockedZ[v]) {
                updated.z = verts[v].z;
            }
            nextVerts[v] = updated;
        }
        verts.swap(nextVerts);
    }

    for (size_t i = 0; i < vertexCount; ++i) {
        outVerticesXYZ[i * 3 + 0] = verts[i].x;
        outVerticesXYZ[i * 3 + 1] = verts[i].y;
        outVerticesXYZ[i * 3 + 2] = verts[i].z;
    }
}

// MARK: - High-Density Volumetric TSDF LiDAR Depth Fusion (KinectFusion-style)

struct Scan3DTSDFVolume {
    Vec3 origin;
    float voxelSize;
    int dimX;
    int dimY;
    int dimZ;
    float truncation;
    int integratedFrames;
    std::vector<int16_t> tsdf;    // quantized [-32767..32767] -> [-1..1]
    std::vector<uint16_t> weight; // scaled by 4 (so 1.0 = 4, 0.25 = 1, max 1024)
};

Scan3DTSDFVolume *scan3d_tsdf_create(
    float originX,
    float originY,
    float originZ,
    float voxelSizeMeters,
    int dimX,
    int dimY,
    int dimZ,
    float truncationMeters
) {
    if (voxelSizeMeters <= 1e-4f || dimX < 8 || dimY < 8 || dimZ < 8) return nullptr;
    size_t total = size_t(dimX) * size_t(dimY) * size_t(dimZ);
    if (total > 8000000) return nullptr; // hard cap ~32 MB

    auto *vol = new Scan3DTSDFVolume();
    vol->origin = {originX, originY, originZ};
    vol->voxelSize = voxelSizeMeters;
    vol->dimX = dimX;
    vol->dimY = dimY;
    vol->dimZ = dimZ;
    vol->truncation = std::max(truncationMeters, voxelSizeMeters * 2.5f);
    vol->integratedFrames = 0;
    vol->tsdf.assign(total, int16_t(32767));
    vol->weight.assign(total, uint16_t(0));
    return vol;
}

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
) {
    if (!volume || !depthMeters || !worldToCameraColMajor || depthWidth <= 2 || depthHeight <= 2) return;

    // Column-major 4x4 matrix unpack (matches simd_float4x4 memory layout directly).
    const float m00 = worldToCameraColMajor[0],  m10 = worldToCameraColMajor[1],  m20 = worldToCameraColMajor[2];
    const float m01 = worldToCameraColMajor[4],  m11 = worldToCameraColMajor[5],  m21 = worldToCameraColMajor[6];
    const float m02 = worldToCameraColMajor[8],  m12 = worldToCameraColMajor[9],  m22 = worldToCameraColMajor[10];
    const float m03 = worldToCameraColMajor[12], m13 = worldToCameraColMajor[13], m23 = worldToCameraColMajor[14];

    const int nx = volume->dimX;
    const int ny = volume->dimY;
    const int nz = volume->dimZ;
    const float h = volume->voxelSize;
    const float trunc = volume->truncation;
    const float invTrunc = 1.0f / trunc;
    const float ox = volume->origin.x;
    const float oy = volume->origin.y;
    const float oz = volume->origin.z;

    const float dxX = m00 * h, dxY = m10 * h, dxZ = m20 * h;
    int16_t *tsdfData = volume->tsdf.data();
    uint16_t *weightData = volume->weight.data();

    constexpr float kMaxDepthEdgeJump = 0.045f; // 4.5 cm silhouette flying-pixel rejection
    constexpr uint16_t kMaxWeightScaled = 512;  // 128.0 full-weight frames

    for (int iz = 0; iz < nz; ++iz) {
        float wz = oz + float(iz) * h;
        size_t zBase = size_t(iz) * size_t(ny) * size_t(nx);

        for (int iy = 0; iy < ny; ++iy) {
            float wy = oy + float(iy) * h;
            size_t rowBase = zBase + size_t(iy) * size_t(nx);

            // Start of X scanline in camera space; increment by (dxX, dxY, dxZ) each step.
            float camX = m00 * ox + m01 * wy + m02 * wz + m03;
            float camY = m10 * ox + m11 * wy + m12 * wz + m13;
            float camZ = m20 * ox + m21 * wy + m22 * wz + m23;

            for (int ix = 0; ix < nx; ++ix, camX += dxX, camY += dxY, camZ += dxZ) {
                // ARKit camera looks along -Z.
                float depth = -camZ;
                if (depth < 0.12f || depth > 2.6f) continue;

                float invD = 1.0f / depth;
                float uf = fx * (camX * invD) + cx;
                float vf = fy * (-camY * invD) + cy;
                int u = int(std::lround(uf));
                int v = int(std::lround(vf));
                if (u <= 0 || u >= depthWidth - 1 || v <= 0 || v >= depthHeight - 1) continue;

                int pix = v * depthWidth + u;
                uint16_t addW = 4; // 1.0 scaled by 4
                if (confidenceMap) {
                    uint8_t conf = confidenceMap[pix];
                    if (conf == 0) continue; // reject low-confidence LiDAR pixels
                    if (conf == 1) {
                        if (!acceptMediumConfidence) continue;
                        addW = 1; // 0.25 weight for medium confidence
                    }
                }

                float measured = depthMeters[pix];
                if (!std::isfinite(measured) || measured < 0.12f || measured > 2.6f) continue;

                // Reject flying silhouette pixels where depth jumps sharply across a 1-pixel neighbor.
                float dL = depthMeters[pix - 1];
                float dR = depthMeters[pix + 1];
                float dU = depthMeters[pix - depthWidth];
                float dD = depthMeters[pix + depthWidth];
                if (std::abs(measured - dL) > kMaxDepthEdgeJump ||
                    std::abs(measured - dR) > kMaxDepthEdgeJump ||
                    std::abs(measured - dU) > kMaxDepthEdgeJump ||
                    std::abs(measured - dD) > kMaxDepthEdgeJump) {
                    continue;
                }

                float sdf = measured - depth;
                if (sdf < -trunc) continue; // deep behind observed surface: don't overwrite unseen back side

                float normalized = std::max(-1.0f, std::min(1.0f, sdf * invTrunc));
                size_t idx = rowBase + size_t(ix);

                uint16_t oldW = weightData[idx];
                float oldVal = float(tsdfData[idx]) * (1.0f / 32767.0f);
                float newVal = (oldVal * float(oldW) + normalized * float(addW)) / float(oldW + addW);
                tsdfData[idx] = int16_t(std::lround(std::max(-1.0f, std::min(1.0f, newVal)) * 32767.0f));
                uint32_t nextW = uint32_t(oldW) + uint32_t(addW);
                weightData[idx] = uint16_t(nextW > kMaxWeightScaled ? kMaxWeightScaled : nextW);
            }
        }
    }

    volume->integratedFrames += 1;
}

int scan3d_tsdf_frame_count(const Scan3DTSDFVolume *volume) {
    return volume ? volume->integratedFrames : 0;
}

Scan3DMeshBuffer scan3d_tsdf_extract_mesh(
    const Scan3DTSDFVolume *volume,
    float minWeight
) {
    if (!volume || volume->integratedFrames == 0) {
        return {nullptr, nullptr, nullptr, 0, 0};
    }

    const int nx = volume->dimX;
    const int ny = volume->dimY;
    const int nz = volume->dimZ;
    const float h = volume->voxelSize;
    const Vec3 origin = volume->origin;
    const uint16_t minWScaled = uint16_t(std::max(1.0f, std::round(minWeight * 4.0f)));

    auto nodeIdx = [nx, ny](int ix, int iy, int iz) -> size_t {
        return (size_t(iz) * size_t(ny) + size_t(iy)) * size_t(nx) + size_t(ix);
    };

    std::vector<Vec3> outVerts;
    std::vector<uint32_t> outIndices;
    std::unordered_map<uint64_t, uint32_t> edgeVertCache;
    edgeVertCache.reserve(65536);

    auto getEdgeVertex = [&](size_t n0, size_t n1, Vec3 p0, Vec3 p1, float v0, float v1) -> uint32_t {
        uint64_t lo = uint64_t(n0 < n1 ? n0 : n1);
        uint64_t hi = uint64_t(n0 < n1 ? n1 : n0);
        uint64_t key = (lo << 32) | hi;
        auto it = edgeVertCache.find(key);
        if (it != edgeVertCache.end()) return it->second;

        float denom = v1 - v0;
        float t = (std::abs(denom) > 1e-9f) ? std::max(0.0f, std::min(1.0f, -v0 / denom)) : 0.5f;
        Vec3 pos = p0 + (p1 - p0) * t;
        uint32_t idx = static_cast<uint32_t>(outVerts.size());
        outVerts.push_back(pos);
        edgeVertCache.emplace(key, idx);
        return idx;
    };

    const int16_t *tsdfData = volume->tsdf.data();
    const uint16_t *weightData = volume->weight.data();

    for (int iz = 0; iz < nz - 1; ++iz) {
        for (int iy = 0; iy < ny - 1; ++iy) {
            for (int ix = 0; ix < nx - 1; ++ix) {
                size_t cIdx[8];
                float cVal[8];
                Vec3 cPos[8];
                int insideCount = 0;
                bool allObserved = true;

                for (int c = 0; c < 8; ++c) {
                    int gx = ix + kCubeCorners[c][0];
                    int gy = iy + kCubeCorners[c][1];
                    int gz = iz + kCubeCorners[c][2];
                    size_t id = nodeIdx(gx, gy, gz);
                    if (weightData[id] < minWScaled) {
                        allObserved = false;
                        break;
                    }
                    cIdx[c] = id;
                    cVal[c] = float(tsdfData[id]) * (1.0f / 32767.0f);
                    cPos[c] = {origin.x + gx * h, origin.y + gy * h, origin.z + gz * h};
                    if (cVal[c] < 0.0f) insideCount += 1;
                }
                if (!allObserved || insideCount == 0 || insideCount == 8) continue;

                for (int t = 0; t < 6; ++t) {
                    int mask = 0;
                    for (int k = 0; k < 4; ++k) {
                        if (cVal[kKuhnTets[t][k]] < 0.0f) mask |= (1 << k);
                    }
                    if (mask == 0 || mask == 15) continue;

                    const int *triList = kTetTriTable[mask];
                    for (int ti = 0; triList[ti] != -1; ti += 3) {
                        uint32_t triVerts[3];
                        for (int k = 0; k < 3; ++k) {
                            int e = triList[ti + k];
                            int vA = kKuhnTets[t][kTetEdges[e][0]];
                            int vB = kKuhnTets[t][kTetEdges[e][1]];
                            triVerts[k] = getEdgeVertex(cIdx[vA], cIdx[vB], cPos[vA], cPos[vB], cVal[vA], cVal[vB]);
                        }
                        if (triVerts[0] != triVerts[1] && triVerts[1] != triVerts[2] && triVerts[0] != triVerts[2]) {
                            outIndices.push_back(triVerts[0]);
                            outIndices.push_back(triVerts[1]);
                            outIndices.push_back(triVerts[2]);
                        }
                    }
                }
            }
        }
    }

    std::vector<Vec2> emptyUVs;
    return makeOutputBuffer(outVerts, emptyUVs, outIndices);
}

void scan3d_tsdf_destroy(Scan3DTSDFVolume *volume) {
    delete volume;
}
