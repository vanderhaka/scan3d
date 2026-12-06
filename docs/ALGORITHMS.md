# Scanner & Geometry Algorithms

A concise guide to the core algorithms driving capture speed, mesh accuracy, and print reliability in Scan3D.

---

## 1. Pre-Reconstruction Smart Frame Curation (`FrameCurator.swift`)
Photogrammetry feature matching scales as $O(N^2)$ in `.unordered` mode, and even a small fraction of motion-blurred or duplicate frames degrades multi-view stereo depth maps.

1. **Laplacian Variance Sharpness:** Decodes a hardware-accelerated 512 px thumbnail per photo, crops the central 60% object ROI, converts to luma, and convolves with a $3\times 3$ Laplacian kernel via Accelerate `vImageConvolve_PlanarF`. Higher variance = crisper surface focus.
2. **Exposure Penalty:** Down-weights frames with excessive pure-black (`< 8`) or blown-white (`> 247`) pixel clipping.
3. **Angular Pose Deduplication:** Reads each frame's 6-DOF camera orientation from iOS 18 `PhotogrammetrySample(contentsOf:)`, sorts sharpest-first, and keeps the crispest shot within each `2.0°–4.5°` angular cone (respecting a safety floor so coverage never drops).
4. **Zero-Copy APFS Linking:** Hard-links kept shots **and** their companion depth/gravity/mask sidecars into `CuratedImages/`, leaving raw captures untouched for fallback retries or Mac export.

---

## 2. 6-DOF IMU Stability + 360° Coverage Engine (`CaptureMotionEngine.swift`)
Replaces blind timer-based rapid shooting with sensor-driven capture:
- **Anti-Blur Stability Gate:** Reads 30 Hz `CMDeviceMotion` angular velocity (`rotationRate`) and linear acceleration (`userAcceleration`), suppressing rapid triggers while the phone is swinging so shots land during natural micro-steadiness.
- **36-Sector (10°) Coverage Map:** Projects gravity-referenced camera heading into 36 azimuth bins. Entering an uncovered sector while steady triggers in **~280 ms**, while already-covered sectors suppress redundant frames.

---

## 3. Volumetric TSDF LiDAR Depth Fusion (`PrintGeometryEngine.cpp`, `TSDFVolumeEngine.swift`)
ARKit's built-in `ARMeshAnchor` uses a coarse ~4–8 cm voxel grid meant for room occlusion. For faster, denser local object scans, Scan3D implements a KinectFusion-style **Truncated Signed Distance Field (TSDF)** in C++17:
- Allocates a $128^3$ quantized voxel grid (`int16_t` TSDF + `uint16_t` weight, ~8 MB RAM) centered on the object via center-pixel LiDAR depth (`2.5–6.5 mm` voxels depending on volume preset).
- Integrates 60 Hz `ARFrame.smoothedSceneDepth` frames in the ARKit camera frame (`+X` right, `+Y` up, `-Z` forward), rejecting `low` confidence pixels and silhouette flying pixels (`> 4.5 cm` neighbor depth jump).
- Averaging 50–150 frames cancels LiDAR frame jitter by $\sim\sqrt{N}$, then **Marching Tetrahedra** extracts a clean manifold mesh over well-observed voxels (`weight >= minWeight`) in `< 0.5 s`.

---

## 4. Edge-Preserving Bilateral Normal Filtering (`PrintGeometryEngine.cpp`)
Standard isotropic Laplacian/Taubin smoothing rounds off sharp 90° edges and embossed text. Scan3D uses **Bilateral Normal Filtering** (Zheng et al., 2011):
1. Filters each triangle's unit normal over its 1-ring neighborhood using both a spatial Gaussian ($\sigma_s = 1.25 \times \text{avgEdge}$) and a normal-range Gaussian ($\sigma_r \in [0.25, 0.44]$), giving near-zero weight across sharp creases.
2. Iteratively updates vertex positions to align faces with their filtered normals (clamped per step to avoid folds, with flat build-plate vertices locked on $Z$).

---

## 5. Watertight Print Prep, QEM & SDF Hollowing (`PrintMesh*.swift`, `PrintGeometryEngine.cpp`)
- **QEM Simplification (`meshoptimizer`):** Garland-Heckbert quadric simplification with `meshopt_SimplifyErrorAbsolute | meshopt_SimplifyPreserveFolds` and `vertexLock` on flat cut bases.
- **Hole-Aware Flat-Base Cut:** Exact 3-state vertex classification + Earcut polygon triangulation with outer/inner hole bridging so hollow objects (mugs, vases) remain hollow when trimmed.
- **Narrow-Band SDF Remesh & Hollowing:** Exact point-to-triangle distance + Z-ray parity sign + offset shell $\max(\text{sdf}, -(\text{sdf} + t))$ + optional bottom drain cylinder, extracted watertight via Marching Tetrahedra.
