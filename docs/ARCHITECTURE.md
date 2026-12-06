# Architecture

Scan3D is a zero-cloud, on-device iOS app written in **Swift 6** + **C++17** with no external package dependencies (only vendored MIT `meshoptimizer` and our own C++17 `GeometryEngine`).

## Pipeline Overview

```
Capture                                 Curate & Reconstruct                  3D Print Studio & Export
────────────────────────────────────    ──────────────────────────────────    ─────────────────────────────────────
ObjectCaptureSession (Photo + LiDAR) ─▶ FrameCurator (Laplacian + Pose)   ─▶ PrintMesh Pipeline (Swift + C++17)
  + CaptureMotionEngine (IMU + 360°)    ─▶ PhotogrammetrySession (.reduced)     • Weld, Debris, Hole Fill, Auto-Orient
                                        └─ Optional: Tools/MacReconstruct       • Mirror / Symmetry, XY Fit Offset
LiDARMeshScanView (60 Hz Depth)      ─▶ TSDFVolumeEngine (C++17 TSDF)     ─▶    • Loop Subdivide, Texture Emboss
                                        └─ Marching Tetrahedra (.usdz)          • Bilateral Denoise, SDF Hollowing
Files / AirDrop (.usdz, .stl, .obj)  ─▶ ScanLibrary (SceneKit USDZ conv)  ─▶    • Flat Base Cut + QEM (meshoptimizer)
                                                                                └─ 3MF (Single / Multi-Color / Split),
                                                                                   Binary STL, OBJ, 1:1 mm SVG / DXF
```

## Source Layout

### App & Capture (`Scan3D/`)
| File | Role |
| --- | --- |
| `Scan3DApp.swift` | App entry point, `.onOpenURL` handler for `.usdz`/`.stl`/`.obj`, startup temp cleanup |
| `ScanLibraryView.swift` | Library grid, Quick Look thumbnails, search/sort, import picker |
| `ScanLibrary.swift` | Atomic storage in Application Support (excluded from iCloud backup), STL/OBJ → USDZ conversion via SceneKit |
| `ObjectScanView.swift` | Guided `ObjectCaptureSession` camera, 360° coverage ring HUD, point-cloud PiP, reconstruction + Error 6 retry |
| `CaptureMotionEngine.swift` | 6-DOF IMU stability gate and 36-sector (10°) angular coverage tracker |
| `FrameCurator.swift` | Parallel `vImage` Laplacian sharpness + exposure scoring and pose angular deduplication |
| `LiDARMeshScanView.swift` | Real-time HD TSDF depth fusion scanner + ARKit Room Mesh mode |
| `TSDFVolumeEngine.swift` | Thread-safe Swift wrapper around C++17 `Scan3DTSDFVolume` |

### 3D Print Studio & Geometry (`Scan3D/`)
| File | Role |
| --- | --- |
| `ScanPreviewView.swift` | Interactive RealityKit 3D studio, build plate, 2-point caliper, live cut/slice planes, tabs |
| `ARQuickLookView.swift` | 1:1 actual-size AR preview (`QLPreviewController`) |
| `PrintMesh.swift` | Core millimeter Z-up mesh representation, diagnostics, print time/PLA estimator, full prep pipeline |
| `PrintMeshRepair.swift` | Spatial welding, floating-island removal, hole filling, hole-aware flat-base cut, QEM bridge |
| `PrintMeshAdvanced.swift` | Loop subdivision, Bilateral denoising, texture relief embossing, Auto-Orient, SDF remesh/hollowing |
| `PrintMeshMakerTools.swift` | 2D CAD cross-section slicer (`SVG`/`DXF`), Mirror X, Symmetry repair, XY Fit offset, Split-in-Two |
| `TextureColorSampler.swift` | K-means texture color quantization for multi-color AMS/MMU 3MF exports |
| `ThreeMFEncoder.swift` | Streaming zlib `.3mf` encoder (single, multi-color `<m:colorgroup>`, and multi-object split plates) |

### Native C++17 Engines (`Scan3D/Vendor/`)
| Path | Role |
| --- | --- |
| `Vendor/GeometryEngine/PrintGeometryEngine.h/.cpp` | Loop Subdivision, Narrow-Band SDF + Marching Tetrahedra hollowing, Bilateral Normal Filtering, Volumetric TSDF Depth Fusion |
| `Vendor/meshoptimizer/` | MIT `meshoptimizer` QEM simplifier with absolute mm error & flat-base vertex lock |

### Companion CLI & Tests
- `Tools/MacReconstruct/` — macOS Apple Silicon SwiftPM CLI for `.full` / `.raw` `PhotogrammetrySession` builds.
- `Scan3DTests/` — Swift Testing suite covering geometry, exporters, library I/O, and all 4 scanner algorithms.
