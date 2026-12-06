# Scan3D

An open-source, 100% on-device iOS 3D scanner and 3D-printing studio built with **SwiftUI**, **RealityKit**, **ARKit**, and **C++17**.

No subscriptions, no cloud uploads, no watermarks — scan physical parts with LiDAR + photogrammetry, repair and prepare them right on your phone, and export slicer-ready **3MF / STL / OBJ** or **1:1 mm 2D CAD SVG / DXF** profiles.

<p align="center">
  <img src="docs/screenshots/studio-textured-smooth.jpg" alt="Textured Smooth Studio View" width="260" />
  <img src="docs/screenshots/studio-print-mesh.jpg" alt="Print Mesh on Build Plate" width="260" />
  <img src="docs/screenshots/ar-quicklook.jpg" alt="1:1 AR Quick Look Preview" width="260" />
</p>

---

## Features

### Capture Engines
- **Photogrammetry Object Capture** with a **6-DOF IMU stability gate** (prevents motion-blurred shutter fires), **36-sector (10°) live 360° coverage ring**, live 3D point-cloud PiP, LED torch, and flip-for-bottom passes.
- **Smart Frame Curation** before reconstruction: parallel Accelerate `vImage` Laplacian sharpness scoring + camera pose angular deduplication cuts reconstruction time and sharpens geometry.
- **Instant HD LiDAR TSDF Fusion**: fuses 60 Hz high-confidence LiDAR depth maps into a **2.5–6.5 mm C++17 volumetric TSDF grid** and extracts a clean mesh via Marching Tetrahedra in under a second (plus ARKit Room Mesh mode).
- **Optional Mac High-Detail CLI (`Tools/MacReconstruct`)**: save raw photos on iPhone and reconstruct `.full` / `.raw` (250k–1M+ triangle) meshes on Apple Silicon.

### 3D Print & Reverse-Engineering Studio
- **Auto-Repair & Watertight Prep:** floating-debris removal, hole filling, hole-aware flat-base cut (with live 3D cut plane), and guaranteed-watertight **C++17 SDF remeshing & exact wall-thickness hollowing** (+ optional drain hole).
- **Edge-Preserving Bilateral Denoising** (C++17, Zheng et al.): smooths surface chatter while keeping sharp 90° edges and embossed text crisp.
- **QEM Resolution Slider** (MIT `meshoptimizer`): exact millimeter error tolerance (`0.02–1.0 mm`) with flat-base vertex locking.
- **Maker Tools:**
  - **2D CAD Cross-Section Slicer** (exact 1:1 mm `.svg` & `.dxf` with live 3D slice plane) for Fusion 360, Onshape, FreeCAD, and laser cutters.
  - **Mirror X & Symmetry Repair** (`Mirror`, `Fix L←R`, `Fix L→R`).
  - **Split-in-Two Multi-Object `.3mf`** (horizontal or vertical cut, capped watertight, cut faces laid flat side-by-side on `Z = 0`).
  - **XY Fit Tolerance** (`-0.5 mm` to `+0.5 mm`), **2-Point 3D Caliper & Calibration**, **Auto-Orient**, **Multi-Color AMS/MMU `.3mf`**, **1:1 AR Quick Look**, printer bed fit check, and live **Est. Print Time & PLA Cost**.
- **Import `.usdz`, `.stl`, or `.obj`** directly from Files or AirDrop.

---

## Requirements

- **Xcode 16+** & **iOS 18.0+**
- **Scanning:** LiDAR-equipped iPhone Pro / iPad Pro (A14 Bionic or newer)
- **Studio / Import / Tests:** Any iOS 18+ device or iOS Simulator
- **Optional:** [`xcodegen`](https://github.com/yonaskolb/XcodeGen) if you edit `project.yml`

---

## Quick Start

```bash
# 1. Clone the repository
git clone https://github.com/vanderhaka/scan3d.git
cd scan3d

# 2. Configure local signing (gitignored)
cp Config/Local.xcconfig.example Config/Local.xcconfig
# Edit Config/Local.xcconfig with your Apple Developer Team ID and bundle ID

# 3. Open in Xcode (or regenerate project after editing project.yml)
open Scan3D.xcodeproj
```

Select the **Scan3D** scheme, pick your iPhone or Simulator, and hit **Run (`⌘R`)**.

### Run the Test Suite

```bash
xcodebuild -project Scan3D.xcodeproj -scheme Scan3D \
  -destination 'platform=iOS Simulator,name=iPhone 16 Pro' test
```

*(Replace `iPhone 16 Pro` with any installed iOS 18+ simulator name.)*

---

## Documentation

- [Architecture & File Map](docs/ARCHITECTURE.md) — SwiftUI, RealityKit, and C++17 layout
- [Scanner & Geometry Algorithms](docs/ALGORITHMS.md) — how Frame Curation, IMU 360° Ring, TSDF Fusion, Bilateral Denoising, and QEM/SDF work
- [Mac High-Detail Reconstruction](docs/MAC_RECONSTRUCT.md) — building `.full`/`.raw` meshes on Apple Silicon
- [Contributing](CONTRIBUTING.md) — local setup, style, and PR checklist

---

## License & Attributions

Scan3D is released under the [MIT License](LICENSE).

- Capture flow adapted from [Apple’s Object Capture sample](https://developer.apple.com/documentation/realitykit/scanning-objects-using-object-capture) ([MIT License](Scan3D/AppleObjectCapture-LICENSE.txt)).
- Quadric Error Metric mesh simplification powered by [meshoptimizer](https://github.com/zeux/meshoptimizer) by Arseny Kapoulkine ([MIT License](Scan3D/Vendor/meshoptimizer/LICENSE.md)).
