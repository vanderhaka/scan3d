# Mac High-Detail Reconstruction (`Tools/MacReconstruct`)

On iOS, Apple restricts on-device `PhotogrammetrySession` to `.reduced` detail (`~25k–50k` triangles). On an Apple Silicon Mac, `PhotogrammetrySession` unlocks **`.full`** and **`.raw`** reconstruction (`250k–1M+` triangles with crisp micro-surface geometry).

## Workflow

1. **On iPhone (Scan3D):** Open the top-left **Options (`≡`)** menu in the library and enable **Save raw photos for Mac (`.full`)**.
2. Scan your object as usual, open the scan in the Studio, go to the **Export** tab, and tap **AirDrop Raw Photos to Mac**.
3. **On Mac:** Build and run `mac-reconstruct` against the AirDropped folder:

```bash
cd Tools/MacReconstruct
swift build -c release

.build/release/mac-reconstruct \
  ~/Downloads/RawPhotosFolder \
  ~/Desktop/HighDetail.usdz \
  --detail full \
  --high-sensitivity
```

### Options
- `--detail reduced | medium | full | raw` (default: `full`)
- `--high-sensitivity` — enables `.high` feature sensitivity for smooth, shiny, or low-texture parts
- `--sequential` — uses sequential ordering for clean turntable orbits

4. AirDrop `HighDetail.usdz` back to your iPhone (or drop straight into Bambu Studio / PrusaSlicer / Blender) to use all Scan3D Studio tools on the full-resolution mesh.
