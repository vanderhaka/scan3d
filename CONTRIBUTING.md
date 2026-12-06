# Contributing to Scan3D

Contributions, bug reports, and ideas are welcome!

## Local Setup

1. Install Xcode 16+ (and optionally `brew install xcodegen` if you add/remove files).
2. Copy `Config/Local.xcconfig.example` to `Config/Local.xcconfig` and add your Apple Developer Team ID. Never commit `Config/Local.xcconfig`.
3. If you add or rename source files, regenerate the Xcode project:
   ```bash
   xcodegen generate
   ```

## Before Opening a PR

- Build cleanly with **Swift 6 strict concurrency** (zero warnings/errors):
  ```bash
  xcodebuild -project Scan3D.xcodeproj -scheme Scan3D -destination 'generic/platform=iOS' build
  ```
- Run all unit tests in `Scan3DTests/`:
  ```bash
  xcodebuild -project Scan3D.xcodeproj -scheme Scan3D \
    -destination 'platform=iOS Simulator,name=iPhone 16 Pro' test
  ```
- Add a focused unit test in `Scan3DTests/` for any geometry, export, library, or algorithmic scanner change.
- Keep UI additions light, native to SwiftUI, and free of third-party SDK dependencies.
