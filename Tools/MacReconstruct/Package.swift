// swift-tools-version: 6.0
import PackageDescription

let package = Package(
    name: "MacReconstruct",
    platforms: [
        .macOS(.v15),
    ],
    products: [
        .executable(name: "mac-reconstruct", targets: ["MacReconstruct"]),
    ],
    targets: [
        .executableTarget(
            name: "MacReconstruct",
            path: "Sources/MacReconstruct"
        ),
    ]
)
