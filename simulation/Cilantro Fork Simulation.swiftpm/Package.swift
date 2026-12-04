// swift-tools-version: 5.9
import PackageDescription
import AppleProductTypes

let package = Package(
    name: "Cilantro Fork Simulation",
    platforms: [.iOS(.v17)],
    products: [
        .iOSApplication(
            name: "Cilantro Fork Simulation",
            targets: ["SimulationApp"],
            bundleIdentifier: "com.cilantrofork.simulation",
            displayVersion: "1.0.1",
            bundleVersion: "2",
            appIcon: .placeholder(icon: .carrot),
            accentColor: .presetColor(.green),
            supportedDeviceFamilies: [.pad],
            supportedInterfaceOrientations: [.portrait, .portraitUpsideDown, .landscapeLeft, .landscapeRight]
        )
    ],
    targets: [
        .executableTarget(
            name: "SimulationApp",
            path: "Sources"
        )
    ]
)
