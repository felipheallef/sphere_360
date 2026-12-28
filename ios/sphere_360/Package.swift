// swift-tools-version: 5.9
// The swift-tools-version declares the minimum version of Swift required to build this package.

import PackageDescription

let package = Package(
    name: "sphere_360",
    platforms: [
        .iOS("15.0")
    ],
    products: [
        .library(name: "sphere-360", targets: ["sphere_360"])
    ],
    dependencies: [
        .package(name: "FlutterFramework", path: "../FlutterFramework")
    ],
    targets: [
        .target(
            name: "sphere_core",
            publicHeadersPath: "include"
        ),
        .target(
            name: "sphere_360",
            dependencies: [
                "sphere_core",
                .product(name: "FlutterFramework", package: "FlutterFramework")
            ],
            resources: [
                .process("PrivacyInfo.xcprivacy")
            ]
        ),
        .testTarget(
            name: "sphere_360Tests",
            dependencies: ["sphere_360"]
        )
    ],
    cxxLanguageStandard: .cxx17
)
