import AVFoundation
import CoreMedia
import Foundation

final class CameraOpticsReader {
  func discoverBackCameras() -> [[String: Any]] {
    let discovery = AVCaptureDevice.DiscoverySession(
      deviceTypes: [
        .builtInWideAngleCamera,
        .builtInUltraWideCamera,
      ],
      mediaType: .video,
      position: .back
    )
    var results: [[String: Any]] = []
    for device in discovery.devices {
      let (hFov, vFov, width, height) = readFormatMetrics(device: device)
      let lensType = device.deviceType == .builtInUltraWideCamera ? "ultra_wide" : "wide"
      results.append([
        "id": device.uniqueID,
        "status": "CHARACTERISTICS_AVAILABLE",
        "advertised": true,
        "isBackCamera": true,
        "deviceType": lensType,
        "backend": "cameraX",
        "focalLengthsMm": [Double](),
        "sensorWidthMm": 0.0,
        "sensorHeightMm": 0.0,
        "horizontalFov": hFov,
        "verticalFov": vFov,
        "jpegSizes": ["\(width)x\(height)"],
      ])
    }
    return results
  }

  func read(cameraId: String) throws -> [String: Any] {
    guard let device = resolveDevice(cameraId: cameraId) else {
      throw NSError(
        domain: "Sphere360CameraOptics",
        code: 1,
        userInfo: [NSLocalizedDescriptionKey: "Câmera \(cameraId) não encontrada no iOS."]
      )
    }

    let format = device.activeFormat
    let (horizontalFov, verticalFov, _, _) = readFormatMetrics(device: device)
    let lensType = device.deviceType == .builtInUltraWideCamera ? "ultra_wide" : "wide"

    return [
      "cameraId": device.uniqueID,
      "deviceType": lensType,
      "sensorWidthMm": NSNull(),
      "sensorHeightMm": NSNull(),
      "focalLengthsMm": [Double](),
      "estimatedHorizontalFovDeg": horizontalFov,
      "estimatedVerticalFovDeg": verticalFov,
      "sensorOrientationDeg": 90,
      "intrinsicCalibration": [Double](),
      "isLogicalMultiCamera": device.isVirtualDevice,
      "physicalCameraIds": device.constituentDevices.map { $0.uniqueID },
      "distortionCorrectionAvailableModes": [Int](),
      "distortionCorrectionMode": "ios_avfoundation_default",
      "maxDigitalZoom": Double(format.videoMaxZoomFactor),
    ]
  }

  private func readFormatMetrics(device: AVCaptureDevice) -> (Double, Double, Int, Int) {
    let format = device.activeFormat
    let dimensions = CMVideoFormatDescriptionGetDimensions(format.formatDescription)
    let width = max(1, Int(dimensions.width))
    let height = max(1, Int(dimensions.height))
    let longEdge = Double(max(width, height))
    let shortEdge = Double(min(width, height))

    let fallbackH = device.deviceType == .builtInUltraWideCamera ? 108.0 : 65.0
    let rawH = Double(format.videoFieldOfView)
    let horizontalFov = (rawH > 0 && rawH < 179) ? rawH : fallbackH
    let halfRad = (horizontalFov * Double.pi / 180.0) / 2.0
    let verticalFov = 2.0 * atan(tan(halfRad) * (shortEdge / longEdge)) * 180.0 / Double.pi
    return (horizontalFov, verticalFov, width, height)
  }

  private func resolveDevice(cameraId: String) -> AVCaptureDevice? {
    if !cameraId.isEmpty, let direct = AVCaptureDevice(uniqueID: cameraId) {
      return direct
    }
    let discovery = AVCaptureDevice.DiscoverySession(
      deviceTypes: [
        .builtInWideAngleCamera,
        .builtInUltraWideCamera,
        .builtInDualCamera,
        .builtInDualWideCamera,
        .builtInTripleCamera,
      ],
      mediaType: .video,
      position: .back
    )
    if let match = discovery.devices.first(where: { $0.uniqueID == cameraId }) {
      return match
    }
    return AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back)
      ?? discovery.devices.first
  }
}
