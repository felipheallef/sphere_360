import AVFoundation
import Flutter
import UIKit

public class Sphere360Plugin: NSObject, FlutterPlugin {
  private let rotationHandler = RotationStreamHandler()
  private let opticsReader = CameraOpticsReader()

  public static func register(with registrar: FlutterPluginRegistrar) {
    let channel = FlutterMethodChannel(name: "sphere_360", binaryMessenger: registrar.messenger())
    let instance = Sphere360Plugin()
    registrar.addMethodCallDelegate(instance, channel: channel)
    FlutterEventChannel(name: "sphere_360/orientation", binaryMessenger: registrar.messenger())
      .setStreamHandler(instance.rotationHandler)
  }

  public func handle(_ call: FlutterMethodCall, result: @escaping FlutterResult) {
    switch call.method {
    case "getPlatformVersion":
      result("iOS " + UIDevice.current.systemVersion)

    case "requestCameraPermission":
      requestCameraPermission(result: result)

    case "getCameraOptics":
      let args = call.arguments as? [String: Any]
      let cameraId = (args?["cameraId"] as? String) ?? ""
      do {
        let optics = try opticsReader.read(cameraId: cameraId)
        result(optics)
      } catch {
        result(FlutterError(code: "CAMERA_OPTICS_ERROR", message: error.localizedDescription, details: nil))
      }

    case "listAdditionalCameras":
      result(opticsReader.discoverBackCameras())

    default:
      result(FlutterMethodNotImplemented)
    }
  }

  private func requestCameraPermission(result: @escaping FlutterResult) {
    switch AVCaptureDevice.authorizationStatus(for: .video) {
    case .authorized:
      result(true)
    case .notDetermined:
      AVCaptureDevice.requestAccess(for: .video) { granted in
        DispatchQueue.main.async { result(granted) }
      }
    case .denied, .restricted:
      result(false)
    @unknown default:
      result(false)
    }
  }
}
