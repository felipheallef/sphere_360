// The lens direction is intentionally kept private while remaining a named
// configuration value for callers selecting the CameraX backend.
// ignore_for_file: prefer_initializing_formals

import 'package:camera/camera.dart';
import 'package:flutter/services.dart';
import 'package:flutter/widgets.dart';

import '../../../features/capture/controllers/spatial_capture_controller.dart';
import '../models/camera_optics.dart';
import '../services/camera_optics_service.dart';
import 'sphere_camera_backend.dart';

class FlutterCameraBackend implements SphereCameraBackend {
  FlutterCameraBackend({
    CameraLensDirection lensDirection = CameraLensDirection.back,
    String? preferredCameraId,
    ResolutionPreset resolutionPreset = ResolutionPreset.max,
  }) : _lensDirection = lensDirection,
       _preferredCameraId = preferredCameraId,
       _resolutionPreset = resolutionPreset;

  final CameraLensDirection _lensDirection;
  final String? _preferredCameraId;
  final ResolutionPreset _resolutionPreset;
  final CameraOpticsService _opticsService = CameraOpticsService();

  CameraController? _controller;
  CameraDescription? _description;
  bool _opticalLockAttempted = false;
  bool _exposureLocked = false;
  bool _focusLocked = false;

  @override
  String? get cameraId => _description?.name;

  @override
  bool get isInitialized => _controller?.value.isInitialized == true;

  bool get exposureLocked => _exposureLocked;

  bool get focusLocked => _focusLocked;

  CameraController get _activeController {
    final controller = _controller;
    if (controller == null || !controller.value.isInitialized) {
      throw StateError('A câmera CameraX não está inicializada.');
    }
    return controller;
  }

  @override
  Future<void> initialize() async {
    if (isInitialized) {
      throw StateError('A câmera CameraX já está inicializada.');
    }

    final cameras = await availableCameras();
    if (cameras.isEmpty) {
      throw StateError('Nenhuma câmera encontrada.');
    }

    final description = await _selectBestDescription(cameras);

    final controller = CameraController(
      description,
      _resolutionPreset,
      enableAudio: false,
    );

    try {
      await controller.initialize();
      try {
        // Mantém a orientação EXIF fixa em retrato para coincidir com o
        // referencial natural fixo do quaternion emitido pelo sensor.
        await controller.lockCaptureOrientation(DeviceOrientation.portraitUp);
      } catch (_) {
        // Alguns dispositivos/emuladores não suportam lockCaptureOrientation.
      }
      _description = description;
      _controller = controller;
      _opticalLockAttempted = false;
      _exposureLocked = false;
      _focusLocked = false;
    } catch (_) {
      await controller.dispose();
      rethrow;
    }
  }

  Future<CameraDescription> _selectBestDescription(
    List<CameraDescription> cameras,
  ) async {
    final preferredId = _preferredCameraId;
    if (preferredId != null && preferredId.isNotEmpty) {
      for (final camera in cameras) {
        if (camera.name == preferredId) {
          return camera;
        }
      }
    }

    if (_lensDirection != CameraLensDirection.back) {
      return cameras.firstWhere(
        (camera) => camera.lensDirection == _lensDirection,
        orElse: () => cameras.first,
      );
    }

    final backCameras = cameras
        .where((camera) => camera.lensDirection == CameraLensDirection.back)
        .toList(growable: false);
    final fovByCameraId = <String, double>{};
    if (backCameras.length > 1) {
      for (final camera in backCameras) {
        try {
          final optics = await _opticsService.getCameraOptics(
            cameraId: camera.name,
          );
          final fov = optics.estimatedHorizontalFovDeg;
          if (fov != null && fov > 0) {
            fovByCameraId[camera.name] = fov;
          }
        } catch (_) {}
      }
    }

    return CameraOpticalGuard.selectWidestBackCamera(
      cameras,
      horizontalFovByCameraId: fovByCameraId,
    );
  }

  @override
  Future<CameraOptics> getOptics() {
    final id = cameraId;
    if (id == null) {
      throw StateError('A câmera CameraX não está inicializada.');
    }
    return _opticsService.getCameraOptics(cameraId: id);
  }

  @override
  Widget buildPreview({required int screenQuarterTurns}) {
    return CameraPreview(_activeController);
  }

  @override
  SphereCameraPreviewGeometry previewGeometry({
    required int screenQuarterTurns,
  }) {
    final size = _activeController.value.previewSize;
    if (size == null) {
      throw StateError('A câmera CameraX não informou o tamanho do preview.');
    }

    final quarterTurns = screenQuarterTurns.isOdd ? 0 : 1;
    return SphereCameraPreviewGeometry(
      width: size.width,
      height: size.height,
      quarterTurns: quarterTurns,
    );
  }

  @override
  Future<SphereCameraPhoto> capture() async {
    final controller = _activeController;
    final picture = await controller.takePicture();
    if (!_opticalLockAttempted) {
      _opticalLockAttempted = true;
      final lockResult = await CameraOpticalGuard.lockExposureAndFocus(
        controller,
      );
      _exposureLocked = lockResult.exposureLocked;
      _focusLocked = lockResult.focusLocked;
    }
    return SphereCameraPhoto(path: picture.path);
  }

  @override
  Future<void> dispose() async {
    final controller = _controller;
    _controller = null;
    _description = null;
    _opticalLockAttempted = false;
    _exposureLocked = false;
    _focusLocked = false;
    await controller?.dispose();
  }
}
