import 'dart:async';
import 'dart:math' as math;

import 'package:camera/camera.dart';
import 'package:flutter/foundation.dart';
import 'package:flutter/services.dart';
import 'package:vector_math/vector_math_64.dart';

import '../../../core/isolates/capture_persistence_isolate.dart';
import '../../../core/math/spherical_grid.dart';
import '../models/session_metadata.dart';
import '../services/imu_sensor_fusion_service.dart';

class AutoShutterConfig {
  const AutoShutterConfig({
    this.maxAngularErrorDeg = 2.5,
    this.maxAngularVelocityDegPerSec = 6.0,
    this.requiredStableDuration = const Duration(milliseconds: 160),
    this.captureCooldown = const Duration(milliseconds: 450),
  });

  final double maxAngularErrorDeg;
  final double maxAngularVelocityDegPerSec;
  final Duration requiredStableDuration;
  final Duration captureCooldown;
}

enum AutoShutterStatus {
  misaligned,
  unstable,
  stabilizing,
  ready,
  completed,
}

class AutoShutterEvaluation {
  const AutoShutterEvaluation({
    required this.status,
    required this.shouldFire,
    this.targetNode,
    this.alphaDeg,
    this.angularVelocityDegPerSec,
    this.stabilizationProgress = 0.0,
  });

  final AutoShutterStatus status;
  final bool shouldFire;
  final SphericalGridNode? targetNode;
  final double? alphaDeg;
  final double? angularVelocityDegPerSec;
  final double stabilizationProgress;
}

class AutoShutterEvaluator {
  AutoShutterEvaluator({this.config = const AutoShutterConfig()});

  final AutoShutterConfig config;
  String? _alignedNodeId;
  int? _alignedSinceMs;
  int _cooldownUntilMs = 0;

  void reset({bool clearCooldown = false}) {
    _alignedNodeId = null;
    _alignedSinceMs = null;
    if (clearCooldown) {
      _cooldownUntilMs = 0;
    }
  }

  AutoShutterEvaluation evaluate({
    required ImuOrientationSample sample,
    required SphericalGrid grid,
    required bool isBusy,
  }) {
    if (grid.isComplete) {
      reset();
      return const AutoShutterEvaluation(
        status: AutoShutterStatus.completed,
        shouldFire: false,
      );
    }

    final match = grid.nearestUncaptured(sample.cameraForward);
    if (match == null) {
      reset();
      return const AutoShutterEvaluation(
        status: AutoShutterStatus.completed,
        shouldFire: false,
      );
    }

    final alphaDeg = match.alphaDeg;
    final velocityDegPerSec = sample.angularVelocityDegPerSec;

    if (isBusy || sample.timestampMs < _cooldownUntilMs) {
      _alignedNodeId = null;
      _alignedSinceMs = null;
      return AutoShutterEvaluation(
        status: AutoShutterStatus.misaligned,
        shouldFire: false,
        targetNode: match.node,
        alphaDeg: alphaDeg,
        angularVelocityDegPerSec: velocityDegPerSec,
      );
    }

    if (alphaDeg >= config.maxAngularErrorDeg) {
      _alignedNodeId = null;
      _alignedSinceMs = null;
      return AutoShutterEvaluation(
        status: AutoShutterStatus.misaligned,
        shouldFire: false,
        targetNode: match.node,
        alphaDeg: alphaDeg,
        angularVelocityDegPerSec: velocityDegPerSec,
      );
    }

    if (velocityDegPerSec > config.maxAngularVelocityDegPerSec) {
      _alignedNodeId = null;
      _alignedSinceMs = null;
      return AutoShutterEvaluation(
        status: AutoShutterStatus.unstable,
        shouldFire: false,
        targetNode: match.node,
        alphaDeg: alphaDeg,
        angularVelocityDegPerSec: velocityDegPerSec,
      );
    }

    if (_alignedNodeId != match.node.id) {
      _alignedNodeId = match.node.id;
      _alignedSinceMs = sample.timestampMs;
    }

    final elapsedMs = sample.timestampMs - (_alignedSinceMs ?? sample.timestampMs);
    final requiredMs = config.requiredStableDuration.inMilliseconds;
    if (requiredMs > 0 && elapsedMs < requiredMs) {
      return AutoShutterEvaluation(
        status: AutoShutterStatus.stabilizing,
        shouldFire: false,
        targetNode: match.node,
        alphaDeg: alphaDeg,
        angularVelocityDegPerSec: velocityDegPerSec,
        stabilizationProgress: (elapsedMs / requiredMs).clamp(0.0, 1.0),
      );
    }

    _alignedNodeId = null;
    _alignedSinceMs = null;
    _cooldownUntilMs = sample.timestampMs + config.captureCooldown.inMilliseconds;

    return AutoShutterEvaluation(
      status: AutoShutterStatus.ready,
      shouldFire: true,
      targetNode: match.node,
      alphaDeg: alphaDeg,
      angularVelocityDegPerSec: velocityDegPerSec,
      stabilizationProgress: 1.0,
    );
  }
}

class OpticalLockResult {
  const OpticalLockResult({
    required this.exposureLocked,
    required this.focusLocked,
    this.exposureError,
    this.focusError,
  });

  final bool exposureLocked;
  final bool focusLocked;
  final String? exposureError;
  final String? focusError;
}

class CameraOpticalGuard {
  const CameraOpticalGuard._();

  static CameraDescription selectWidestBackCamera(
    List<CameraDescription> cameras, {
    Map<String, double>? horizontalFovByCameraId,
  }) {
    if (cameras.isEmpty) {
      throw StateError('No cameras available on this device.');
    }

    final backCameras = cameras
        .where((camera) => camera.lensDirection == CameraLensDirection.back)
        .toList(growable: false);
    if (backCameras.isEmpty) {
      return cameras.first;
    }

    if (horizontalFovByCameraId != null && horizontalFovByCameraId.isNotEmpty) {
      CameraDescription? widest;
      double bestFov = -1.0;
      for (final camera in backCameras) {
        final fov = horizontalFovByCameraId[camera.name];
        if (fov != null && fov > bestFov) {
          bestFov = fov;
          widest = camera;
        }
      }
      if (widest != null) {
        return widest;
      }
    }

    for (final camera in backCameras) {
      final lower = camera.name.toLowerCase();
      if (lower.contains('ultra') || lower.contains('wide')) {
        return camera;
      }
    }

    return backCameras.first;
  }

  static Future<OpticalLockResult> lockExposureAndFocus(
    CameraController controller,
  ) async {
    var exposureLocked = false;
    var focusLocked = false;
    String? exposureError;
    String? focusError;

    try {
      await controller.setExposureMode(ExposureMode.locked);
      exposureLocked = true;
    } on CameraException catch (error) {
      exposureError = '${error.code}: ${error.description}';
    } on PlatformException catch (error) {
      exposureError = '${error.code}: ${error.message}';
    } catch (error) {
      exposureError = error.toString();
    }

    try {
      await controller.setFocusMode(FocusMode.locked);
      focusLocked = true;
    } on CameraException catch (error) {
      focusError = '${error.code}: ${error.description}';
    } on PlatformException catch (error) {
      focusError = '${error.code}: ${error.message}';
    } catch (error) {
      focusError = error.toString();
    }

    return OpticalLockResult(
      exposureLocked: exposureLocked,
      focusLocked: focusLocked,
      exposureError: exposureError,
      focusError: focusError,
    );
  }
}

class SpatialCaptureHudState {
  const SpatialCaptureHudState({
    required this.grid,
    required this.orientation,
    required this.evaluation,
    required this.horizontalFovDeg,
    required this.verticalFovDeg,
    required this.exposureLocked,
    required this.focusLocked,
    required this.pendingWrites,
  });

  final SphericalGrid grid;
  final Quaternion? orientation;
  final AutoShutterEvaluation evaluation;
  final double horizontalFovDeg;
  final double verticalFovDeg;
  final bool exposureLocked;
  final bool focusLocked;
  final int pendingWrites;
}

typedef FrameCaptureCallback = Future<String> Function();
typedef PostFirstShotLockCallback = Future<OpticalLockResult> Function();

class SpatialCaptureController {
  SpatialCaptureController({
    required this.sessionId,
    required this.sessionDirectoryPath,
    required this.captureFrame,
    this.onLockOpticsAfterFirstShot,
    this.horizontalFovDeg = 84.0,
    this.verticalFovDeg = 66.0,
    this.cameraId,
    this.lensLabel,
    this.maxFrameLongEdge,
    AutoShutterConfig autoShutterConfig = const AutoShutterConfig(),
    ImuSensorFusionService? sensorFusionService,
    CapturePersistenceIsolate? persistenceIsolate,
    SphericalGrid? grid,
  }) : _evaluator = AutoShutterEvaluator(config: autoShutterConfig),
       _sensorFusion = sensorFusionService ?? ImuSensorFusionService(),
       _persistence = persistenceIsolate ?? CapturePersistenceIsolate(),
       grid = grid ?? SphericalGrid.standardRings(),
       _metadata = SessionMetadata(
         sessionId: sessionId,
         createdAtMs: DateTime.now().millisecondsSinceEpoch,
         cameraId: cameraId,
         lensLabel: lensLabel,
         frames: const [],
       ) {
    hudState = ValueNotifier<SpatialCaptureHudState>(
      SpatialCaptureHudState(
        grid: this.grid,
        orientation: null,
        evaluation: const AutoShutterEvaluation(
          status: AutoShutterStatus.misaligned,
          shouldFire: false,
        ),
        horizontalFovDeg: horizontalFovDeg,
        verticalFovDeg: verticalFovDeg,
        exposureLocked: false,
        focusLocked: false,
        pendingWrites: 0,
      ),
    );
  }

  final String sessionId;
  final String sessionDirectoryPath;
  final FrameCaptureCallback captureFrame;
  final PostFirstShotLockCallback? onLockOpticsAfterFirstShot;
  final double horizontalFovDeg;
  final double verticalFovDeg;
  final String? cameraId;
  final String? lensLabel;
  final int? maxFrameLongEdge;
  final SphericalGrid grid;

  final AutoShutterEvaluator _evaluator;
  final ImuSensorFusionService _sensorFusion;
  final CapturePersistenceIsolate _persistence;

  late final ValueNotifier<SpatialCaptureHudState> hudState;
  StreamSubscription<ImuOrientationSample>? _imuSubscription;

  SessionMetadata _metadata;
  ImuOrientationSample? _latestSample;
  bool _isCapturing = false;
  bool _opticalLockAttempted = false;
  bool _exposureLocked = false;
  bool _focusLocked = false;
  int _pendingWrites = 0;

  SessionMetadata get metadata => _metadata;
  bool get isCapturing => _isCapturing;
  bool get exposureLocked => _exposureLocked;
  bool get focusLocked => _focusLocked;

  void startTracking({
    ImuFusionPreference preference = ImuFusionPreference.nativeWithDchsFallback,
    bool autoCapture = true,
  }) {
    _imuSubscription?.cancel();
    _imuSubscription = _sensorFusion
        .watch(preference: preference)
        .listen((sample) => handleSample(sample, autoCapture: autoCapture));
  }

  void handleSample(
    ImuOrientationSample sample, {
    bool autoCapture = true,
  }) {
    _latestSample = sample;
    final evaluation = _evaluator.evaluate(
      sample: sample,
      grid: grid,
      isBusy: _isCapturing,
    );

    hudState.value = SpatialCaptureHudState(
      grid: grid,
      orientation: sample.quaternion,
      evaluation: evaluation,
      horizontalFovDeg: horizontalFovDeg,
      verticalFovDeg: verticalFovDeg,
      exposureLocked: _exposureLocked,
      focusLocked: _focusLocked,
      pendingWrites: _pendingWrites,
    );

    if (autoCapture && evaluation.shouldFire && evaluation.targetNode != null) {
      unawaited(_triggerCapture(evaluation.targetNode!, sample));
    }
  }

  Future<FramePoseMetadata?> captureManual() async {
    final sample = _latestSample;
    if (sample == null || _isCapturing) {
      return null;
    }
    final match = grid.nearestUncaptured(sample.cameraForward);
    return _triggerCapture(match?.node, sample);
  }

  Future<FramePoseMetadata?> _triggerCapture(
    SphericalGridNode? node,
    ImuOrientationSample sample,
  ) async {
    if (_isCapturing) {
      return null;
    }
    _isCapturing = true;
    try {
      final rawPath = await captureFrame();

      if (!_opticalLockAttempted) {
        _opticalLockAttempted = true;
        final lockCallback = onLockOpticsAfterFirstShot;
        if (lockCallback != null) {
          final lock = await lockCallback();
          _exposureLocked = lock.exposureLocked;
          _focusLocked = lock.focusLocked;
        }
      }

      if (node != null) {
        grid.markCaptured(node.id);
      }

      final frameIndex = _metadata.frames.length + 1;
      final frameId = node?.id ?? 'frame_${frameIndex.toString().padLeft(3, '0')}';
      final destinationPath =
          '$sessionDirectoryPath/frame_${frameIndex.toString().padLeft(3, '0')}.jpg';

      final frameMetadata = FramePoseMetadata.fromQuaternion(
        id: frameId,
        filePath: destinationPath,
        quaternion: sample.quaternion,
        fov: FrameFovData(
          horizontalDeg: horizontalFovDeg,
          verticalDeg: verticalFovDeg,
        ),
        timestampMs: sample.timestampMs,
      );

      _metadata = _metadata.copyWith(
        exposureLocked: _exposureLocked,
        focusLocked: _focusLocked,
        frames: List<FramePoseMetadata>.unmodifiable([
          ..._metadata.frames,
          frameMetadata,
        ]),
      );

      final metadataSnapshot = _metadata;
      _pendingWrites++;
      _emitHudRefresh();

      unawaited(
        _persistInBackground(
          rawPath: rawPath,
          destinationPath: destinationPath,
          metadataSnapshot: metadataSnapshot,
        ),
      );

      return frameMetadata;
    } finally {
      _isCapturing = false;
      _emitHudRefresh();
    }
  }

  Future<void> _persistInBackground({
    required String rawPath,
    required String destinationPath,
    required SessionMetadata metadataSnapshot,
  }) async {
    try {
      await _persistence.persistFrame(
        FramePersistRequest(
          sourcePath: rawPath,
          destinationPath: destinationPath,
          maxLongEdge: maxFrameLongEdge,
          reencode: maxFrameLongEdge != null,
        ),
      );
      await _persistence.writeSessionMetadata(
        sessionDirectoryPath: sessionDirectoryPath,
        metadata: metadataSnapshot,
      );
    } finally {
      _pendingWrites = math.max(0, _pendingWrites - 1);
      _emitHudRefresh();
    }
  }

  Future<SessionMetadata> finalizeSession() async {
    await _persistence.drain();
    await _persistence.writeSessionMetadata(
      sessionDirectoryPath: sessionDirectoryPath,
      metadata: _metadata,
    );
    return _metadata;
  }

  void _emitHudRefresh() {
    final current = hudState.value;
    hudState.value = SpatialCaptureHudState(
      grid: grid,
      orientation: current.orientation,
      evaluation: current.evaluation,
      horizontalFovDeg: horizontalFovDeg,
      verticalFovDeg: verticalFovDeg,
      exposureLocked: _exposureLocked,
      focusLocked: _focusLocked,
      pendingWrites: _pendingWrites,
    );
  }

  Future<void> dispose() async {
    await _imuSubscription?.cancel();
    await _persistence.drain();
    hudState.dispose();
  }
}
