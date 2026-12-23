import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:camera/camera.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:image/image.dart' as img;
import 'package:sphere_360/sphere_360.dart';
import 'package:vector_math/vector_math_64.dart';

Quaternion _orientationPointingAt(Vector3 targetDirection) {
  final forward = Vector3(0.0, 0.0, -1.0);
  final desired = targetDirection.normalized();
  final dot = forward.dot(desired).clamp(-1.0, 1.0);
  if (dot > 0.999999) {
    return Quaternion.identity();
  }
  if (dot < -0.999999) {
    return Quaternion.axisAngle(Vector3(1.0, 0.0, 0.0), math.pi);
  }
  final axis = forward.cross(desired).normalized();
  final angle = math.acos(dot);
  return Quaternion.axisAngle(axis, angle);
}

void main() {
  group('AutoShutterEvaluator', () {
    test('fires only when alpha < 2.5 deg and angular velocity <= threshold', () {
      final grid = SphericalGrid.standardRings();
      final targetNode = grid.nodes.first;
      final evaluator = AutoShutterEvaluator(
        config: const AutoShutterConfig(
          maxAngularErrorDeg: 2.5,
          maxAngularVelocityDegPerSec: 6.0,
          requiredStableDuration: Duration(milliseconds: 160),
          captureCooldown: Duration(milliseconds: 400),
        ),
      );

      final alignedQ = _orientationPointingAt(targetNode.unitVector);

      final tooFast = evaluator.evaluate(
        sample: ImuOrientationSample(
          quaternion: alignedQ,
          angularVelocityRadPerSec: 12.0 * QuaternionMath.degToRad,
          timestampMs: 1000,
          timestampNanos: 1000 * 1000000,
          source: ImuFusionSource.nativeRotationVector,
        ),
        grid: grid,
        isBusy: false,
      );
      expect(tooFast.status, AutoShutterStatus.unstable);
      expect(tooFast.shouldFire, isFalse);

      final misalignedDir = QuaternionMath.sphericalToUnitVector(
        thetaRad: targetNode.thetaRad + 3.0 * QuaternionMath.degToRad,
        phiRad: targetNode.phiRad,
      );
      final misaligned = evaluator.evaluate(
        sample: ImuOrientationSample(
          quaternion: _orientationPointingAt(misalignedDir),
          angularVelocityRadPerSec: 0.01,
          timestampMs: 1100,
          timestampNanos: 1100 * 1000000,
          source: ImuFusionSource.nativeRotationVector,
        ),
        grid: grid,
        isBusy: false,
      );
      expect(misaligned.status, AutoShutterStatus.misaligned);
      expect(misaligned.shouldFire, isFalse);

      final startStable = evaluator.evaluate(
        sample: ImuOrientationSample(
          quaternion: alignedQ,
          angularVelocityRadPerSec: 2.0 * QuaternionMath.degToRad,
          timestampMs: 1200,
          timestampNanos: 1200 * 1000000,
          source: ImuFusionSource.nativeRotationVector,
        ),
        grid: grid,
        isBusy: false,
      );
      expect(startStable.status, AutoShutterStatus.stabilizing);
      expect(startStable.shouldFire, isFalse);

      final fired = evaluator.evaluate(
        sample: ImuOrientationSample(
          quaternion: alignedQ,
          angularVelocityRadPerSec: 2.0 * QuaternionMath.degToRad,
          timestampMs: 1370,
          timestampNanos: 1370 * 1000000,
          source: ImuFusionSource.nativeRotationVector,
        ),
        grid: grid,
        isBusy: false,
      );
      expect(fired.status, AutoShutterStatus.ready);
      expect(fired.shouldFire, isTrue);
      expect(fired.alphaDeg, lessThan(2.5));
    });
  });

  group('CameraOpticalGuard', () {
    test('selects widest physical back camera using horizontal FOV map', () {
      const cameras = [
        CameraDescription(
          name: '0',
          lensDirection: CameraLensDirection.back,
          sensorOrientation: 90,
        ),
        CameraDescription(
          name: '1',
          lensDirection: CameraLensDirection.front,
          sensorOrientation: 270,
        ),
        CameraDescription(
          name: '2',
          lensDirection: CameraLensDirection.back,
          sensorOrientation: 90,
        ),
      ];

      final widest = CameraOpticalGuard.selectWidestBackCamera(
        cameras,
        horizontalFovByCameraId: const {'0': 68.0, '2': 108.0},
      );
      expect(widest.name, '2');
    });
  });

  group('SpatialCaptureController and SessionMetadata persistence', () {
    late Directory tempDir;

    setUp(() async {
      tempDir = await Directory.systemTemp.createTemp('sphere_spatial_test_');
    });

    tearDown(() async {
      if (await tempDir.exists()) {
        await tempDir.delete(recursive: true);
      }
    });

    test('locks optics after shot #1 and writes session_metadata.json off UI thread', () async {
      final rawImage = img.Image(width: 64, height: 64);
      img.fill(rawImage, color: img.ColorRgb8(40, 120, 200));
      final rawFile = File('${tempDir.path}/raw_capture.jpg');
      await rawFile.writeAsBytes(img.encodeJpg(rawImage, quality: 90));

      var lockCalls = 0;
      final sessionDir = '${tempDir.path}/session_01';
      final controller = SpatialCaptureController(
        sessionId: 'session_01',
        sessionDirectoryPath: sessionDir,
        horizontalFovDeg: 95.0,
        verticalFovDeg: 74.0,
        cameraId: '2',
        lensLabel: 'Ultrawide',
        captureFrame: () async => rawFile.path,
        onLockOpticsAfterFirstShot: () async {
          lockCalls++;
          return const OpticalLockResult(
            exposureLocked: true,
            focusLocked: true,
          );
        },
      );

      final firstNode = controller.grid.nodes.first;
      final q = _orientationPointingAt(firstNode.unitVector);
      controller.handleSample(
        ImuOrientationSample(
          quaternion: q,
          angularVelocityRadPerSec: 0.01,
          timestampMs: 2000,
          timestampNanos: 2000 * 1000000,
          source: ImuFusionSource.nativeRotationVector,
        ),
        autoCapture: false,
      );

      final captured1 = await controller.captureManual();
      expect(captured1, isNotNull);
      expect(lockCalls, 1);
      expect(controller.exposureLocked, isTrue);
      expect(controller.focusLocked, isTrue);

      final captured2 = await controller.captureManual();
      expect(captured2, isNotNull);
      expect(lockCalls, 1);

      final finalMetadata = await controller.finalizeSession();
      expect(finalMetadata.frames, hasLength(2));

      final metadataFile = File('$sessionDir/${SessionMetadata.fileName}');
      expect(await metadataFile.exists(), isTrue);

      final decoded = jsonDecode(await metadataFile.readAsString()) as Map<String, dynamic>;
      final frames = decoded['frames'] as List;
      expect(frames, hasLength(2));

      final firstJson = frames.first as Map<String, dynamic>;
      expect(
        firstJson.keys,
        containsAll([
          'id',
          'filePath',
          'yawRad',
          'pitchRad',
          'rollRad',
          'quaternion',
          'fov',
          'timestampMs',
        ]),
      );
      expect(File(firstJson['filePath'] as String).existsSync(), isTrue);

      await controller.dispose();
    });
  });
}
