import 'dart:async';

import 'package:camera/camera.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:sphere_360/sphere_360.dart';

void main() {
  CameraDescription primaryCamera() => const CameraDescription(
    name: '0',
    lensDirection: CameraLensDirection.back,
    sensorOrientation: 90,
  );

  Map<String, dynamic> candidate({
    required String id,
    required bool back,
    required String jpeg,
    required double horizontalFov,
    required double verticalFov,
  }) {
    return {
      'id': id,
      'status': 'CHARACTERISTICS_AVAILABLE',
      'isBackCamera': back,
      'advertised': false,
      'focalLengthsMm': [2.4],
      'sensorWidthMm': 6.4,
      'sensorHeightMm': 4.8,
      'horizontalFov': horizontalFov,
      'verticalFov': verticalFov,
      'jpegSizes': [jpeg],
    };
  }

  test('classifica somente principal e uma ultrawide deduplicada', () async {
    var probes = 0;
    final service = SphereCameraDiscoveryService(
      cameraList: () async => [primaryCamera()],
      additionalCameraList: () async => [
        candidate(
          id: '1',
          back: false,
          jpeg: '3264x2448',
          horizontalFov: 79,
          verticalFov: 95,
        ),
        candidate(
          id: '2',
          back: true,
          jpeg: '1600x1200',
          horizontalFov: 78,
          verticalFov: 94,
        ),
        candidate(
          id: '3',
          back: true,
          jpeg: '3264x2448',
          horizontalFov: 79,
          verticalFov: 95,
        ),
        candidate(
          id: '4',
          back: true,
          jpeg: '2688x1512',
          horizontalFov: 80,
          verticalFov: 96,
        ),
      ],
      camera2Probe: (id) async {
        probes++;
        return id != '1';
      },
    );

    final options = await service.discover();

    expect(options.map((option) => option.label), ['Principal', 'Ultrawide']);
    expect(options.map((option) => option.id), ['0', '4']);
    expect(probes, 2);
  });

  test(
    'solicitações simultâneas compartilham a descoberta e o cache',
    () async {
      var calls = 0;
      final gate = Completer<void>();
      final service = SphereCameraDiscoveryService(
        cameraList: () async {
          calls++;
          await gate.future;
          return [primaryCamera()];
        },
        additionalCameraList: () async => const [],
      );

      final first = service.discover();
      final second = service.discover();
      expect(identical(first, second), isTrue);
      expect(calls, 1);

      gate.complete();
      await first;
      await service.discover();
      expect(calls, 1);
    },
  );

  test(
    'classifica ultrawide Android OEM em paisagem (>100° HFOV) e iOS AVFoundation',
    () async {
      final androidOemService = SphereCameraDiscoveryService(
        cameraList: () async => [primaryCamera()],
        additionalCameraList: () async => [
          // Samsung / Motorola 0.5x reporta FOV bruto em paisagem (~112° x 84°)
          candidate(
            id: '2',
            back: true,
            jpeg: '4000x3000',
            horizontalFov: 112,
            verticalFov: 84,
          ),
          // Principal 1.0x em paisagem (~75° x 58°) não deve ser duplicada como ultrawide
          candidate(
            id: '5',
            back: true,
            jpeg: '4000x3000',
            horizontalFov: 75,
            verticalFov: 58,
          ),
        ],
      );

      final androidOptions = await androidOemService.discover();
      expect(
        androidOptions.map((option) => option.label),
        ['Principal', 'Ultrawide'],
      );
      expect(androidOptions.last.id, '2');
      expect(androidOptions.last.backend, SphereCameraBackendKind.camera2);

      // iOS AVFoundation: descobre ultrawide usando backend cameraX
      final iosService = SphereCameraDiscoveryService(
        cameraList: () async => [
          const CameraDescription(
            name: 'com.apple.avfoundation.avcapturedevice.built-in_video:0',
            lensDirection: CameraLensDirection.back,
            sensorOrientation: 90,
          ),
        ],
        additionalCameraList: () async => [
          {
            'id': 'com.apple.avfoundation.avcapturedevice.built-in_video:5',
            'status': 'CHARACTERISTICS_AVAILABLE',
            'isBackCamera': true,
            'deviceType': 'ultra_wide',
            'backend': 'cameraX',
            'horizontalFov': 108.0,
            'verticalFov': 81.0,
            'focalLengthsMm': const <double>[],
            'jpegSizes': const ['4032x3024'],
          },
        ],
      );

      final iosOptions = await iosService.discover();
      expect(iosOptions.map((option) => option.label), ['Principal', 'Ultrawide']);
      expect(iosOptions.last.backend, SphereCameraBackendKind.cameraX);
    },
  );

  test('dispositivo sem lente 0.5x retorna somente Principal (fallback 1.0x)', () async {
    final service = SphereCameraDiscoveryService(
      cameraList: () async => [primaryCamera()],
      additionalCameraList: () async => const [],
    );

    final options = await service.discover();
    expect(options, hasLength(1));
    expect(options.single.label, 'Principal');
  });
}
