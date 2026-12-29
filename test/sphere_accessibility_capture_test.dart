import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:image/image.dart' as img;
import 'package:sphere_360/sphere_360.dart';
import 'package:sphere_360/src/capture/guidance/sphere_guided_capture_tracker.dart';
import 'package:sphere_360/src/capture/presentation/widgets/sphere_capture_overlay.dart';

SphereOrientation _portraitOrientation({
  double headingDeg = 0,
  double elevationDeg = 0,
  double rollDeg = 0,
  int timestampNanos = 0,
  double? angularVelocityDegPerSec,
}) {
  // Base portrait facing North (heading = 0, elevation = 0): RotX(+90°).
  final base = _axisAngle(1, 0, 0, 90);
  // Yaw clockwise around world +Z (heading): RotZ(-headingDeg).
  final yaw = _axisAngle(0, 0, 1, -headingDeg);
  // Pitch up around camera +X: RotX(+elevationDeg).
  final pitch = _axisAngle(1, 0, 0, elevationDeg);
  // Roll clockwise (top tilted right) around camera +Z: RotZ(-rollDeg).
  final roll = _axisAngle(0, 0, 1, -rollDeg);

  final combined = _mul(_mul(_mul(yaw, base), pitch), roll);
  return SphereOrientation(
    w: combined.$1,
    x: combined.$2,
    y: combined.$3,
    z: combined.$4,
    timestampNanos: timestampNanos,
    angularVelocityDegreesPerSecond: angularVelocityDegPerSec,
  );
}

(double, double, double, double) _axisAngle(
  double ax,
  double ay,
  double az,
  double degrees,
) {
  final half = (degrees * math.pi / 180.0) * 0.5;
  final s = math.sin(half);
  return (math.cos(half), ax * s, ay * s, az * s);
}

(double, double, double, double) _mul(
  (double, double, double, double) a,
  (double, double, double, double) b,
) {
  return (
    a.$1 * b.$1 - a.$2 * b.$2 - a.$3 * b.$3 - a.$4 * b.$4,
    a.$1 * b.$2 + a.$2 * b.$1 + a.$3 * b.$4 - a.$4 * b.$3,
    a.$1 * b.$3 - a.$2 * b.$4 + a.$3 * b.$1 + a.$4 * b.$2,
    a.$1 * b.$4 + a.$2 * b.$3 - a.$3 * b.$2 + a.$4 * b.$1,
  );
}

void main() {
  group('SphereDeviceAngleValidator', () {
    test('retorna 0° para aparelho nivelado em retrato', () {
      final upright = _portraitOrientation(headingDeg: 0, rollDeg: 0);
      final roll = SphereDeviceAngleValidator.computeGravityRollDegrees(
        upright,
      );
      expect(roll, isNotNull);
      expect(roll!, closeTo(0.0, 0.05));
    });

    test('aceita margem segura (±10°) em relação ao ângulo da Foto #1', () {
      final photo1 = _portraitOrientation(headingDeg: 0, rollDeg: 4);
      final refRoll = SphereDeviceAngleValidator.computeGravityRollDegrees(
        photo1,
      )!;

      final withinMargin = _portraitOrientation(headingDeg: 45, rollDeg: 12);
      final validation = SphereDeviceAngleValidator.validate(
        orientation: withinMargin,
        referenceRollDegrees: refRoll,
        maxDeviationDegrees: 10.0,
      );

      expect(validation.isValid, isTrue);
      expect(validation.hasInitialReference, isTrue);
      expect(validation.deviationDegrees, closeTo(8.0, 0.2));
      expect(validation.guidanceMessage, isNull);
    });

    test('rejeita inclinação excessiva à direita ou à esquerda com instrução', () {
      final tiltedRight = _portraitOrientation(headingDeg: 90, rollDeg: 14);
      final rightValidation = SphereDeviceAngleValidator.validate(
        orientation: tiltedRight,
        referenceRollDegrees: 0,
        maxDeviationDegrees: 10.0,
      );
      expect(rightValidation.isValid, isFalse);
      expect(rightValidation.deviationDegrees, closeTo(14.0, 0.2));
      expect(
        rightValidation.guidanceMessage,
        'Incline um pouco para a esquerda',
      );

      final tiltedLeft = _portraitOrientation(headingDeg: 90, rollDeg: -15);
      final leftValidation = SphereDeviceAngleValidator.validate(
        orientation: tiltedLeft,
        referenceRollDegrees: 0,
        maxDeviationDegrees: 10.0,
      );
      expect(leftValidation.isValid, isFalse);
      expect(leftValidation.deviationDegrees, closeTo(-15.0, 0.2));
      expect(
        leftValidation.guidanceMessage,
        'Incline um pouco para a direita',
      );
    });

    test('isenta validação de roll nos polos (zênite/nadir)', () {
      final zenith = _portraitOrientation(elevationDeg: 85, rollDeg: 40);
      final result = SphereDeviceAngleValidator.validate(
        orientation: zenith,
        referenceRollDegrees: 0,
        maxDeviationDegrees: 10.0,
      );
      expect(result.isExemptAtPole, isTrue);
      expect(result.isValid, isTrue);
    });
  });

  group('SphereCaptureGuide.nextSequentialTarget', () {
    test('avança sequencialmente do primeiro ao último ponto e faz wrap após desfazer', () {
      final guide = SphereCaptureGuide.fromGuided16(initialHeading: 0);
      final first = guide.nextSequentialTarget();
      expect(first?.id, guide.targets[0].id);

      guide.markCaptured(guide.targets[0].id);
      final second = guide.nextSequentialTarget(afterTargetId: guide.targets[0].id);
      expect(second?.id, guide.targets[1].id);

      // Marca todos exceto o índice 0 (como se o usuário tivesse desfeito).
      for (var i = 1; i < guide.targets.length; i++) {
        guide.markCaptured(guide.targets[i].id);
      }
      guide.unmarkCaptured(guide.targets[0].id);

      final wrapped = guide.nextSequentialTarget(
        afterTargetId: guide.targets.last.id,
      );
      expect(wrapped?.id, guide.targets[0].id);
    });
  });

  group('SphereGuidedCaptureTracker (timer acessível 2.0s + ângulo)', () {
    test('conta progresso de 2.0s e dispara ao completar estável dentro do ângulo', () {
      const config = SphereCaptureStabilityConfig.accessible();
      final tracker = SphereGuidedCaptureTracker(stabilityConfig: config);
      final guide = SphereCaptureGuide.fromGuided16(initialHeading: 0);
      final target = guide.targets.first;

      final t0 = _portraitOrientation(
        headingDeg: 0,
        elevationDeg: 0,
        rollDeg: 2,
        timestampNanos: 2_000_000_000,
        angularVelocityDegPerSec: 1.0,
      );
      final eval0 = tracker.evaluate(
        orientation: t0,
        guide: guide,
        activeTarget: target,
        isBusy: false,
        referenceRollDegrees: 0,
      );
      expect(eval0.readiness, SphereCaptureReadiness.stabilizing);
      expect(eval0.stabilizationProgress, closeTo(0.0, 0.01));
      expect(eval0.remainingStableDuration.inMilliseconds, 2000);
      expect(eval0.shouldCapture, isFalse);

      final t1 = _portraitOrientation(
        headingDeg: 0,
        elevationDeg: 0,
        rollDeg: 3,
        timestampNanos: 3_000_000_000,
        angularVelocityDegPerSec: 1.0,
      );
      final eval1 = tracker.evaluate(
        orientation: t1,
        guide: guide,
        activeTarget: target,
        isBusy: false,
        referenceRollDegrees: 0,
      );
      expect(eval1.readiness, SphereCaptureReadiness.stabilizing);
      expect(eval1.stabilizationProgress, closeTo(0.5, 0.01));
      expect(eval1.remainingStableDuration.inMilliseconds, 1000);

      final t2 = _portraitOrientation(
        headingDeg: 0,
        elevationDeg: 0,
        rollDeg: 2,
        timestampNanos: 4_000_000_000,
        angularVelocityDegPerSec: 1.0,
      );
      final eval2 = tracker.evaluate(
        orientation: t2,
        guide: guide,
        activeTarget: target,
        isBusy: false,
        referenceRollDegrees: 0,
      );
      expect(eval2.readiness, SphereCaptureReadiness.ready);
      expect(eval2.shouldCapture, isTrue);
      expect(eval2.stabilizationProgress, 1.0);
      expect(eval2.remainingStableDuration, Duration.zero);
    });

    test('bloqueia e zera o temporizador se a inclinação exceder a margem da Foto #1', () {
      const config = SphereCaptureStabilityConfig.accessible();
      final tracker = SphereGuidedCaptureTracker(stabilityConfig: config);
      final guide = SphereCaptureGuide.fromGuided16(initialHeading: 0);
      final target = guide.targets.first;

      final tilted = _portraitOrientation(
        headingDeg: 0,
        elevationDeg: 0,
        rollDeg: 18,
        timestampNanos: 5_000_000_000,
        angularVelocityDegPerSec: 0.5,
      );
      final eval = tracker.evaluate(
        orientation: tilted,
        guide: guide,
        activeTarget: target,
        isBusy: false,
        referenceRollDegrees: 0,
      );

      expect(eval.readiness, SphereCaptureReadiness.misaligned);
      expect(eval.isAngleValid, isFalse);
      expect(eval.shouldCapture, isFalse);
      expect(eval.stabilizationProgress, 0.0);
    });

    test('histerese mantém contagem ativa diante de micro-tremor leve', () {
      const config = SphereCaptureStabilityConfig.accessible();
      final tracker = SphereGuidedCaptureTracker(stabilityConfig: config);
      final guide = SphereCaptureGuide.fromStandard1x(initialHeading: 0);
      final target = guide.targets.first;

      final t0 = _portraitOrientation(
        headingDeg: 0,
        elevationDeg: 0,
        rollDeg: 0,
        timestampNanos: 2_000_000_000,
        angularVelocityDegPerSec: 1.0,
      );
      final eval0 = tracker.evaluate(
        orientation: t0,
        guide: guide,
        activeTarget: target,
        isBusy: false,
        referenceRollDegrees: 0,
      );
      expect(eval0.readiness, SphereCaptureReadiness.stabilizing);

      // Pequeno tremor de 14°/s (acima de 10°/s mas dentro da histerese 25°/s)
      // não deve cancelar a contagem em andamento.
      final t1 = _portraitOrientation(
        headingDeg: 0,
        elevationDeg: 0,
        rollDeg: 1,
        timestampNanos: 3_000_000_000,
        angularVelocityDegPerSec: 14.0,
      );
      final eval1 = tracker.evaluate(
        orientation: t1,
        guide: guide,
        activeTarget: target,
        isBusy: false,
        referenceRollDegrees: 0,
      );
      expect(eval1.readiness, SphereCaptureReadiness.stabilizing);
      expect(eval1.stabilizationProgress, closeTo(0.5, 0.01));
    });
  });

  group('SphereLensPreset (0.5x=16, 1.0x=18, iOS/Android) & Timer Format', () {
    test('0.5x gera exatamente 16 fotos com cobertura 360° completa (superior e inferior)', () {
      final guide = SphereCaptureGuide.fromUltraWide05x(initialHeading: 10);
      expect(SphereLensPreset.ultraWide05x.expectedPhotoCount, 16);
      expect(guide.totalCount, 16);
      expect(guide.targets.where((t) => t.elevation == 0), hasLength(8));
      expect(guide.targets.where((t) => t.elevation == 50), hasLength(4));
      expect(guide.targets.where((t) => t.elevation == -50), hasLength(4));

      // Validação de cobertura esférica 360°×180° (sem cortes/buracos).
      final validator = SphericalCoverageValidator(
        geometry: const CameraGeometry(
          horizontalFovDegrees: 78.0,
          verticalFovDegrees: 96.0,
        ),
        sampling: const SphericalSamplingConfig(sampleCount: 1024),
      );
      final orientations = [
        for (final t in guide.targets)
          SphereCaptureOptimizer.orientationForDirection(
            heading: t.heading,
            elevation: t.elevation,
          ),
      ];
      final coverage = validator.validate(orientations);
      expect(coverage.coveragePercent, greaterThanOrEqualTo(99.5));

      // Validação de contagem de sessão: 15 fotos é inválido; 16 fotos é válido.
      expect(SphereLensPreset.ultraWide05x.isSessionPhotoCountValid(15), isFalse);
      expect(SphereLensPreset.ultraWide05x.isSessionPhotoCountValid(16), isTrue);
      for (var i = 0; i < 15; i++) {
        guide.markCaptured(guide.targets[i].id);
      }
      expect(guide.hasRequiredPhotoCount(15), isFalse);
      guide.markCaptured(guide.targets[15].id);
      expect(guide.hasRequiredPhotoCount(16), isTrue);
    });

    test('1.0x gera exatamente 18 fotos com cobertura 360° completa (superior e inferior)', () {
      final guide = SphereCaptureGuide.fromStandard1x(initialHeading: 20);
      expect(SphereLensPreset.standard1x.expectedPhotoCount, 18);
      expect(guide.totalCount, 18);
      expect(guide.targets.where((t) => t.elevation == 0), hasLength(8));
      expect(guide.targets.where((t) => t.elevation == 50), hasLength(5));
      expect(guide.targets.where((t) => t.elevation == -50), hasLength(5));

      // Validação de cobertura esférica 360°×180° em lente padrão 4:3 (56°×71°).
      final validator = SphericalCoverageValidator(
        geometry: const CameraGeometry(
          horizontalFovDegrees: 56.0,
          verticalFovDegrees: 71.0,
        ),
        sampling: const SphericalSamplingConfig(sampleCount: 1024),
      );
      final orientations = [
        for (final t in guide.targets)
          SphereCaptureOptimizer.orientationForDirection(
            heading: t.heading,
            elevation: t.elevation,
          ),
      ];
      final coverage = validator.validate(orientations);
      expect(coverage.coveragePercent, greaterThanOrEqualTo(99.0));

      // Validação de contagem de sessão: 17 fotos é inválido; 18 fotos é válido.
      expect(SphereLensPreset.standard1x.isSessionPhotoCountValid(17), isFalse);
      expect(SphereLensPreset.standard1x.isSessionPhotoCountValid(18), isTrue);
      for (var i = 0; i < 17; i++) {
        guide.markCaptured(guide.targets[i].id);
      }
      expect(guide.hasRequiredPhotoCount(17), isFalse);
      guide.markCaptured(guide.targets[17].id);
      expect(guide.hasRequiredPhotoCount(18), isTrue);
    });

    test('classifica corretamente 0.5x vs 1.0x em Android OEM (paisagem) e iOS (iPhone)', () {
      // Samsung / Motorola 1.0x reporta FOV bruto em paisagem (~75°×58°, sensorOrientation=90°):
      // NÃO pode ser classificado como 0.5x!
      expect(
        SphereLensPreset.detect(
          label: 'Principal',
          horizontalFov: 75.0,
          verticalFov: 58.0,
          sensorOrientationDeg: 90,
        ),
        SphereLensPreset.standard1x,
      );
      expect(
        SphereLensPreset.detect(
          horizontalFov: 75.0,
          verticalFov: 58.0,
          sensorOrientationDeg: 90,
        ),
        SphereLensPreset.standard1x,
      );

      // iPhone 1.0x (videoFieldOfView = 70°, verticalFov = 54°, sensorOrientation = 90°):
      expect(
        SphereLensPreset.detect(
          horizontalFov: 70.0,
          verticalFov: 54.0,
          sensorOrientationDeg: 90,
        ),
        SphereLensPreset.standard1x,
      );

      // Samsung / Motorola / iPhone 0.5x (paisagem ~112°×84°, sensorOrientation=90°):
      expect(
        SphereLensPreset.detect(
          label: 'Ultrawide',
          horizontalFov: 112.0,
          verticalFov: 84.0,
          sensorOrientationDeg: 90,
        ),
        SphereLensPreset.ultraWide05x,
      );
      expect(
        SphereLensPreset.detect(
          horizontalFov: 112.0,
          verticalFov: 84.0,
          sensorOrientationDeg: 90,
        ),
        SphereLensPreset.ultraWide05x,
      );

      // Dispositivo sem lente 0.5x (sem metadados): fallback seguro para 1.0x (18 fotos).
      expect(SphereLensPreset.detect(), SphereLensPreset.standard1x);

      final plan05 = computeCapturePlanInIsolate(
        const CapturePlanRequest(
          horizontalFov: 78.0,
          verticalFov: 96.0,
          angularToleranceDegrees: 5.5,
          initialHeading: 0,
          useGuided16: true,
          lensPreset: SphereLensPreset.ultraWide05x,
        ),
      );
      expect(plan05?.toGuide().totalCount, 16);

      final plan1x = computeCapturePlanInIsolate(
        const CapturePlanRequest(
          horizontalFov: 56.0,
          verticalFov: 71.0,
          angularToleranceDegrees: 5.5,
          initialHeading: 0,
          useGuided16: true,
          lensPreset: SphereLensPreset.standard1x,
        ),
      );
      expect(plan1x?.toGuide().totalCount, 18);
    });

    test('formatTimerSeconds só exibe 0.0s no instante exato do disparo', () {
      expect(
        SphereCaptureOverlay.formatTimerSeconds(
          const Duration(milliseconds: 2000),
        ),
        '2.0s',
      );
      expect(
        SphereCaptureOverlay.formatTimerSeconds(
          const Duration(milliseconds: 40),
        ),
        '0.1s',
      );
      expect(
        SphereCaptureOverlay.formatTimerSeconds(Duration.zero),
        '0.0s',
      );
    });
  });

  group('SpherePhotoCaptureConfig + CapturePersistenceIsolate', () {
    test('restaura Option 1 Optimized JPEG (2048px, 85%, sem re-compressão agressiva) e remove origem temporária', () async {
      final tempDir = await Directory.systemTemp.createTemp(
        'sphere_photo_opt_test_',
      );
      addTearDown(() async {
        if (await tempDir.exists()) await tempDir.delete(recursive: true);
      });

      const config = SpherePhotoCaptureConfig.accessible();
      expect(config.format, SpherePhotoFormat.jpeg);
      expect(config.maxLongEdge, 2048);
      expect(config.jpegQuality, 85);
      expect(config.maxFileSizeBytes, isNull);
      expect(config.minAdaptiveJpegQuality, 85);

      // Cria uma imagem sintética de 2400x1600 com textura para exercitar
      // redimensionamento para 2048px e compressão JPEG 85%.
      final synthetic = img.Image(width: 2400, height: 1600);
      for (var y = 0; y < synthetic.height; y += 2) {
        for (var x = 0; x < synthetic.width; x += 2) {
          synthetic.setPixelRgb(
            x,
            y,
            (x * 7 + y * 3) & 0xFF,
            (x * 5 + y * 11) & 0xFF,
            (x * 13 + y * 2) & 0xFF,
          );
        }
      }

      final sourceFile = File('${tempDir.path}/camera_cache.jpg');
      await sourceFile.writeAsBytes(img.encodeJpg(synthetic, quality: 98));
      final destPath = '${tempDir.path}/frame_1.jpg';

      final result = await CapturePersistenceIsolate().persistFrame(
        FramePersistRequest(
          sourcePath: sourceFile.path,
          destinationPath: destPath,
          jpegQuality: config.jpegQuality,
          maxLongEdge: config.maxLongEdge,
          reencode: config.reencode,
          maxFileSizeBytes: config.maxFileSizeBytes,
          minAdaptiveJpegQuality: config.minAdaptiveJpegQuality,
          deleteSource: true,
        ),
      );

      expect(result.width, 2048);
      expect(result.height, lessThanOrEqualTo(2048));
      expect(await sourceFile.exists(), isFalse);
      expect(await File(destPath).exists(), isTrue);

      final persistedBytes = await File(destPath).readAsBytes();
      expect(persistedBytes[0], 0xFF);
      expect(persistedBytes[1], 0xD8);
      expect(result.byteLength, persistedBytes.length);
    });
  });

  group('SphereCaptureOverlay & SphereCoveragePanel (Acessibilidade UI)', () {
    testWidgets(
      'exibe círculos laranja sem números, tempo numérico acima do círculo e seta após Foto #1',
      (tester) async {
        final guide = SphereCaptureGuide.fromGuided16(initialHeading: 0);
        guide.markCaptured(guide.targets[0].id);
        final nextTarget = guide.targets[1]; // heading = 45°, fora do centro
        final orientation = _portraitOrientation(headingDeg: 0, rollDeg: 0);

        final eval = SphereGuidedEvaluation(
          readiness: SphereCaptureReadiness.stabilizing,
          stabilizationProgress: 0.4,
          remainingStableDuration: const Duration(milliseconds: 1200),
          totalStableDuration: const Duration(milliseconds: 2000),
          angleValidation: SphereDeviceAngleValidator.validate(
            orientation: orientation,
            referenceRollDegrees: 0,
          ),
        );

        await tester.pumpWidget(
          MaterialApp(
            home: Scaffold(
              body: SizedBox(
                width: 400,
                height: 760,
                child: SphereCaptureOverlay(
                  captureMode: SphereCaptureMode.fullSphere,
                  guide: guide,
                  orientation: orientation,
                  activeTarget: nextTarget,
                  frames: [
                    SphereCapturedFrame(
                      path: '/tmp/non_existent_test_frame.jpg',
                      capturedAt: DateTime(2026, 1, 1),
                      targetId: guide.targets[0].id,
                      orientation: orientation,
                    ),
                  ],
                  horizontalFov: 110,
                  verticalFov: 90,
                  readiness: SphereCaptureReadiness.stabilizing,
                  stabilityConfig:
                      const SphereCaptureStabilityConfig.accessible(),
                  evaluation: eval,
                  isPlanningCapture: false,
                ),
              ),
            ),
          ),
        );

        // Nenhuma sequência numérica ("1", "2", "3", ...) nos marcadores.
        expect(find.text('1'), findsNothing);
        expect(find.text('2'), findsNothing);
        expect(find.text('3'), findsNothing);

        // Círculo laranja ativo + anel temporizador complementar + tempo numérico acima.
        final timerTextFinder = find.byKey(
          const Key('sphere_active_target_timer_text'),
        );
        final activeCircleFinder = find.byKey(
          Key('sphere_target_${nextTarget.id}'),
        );
        expect(timerTextFinder, findsOneWidget);
        expect(find.text('1.2s'), findsOneWidget);
        expect(
          find.byKey(const Key('sphere_active_target_timer_ring')),
          findsOneWidget,
        );
        expect(activeCircleFinder, findsOneWidget);

        // Confirma que o texto numérico está posicionado ACIMA do círculo laranja.
        final timerRect = tester.getRect(timerTextFinder);
        final circleRect = tester.getRect(activeCircleFinder);
        expect(timerRect.bottom, lessThanOrEqualTo(circleRect.top));

        // Confirma que a seta direcional está visível após a Foto #1.
        expect(find.byKey(const Key('sphere_directional_arrow')), findsOneWidget);

        // Confirma que SphereCoveragePanel renderiza marcadores sem números.
        expect(
          find.byKey(Key('sphere_coverage_dot_${guide.targets[0].id}')),
          findsOneWidget,
        );
      },
    );

    testWidgets('exibe alerta de inclinação quando aparelho excede margem da Foto #1', (
      tester,
    ) async {
      final guide = SphereCaptureGuide.fromGuided16(initialHeading: 0);
      final tilted = _portraitOrientation(headingDeg: 0, rollDeg: 16);
      final angleValidation = SphereDeviceAngleValidator.validate(
        orientation: tilted,
        referenceRollDegrees: 0,
        maxDeviationDegrees: 10.0,
      );

      await tester.pumpWidget(
        MaterialApp(
          home: Scaffold(
            body: SizedBox(
              width: 400,
              height: 760,
              child: SphereCaptureOverlay(
                captureMode: SphereCaptureMode.fullSphere,
                guide: guide,
                orientation: tilted,
                activeTarget: guide.targets.first,
                frames: const [],
                horizontalFov: 70,
                verticalFov: 85,
                readiness: SphereCaptureReadiness.misaligned,
                stabilityConfig:
                    const SphereCaptureStabilityConfig.accessible(),
                evaluation: SphereGuidedEvaluation(
                  readiness: SphereCaptureReadiness.misaligned,
                  remainingStableDuration: const Duration(seconds: 2),
                  totalStableDuration: const Duration(seconds: 2),
                  angleValidation: angleValidation,
                ),
                isPlanningCapture: false,
              ),
            ),
          ),
        ),
      );

      expect(find.text('Incline um pouco para a esquerda'), findsOneWidget);
      expect(
        find.byKey(const Key('sphere_angle_deviation_badge')),
        findsOneWidget,
      );
      // Antes da Foto #1, a seta direcional de transição ainda não aparece.
      expect(find.byKey(const Key('sphere_directional_arrow')), findsNothing);
    });
  });
}
