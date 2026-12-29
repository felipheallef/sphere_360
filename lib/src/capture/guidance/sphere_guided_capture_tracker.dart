import 'dart:math' as math;

import 'package:flutter/foundation.dart';

import '../../logging/sphere_logger.dart';
import '../../orientation/sphere_orientation.dart';
import '../../orientation/sphere_orientation_history.dart';
import 'sphere_capture_guide.dart';
import 'sphere_capture_stability.dart';
import 'sphere_device_angle_validator.dart';

class SphereGuidedEvaluation {
  final SphereCaptureReadiness readiness;
  final bool shouldCapture;
  final String? blockReason;
  final double stabilizationProgress;
  final Duration remainingStableDuration;
  final Duration totalStableDuration;
  final SphereDeviceAngleValidation? angleValidation;

  const SphereGuidedEvaluation({
    required this.readiness,
    this.shouldCapture = false,
    this.blockReason,
    this.stabilizationProgress = 0.0,
    this.remainingStableDuration = Duration.zero,
    this.totalStableDuration = Duration.zero,
    this.angleValidation,
  });

  bool get isAngleValid => angleValidation?.isValid ?? true;
}

/// Controla estabilidade, alinhamento angular, validação de inclinação em
/// relação à primeira foto e janela de disparo automático para a captura 360°.
class SphereGuidedCaptureTracker {
  /// Debounce curto após a captura para evitar disparo duplicado no mesmo alvo
  /// sem atrasar a transição para o próximo ponto.
  static const int captureCooldownNanos = 300000000;

  /// Margem extra de histerese aplicada enquanto a contagem regressiva já está
  /// ativa para que micro-tremores não cancelem a foto faltando frações de segundo.
  static const double _countdownDirectionHysteresisDeg = 2.5;
  static const double _countdownSpeedMultiplier = 2.5;

  final SphereCaptureStabilityConfig stabilityConfig;
  final SphereOrientationHistory history = SphereOrientationHistory();

  SphereOrientation? _previousSample;
  int? _alignedSinceNanos;
  int _nextAllowedCaptureAtNanos = 0;
  DateTime _lastBlockLog = DateTime.fromMillisecondsSinceEpoch(0);

  SphereGuidedCaptureTracker({required this.stabilityConfig});

  void logBlockIfNeeded(String? reason) {
    if (!kDebugMode || reason == null) return;
    final now = DateTime.now();
    if (now.difference(_lastBlockLog).inMilliseconds < 500) return;
    _lastBlockLog = now;
    SphereLogger.debug('Captura aguardando: $reason', tag: 'Capture');
  }

  void resetAlignment({bool clearCooldown = false}) {
    _alignedSinceNanos = null;
    if (clearCooldown) {
      _nextAllowedCaptureAtNanos = 0;
    }
  }

  void recordSample(SphereOrientation orientation) {
    history.add(orientation);
  }

  SphereGuidedEvaluation evaluate({
    required SphereOrientation orientation,
    required SphereCaptureGuide? guide,
    required SphereCaptureTarget? activeTarget,
    required bool isBusy,
    double? referenceRollDegrees,
  }) {
    final previous = _previousSample;
    _previousSample = orientation;
    final totalDuration = stabilityConfig.requiredStableDuration;

    if (guide == null || activeTarget == null || guide.isComplete || isBusy) {
      _alignedSinceNanos = null;
      return SphereGuidedEvaluation(
        readiness: SphereCaptureReadiness.misaligned,
        blockReason: guide != null
            ? 'captura indisponível: alvo/estado ocupado'
            : null,
        remainingStableDuration: totalDuration,
        totalStableDuration: totalDuration,
      );
    }

    final angleValidation = SphereDeviceAngleValidator.validate(
      orientation: orientation,
      referenceRollDegrees: referenceRollDegrees,
      target: activeTarget,
      maxDeviationDegrees: stabilityConfig.maxRollDeviationDegrees,
      initialMaxDeviationDegrees: stabilityConfig.initialCaptureMaxRollDegrees,
    );

    final direction = SphereCameraDirection.fromOrientation(orientation);
    final match = matchTarget(
      activeTarget,
      direction,
      orientation: orientation,
    );

    final alreadyCounting = _alignedSinceNanos != null;
    final effectiveAngularTolerance = alreadyCounting
        ? stabilityConfig.angularToleranceDegrees +
              _countdownDirectionHysteresisDeg
        : stabilityConfig.angularToleranceDegrees;
    final directionAligned = match.errorDegrees <= effectiveAngularTolerance;
    final targetRollAligned =
        match.rollErrorDegrees == null ||
        match.target.rollToleranceDegrees == null ||
        match.rollErrorDegrees! <= match.target.rollToleranceDegrees!;
    if (!directionAligned || !targetRollAligned || !angleValidation.isValid) {
      _alignedSinceNanos = null;
      return SphereGuidedEvaluation(
        readiness: SphereCaptureReadiness.misaligned,
        blockReason: !directionAligned
            ? 'erro de direção ${match.errorDegrees.toStringAsFixed(1)}°'
            : !angleValidation.isValid
            ? 'ângulo lateral ${angleValidation.deviationDegrees.toStringAsFixed(1)}° '
                  '(margem ±${angleValidation.maxAllowedDeviationDegrees.toStringAsFixed(0)}°)'
            : 'roll ${match.rollErrorDegrees!.toStringAsFixed(1)}° '
                  '(limite ${match.target.rollToleranceDegrees!.toStringAsFixed(1)}°)',
        remainingStableDuration: totalDuration,
        totalStableDuration: totalDuration,
        angleValidation: angleValidation,
      );
    }

    final angularSpeed =
        orientation.angularVelocityDegreesPerSecond ??
        calculateAngularSpeed(previous, orientation);
    final effectiveMaxSpeed = alreadyCounting
        ? stabilityConfig.maximumAngularSpeedDegreesPerSecond *
              _countdownSpeedMultiplier
        : stabilityConfig.maximumAngularSpeedDegreesPerSecond;

    if (angularSpeed == null || angularSpeed > effectiveMaxSpeed) {
      _alignedSinceNanos = null;
      return SphereGuidedEvaluation(
        readiness: SphereCaptureReadiness.moving,
        blockReason: angularSpeed == null
            ? 'sem intervalo válido entre amostras do sensor'
            : 'movimento ${angularSpeed.toStringAsFixed(1)}°/s',
        remainingStableDuration: totalDuration,
        totalStableDuration: totalDuration,
        angleValidation: angleValidation,
      );
    }

    final now = orientation.timestampNanos;
    if (now < _nextAllowedCaptureAtNanos) {
      _alignedSinceNanos = null;
      return SphereGuidedEvaluation(
        readiness: SphereCaptureReadiness.moving,
        blockReason: 'cooldown ativo',
        remainingStableDuration: totalDuration,
        totalStableDuration: totalDuration,
        angleValidation: angleValidation,
      );
    }

    _alignedSinceNanos ??= now;
    final stableDuration = now - _alignedSinceNanos!;
    final requiredStableNanos =
        stabilityConfig.requiredStableDuration.inMicroseconds * 1000;
    if (stableDuration < requiredStableNanos) {
      final progress = requiredStableNanos <= 0
          ? 1.0
          : (stableDuration / requiredStableNanos).clamp(0.0, 1.0).toDouble();
      final remainingMicros = math.max(
        0,
        ((requiredStableNanos - stableDuration) / 1000).ceil(),
      );
      return SphereGuidedEvaluation(
        readiness: SphereCaptureReadiness.stabilizing,
        blockReason:
            'estabilidade ${stableDuration ~/ 1000000}ms/${requiredStableNanos ~/ 1000000}ms',
        stabilizationProgress: progress,
        remainingStableDuration: Duration(microseconds: remainingMicros),
        totalStableDuration: totalDuration,
        angleValidation: angleValidation,
      );
    }

    _alignedSinceNanos = null;
    _nextAllowedCaptureAtNanos = now + captureCooldownNanos;
    return SphereGuidedEvaluation(
      readiness: SphereCaptureReadiness.ready,
      shouldCapture: true,
      stabilizationProgress: 1.0,
      remainingStableDuration: Duration.zero,
      totalStableDuration: totalDuration,
      angleValidation: angleValidation,
    );
  }

  SphereOrientationSelection? selectOrientationForPicture(
    int? exposureTimestampNanos,
    int? timestampSource, {
    required SphereOrientation? fallback,
  }) {
    // Camera2 SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME = 1.
    if (timestampSource != 1 || exposureTimestampNanos == null) {
      return fallback == null
          ? null
          : SphereOrientationSelection(
              orientation: fallback,
              orientationTimestampNanos: fallback.timestampNanos,
              deltaNanos: 0,
              method: 'trigger_fallback',
              reliable: false,
            );
    }
    return history.select(exposureTimestampNanos);
  }

  static SphereTargetMatch matchTarget(
    SphereCaptureTarget target,
    SphereCameraDirection direction, {
    SphereOrientation? orientation,
  }) {
    final rollError = orientation == null || target.orientation == null
        ? null
        : rollDifferenceDegrees(target.orientation!, orientation);
    return SphereTargetMatch(
      target: target,
      errorDegrees: direction.angularDistanceTo(target),
      rollErrorDegrees: rollError,
    );
  }

  static double? calculateAngularSpeed(
    SphereOrientation? previous,
    SphereOrientation current,
  ) {
    if (previous == null) return null;
    final deltaNanos = current.timestampNanos - previous.timestampNanos;
    if (deltaNanos <= 0 || deltaNanos > 300000000) return null;

    final p = _normalize(previous);
    final c = _normalize(current);
    final dot = p.w * c.w + p.x * c.x + p.y * c.y + p.z * c.z;
    final normalizedDot = dot.abs().clamp(0.0, 1.0).toDouble();
    final angleDegrees = 2 * math.acos(normalizedDot) * 180 / math.pi;
    return angleDegrees / (deltaNanos / 1000000000.0);
  }

  static double rollDifferenceDegrees(
    SphereOrientation expected,
    SphereOrientation actual,
  ) {
    final relative = _multiply(
      _inverse(_normalize(expected)),
      _normalize(actual),
    );
    final roll = 2 * math.atan2(relative.z.abs(), relative.w.abs());
    return (roll * 180 / math.pi).clamp(0.0, 180.0).toDouble();
  }

  static SphereOrientation _normalize(SphereOrientation value) {
    final norm = math.sqrt(
      value.w * value.w +
          value.x * value.x +
          value.y * value.y +
          value.z * value.z,
    );
    if (norm < 1e-12) {
      return SphereOrientation(
        w: 1,
        x: 0,
        y: 0,
        z: 0,
        timestampNanos: value.timestampNanos,
      );
    }
    return SphereOrientation(
      w: value.w / norm,
      x: value.x / norm,
      y: value.y / norm,
      z: value.z / norm,
      timestampNanos: value.timestampNanos,
    );
  }

  static SphereOrientation _inverse(SphereOrientation value) => SphereOrientation(
    w: value.w,
    x: -value.x,
    y: -value.y,
    z: -value.z,
    timestampNanos: value.timestampNanos,
  );

  static SphereOrientation _multiply(SphereOrientation a, SphereOrientation b) =>
      SphereOrientation(
        w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        timestampNanos: b.timestampNanos,
      );
}
