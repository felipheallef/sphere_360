import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:flutter/material.dart';

import '../../../orientation/sphere_orientation.dart';
import '../../guidance/sphere_capture_guide.dart';
import '../../guidance/sphere_capture_stability.dart';
import '../../guidance/sphere_device_angle_validator.dart';
import '../../guidance/sphere_guided_capture_tracker.dart';
import '../../models/sphere_capture_session.dart';
import '../../planning/sphere_capture_plan_runner.dart';
import 'sphere_coverage_panel.dart';
import 'sphere_incremental_preview.dart';

/// Paleta acessível da captura guiada:
/// - Laranja vibrante (#F97316) para os círculos de captura;
/// - Azul-ciano complementar (#00C2FF, ~180° oposto no círculo cromático) para
///   o temporizador e a seta direcional;
/// - Esmeralda (#34D399) para confirmação de captura;
/// - Rosa-alerta (#FB7185) para aviso de inclinação fora da margem segura.
abstract final class SphereAccessibleColors {
  static const Color targetOrange = Color(0xFFF97316);
  static const Color targetOrangeSoft = Color(0xFFE65100);
  static const Color timerComplementary = Color(0xFF00C2FF);
  static const Color readyEmerald = Color(0xFF34D399);
  static const Color angleWarnRose = Color(0xFFFB7185);
  static const Color hudSurface = Color(0xFF07151D);
}

/// Canvas de captura 360° focado em acessibilidade:
/// - Pontos exibidos como círculos laranja (sem sequência numérica);
/// - Anel temporizador em cor complementar (#00C2FF) ao redor do ponto ativo
///   com o tempo numérico legível acima do círculo;
/// - Seta direcional contínua (após a 1ª foto até a última) guiando até o
///   próximo ponto;
/// - Validação visual de inclinação lateral em relação ao ângulo da 1ª foto.
class SphereCaptureOverlay extends StatelessWidget {
  final Widget? cameraPreview;
  final SphereCaptureMode captureMode;
  final SphereCaptureGuide? guide;
  final SphereOrientation? orientation;
  final SphereCaptureTarget? activeTarget;
  final List<SphereCapturedFrame> frames;
  final double horizontalFov;
  final double verticalFov;
  final SphereCaptureReadiness readiness;
  final SphereCaptureStabilityConfig stabilityConfig;
  final SphereGuidedEvaluation? evaluation;
  final bool isPlanningCapture;

  const SphereCaptureOverlay({
    super.key,
    this.cameraPreview,
    required this.captureMode,
    required this.guide,
    required this.orientation,
    required this.activeTarget,
    required this.frames,
    required this.horizontalFov,
    required this.verticalFov,
    required this.readiness,
    required this.stabilityConfig,
    this.evaluation,
    required this.isPlanningCapture,
  });

  /// Formata o tempo restante de captura usando arredondamento para cima em
  /// décimos de segundo (`2.0s` → `0.1s` → `0.0s`), garantindo que `0.0s` só
  /// apareça no exato instante em que a foto é disparada.
  static String formatTimerSeconds(Duration duration) {
    final ms = duration.inMilliseconds;
    if (ms <= 0) return '0.0s';
    final tenths = (ms / 100.0).ceil();
    final seconds = (tenths / 10.0).clamp(0.1, 99.9);
    return '${seconds.toStringAsFixed(1)}s';
  }

  @override
  Widget build(BuildContext context) {
    return LayoutBuilder(
      builder: (context, constraints) {
        final currentGuide = guide;
        final currentOrientation = orientation;
        final direction = currentOrientation == null
            ? null
            : SphereCameraDirection.fromOrientation(currentOrientation);

        SphereTargetMatch? match;
        final projections =
            <
              ({SphereCaptureTarget target, SphereTargetProjection projection})
            >[];

        if (currentGuide != null &&
            currentOrientation != null &&
            direction != null) {
          if (activeTarget != null) {
            match = SphereGuidedCaptureTracker.matchTarget(
              activeTarget!,
              direction,
              orientation: currentOrientation,
            );
          }

          for (final target in currentGuide.targets) {
            if (currentGuide.isCaptured(target.id)) continue;
            final targetProjection = SphereTargetProjection.project(
              target: target,
              orientation: currentOrientation,
              horizontalFov: horizontalFov,
              verticalFov: verticalFov,
            );
            if (targetProjection != null &&
                targetProjection.x >= -1 &&
                targetProjection.x <= 1 &&
                targetProjection.y >= -1 &&
                targetProjection.y <= 1) {
              projections.add((target: target, projection: targetProjection));
            }
          }
        }

        final imageRect =
            Offset.zero & ui.Size(constraints.maxWidth, constraints.maxHeight);
        final currentEval = evaluation;
        final angleValidation = currentEval?.angleValidation;
        final angleNeedsFix =
            angleValidation != null && !angleValidation.isValid;
        final targetReady = readiness == SphereCaptureReadiness.ready;
        final targetStabilizing =
            readiness == SphereCaptureReadiness.stabilizing;
        final targetAligned =
            match != null &&
            match.errorDegrees <= stabilityConfig.angularToleranceDegrees;
        final rollNeedsFix =
            angleNeedsFix ||
            (match != null &&
                targetAligned &&
                match.rollErrorDegrees != null &&
                match.target.rollToleranceDegrees != null &&
                match.rollErrorDegrees! > match.target.rollToleranceDegrees!);

        final timerProgress = targetReady
            ? 1.0
            : (currentEval?.stabilizationProgress ?? 0.0).clamp(0.0, 1.0);
        final remainingDuration = targetReady
            ? Duration.zero
            : (currentEval?.remainingStableDuration ??
                  stabilityConfig.requiredStableDuration);
        final timerLabel = formatTimerSeconds(remainingDuration);

        final reticleColor = targetReady
            ? SphereAccessibleColors.readyEmerald
            : rollNeedsFix
            ? SphereAccessibleColors.angleWarnRose
            : (targetStabilizing || targetAligned)
            ? SphereAccessibleColors.timerComplementary
            : Colors.white.withValues(alpha: 0.9);

        ({SphereCaptureTarget target, SphereTargetProjection projection})?
        activeProjection;
        if (match != null) {
          for (final item in projections) {
            if (item.target.id == match.target.id) {
              activeProjection = item;
              break;
            }
          }
        }
        final activeScreenPoint = activeProjection == null
            ? null
            : Offset(
                imageRect.left +
                    (activeProjection.projection.x + 1) * imageRect.width / 2,
                imageRect.top +
                    (activeProjection.projection.y + 1) * imageRect.height / 2,
              );

        // Seta direcional contínua: após a primeira foto ser capturada,
        // guia o usuário do primeiro ao último ponto.
        final showDirectionalArrow =
            currentGuide != null &&
            currentOrientation != null &&
            activeTarget != null &&
            !currentGuide.isComplete &&
            frames.isNotEmpty &&
            !targetAligned;
        final screenDirection =
            showDirectionalArrow
            ? _cameraSpaceDirectionToTarget(
                target: activeTarget!,
                orientation: currentOrientation,
              )
            : null;

        double? headingDelta;
        double? elevationDelta;
        if (match != null && direction != null && !targetAligned) {
          headingDelta =
              (match.target.heading - direction.heading + 540) % 360 - 180;
          elevationDelta = match.target.elevation - direction.elevation;
        }

        final (IconData guideIcon, String guideMessage, Color pillBorder) =
            targetReady
            ? (
                Icons.check_circle_rounded,
                'Capturando foto…',
                SphereAccessibleColors.readyEmerald,
              )
            : rollNeedsFix
            ? (
                Icons.screen_rotation_rounded,
                angleValidation?.guidanceMessage ?? 'Endireite o celular',
                SphereAccessibleColors.angleWarnRose,
              )
            : targetStabilizing
            ? (
                Icons.timer_rounded,
                'Mantenha firme · $timerLabel',
                SphereAccessibleColors.timerComplementary,
              )
            : readiness == SphereCaptureReadiness.moving
            ? (
                Icons.pan_tool_alt_rounded,
                'Segure o celular firme',
                SphereAccessibleColors.targetOrange,
              )
            : showDirectionalArrow && activeScreenPoint == null
            ? (
                Icons.navigation_rounded,
                _directionPhrase(headingDelta, elevationDelta),
                SphereAccessibleColors.timerComplementary,
              )
            : (
                Icons.adjust_rounded,
                'Centralize o círculo laranja na mira',
                SphereAccessibleColors.targetOrange.withValues(alpha: 0.75),
              );

        return Stack(
          fit: StackFit.expand,
          clipBehavior: Clip.hardEdge,
          children: [
            const ColoredBox(color: Color(0xFF050E14)),

            if (cameraPreview != null) Center(child: cameraPreview!),

            if (frames.isNotEmpty)
              Positioned.fill(
                child: SphereIncrementalPreview(
                  frames: List.unmodifiable(frames),
                  orientation: currentOrientation,
                  horizontalFov: horizontalFov,
                  verticalFov: verticalFov,
                ),
              ),

            if (currentGuide == null && !isPlanningCapture)
              _PreStartHeroHint(mode: captureMode),

            if (currentGuide != null) ...[
              _buildReticle(
                center: imageRect.center,
                color: reticleColor,
                targetReady: targetReady,
                targetAligned: targetAligned && !rollNeedsFix,
                angleValidation: angleValidation,
              ),

              if (showDirectionalArrow && screenDirection != null)
                Positioned.fill(
                  child: IgnorePointer(
                    child: Semantics(
                      key: const Key('sphere_directional_arrow'),
                      label: _directionPhrase(headingDelta, elevationDelta),
                      child: CustomPaint(
                        painter: _DirectionalArrowPainter(
                          center: imageRect.center,
                          targetScreenPoint: activeScreenPoint,
                          directionDx: screenDirection.dx,
                          directionDy: screenDirection.dy,
                          color: SphereAccessibleColors.timerComplementary,
                        ),
                      ),
                    ),
                  ),
                ),

              for (final item in projections)
                _buildTargetMarker(
                  item: item,
                  imageRect: imageRect,
                  isActive: item.target.id == match?.target.id,
                  targetReady: targetReady,
                  timerProgress: timerProgress,
                  timerLabel: timerLabel,
                  angleNeedsFix: rollNeedsFix,
                ),

              if (match != null)
                _buildGuidancePill(
                  icon: guideIcon,
                  message: guideMessage,
                  pillBorder: pillBorder,
                  targetReady: targetReady,
                  targetStabilizing: targetStabilizing,
                  rollNeedsFix: rollNeedsFix,
                  angleValidation: angleValidation,
                  headingDelta: headingDelta,
                  elevationDelta: elevationDelta,
                ),

              Positioned(
                bottom: 12,
                left: 12,
                right: 12,
                height: math.min(300.0, constraints.maxHeight * 0.42),
                child: SphereCoveragePanel(
                  guide: currentGuide,
                  activeTargetId: activeTarget?.id,
                  activeTargetAligned: targetAligned && !rollNeedsFix,
                ),
              ),
            ],
          ],
        );
      },
    );
  }

  String _directionPhrase(double? headingDelta, double? elevationDelta) {
    if (headingDelta == null || elevationDelta == null) {
      return 'Siga a seta até o próximo círculo laranja';
    }
    if (elevationDelta.abs() > headingDelta.abs() &&
        elevationDelta.abs() >= 18) {
      return elevationDelta > 0
          ? 'Incline para cima seguindo a seta'
          : 'Incline para baixo seguindo a seta';
    }
    return headingDelta >= 0
        ? 'Gire para a direita seguindo a seta'
        : 'Gire para a esquerda seguindo a seta';
  }

  /// Calcula a direção 2D na tela (dx direita, dy baixo) do centro da câmera
  /// até o [target] diretamente por quaternion, sem gimbal lock nos polos.
  Offset? _cameraSpaceDirectionToTarget({
    required SphereCaptureTarget target,
    required SphereOrientation orientation,
  }) {
    final norm = math.sqrt(
      orientation.w * orientation.w +
          orientation.x * orientation.x +
          orientation.y * orientation.y +
          orientation.z * orientation.z,
    );
    if (norm < 1e-8) return null;

    final headingRad = target.heading * math.pi / 180.0;
    final elevationRad = target.elevation * math.pi / 180.0;
    final dx = math.cos(elevationRad) * math.sin(headingRad);
    final dy = math.cos(elevationRad) * math.cos(headingRad);
    final dz = math.sin(elevationRad);

    final qw = orientation.w / norm;
    final qx = -orientation.x / norm;
    final qy = -orientation.y / norm;
    final qz = -orientation.z / norm;

    final tx = 2 * (qy * dz - qz * dy);
    final ty = 2 * (qz * dx - qx * dz);
    final tz = 2 * (qx * dy - qy * dx);

    final rx = dx + qw * tx + (qy * tz - qz * ty);
    final ry = dy + qw * ty + (qz * tx - qx * tz);

    if (rx.abs() < 1e-5 && ry.abs() < 1e-5) {
      // Alvo exatamente atrás da câmera: guia para a direita por padrão.
      return const Offset(1, 0);
    }
    return Offset(rx, -ry);
  }

  Widget _buildReticle({
    required Offset center,
    required Color color,
    required bool targetReady,
    required bool targetAligned,
    required SphereDeviceAngleValidation? angleValidation,
  }) {
    final showTiltBar =
        angleValidation != null &&
        !angleValidation.isExemptAtPole &&
        (angleValidation.hasInitialReference || !angleValidation.isValid);
    final tiltRadians = showTiltBar
        ? (angleValidation.deviationDegrees.clamp(-35.0, 35.0)) *
              math.pi /
              180.0
        : 0.0;
    final tiltBarColor = angleValidation != null && !angleValidation.isValid
        ? SphereAccessibleColors.angleWarnRose
        : SphereAccessibleColors.readyEmerald.withValues(alpha: 0.65);

    return Positioned(
      left: center.dx - 34,
      top: center.dy - 34,
      child: IgnorePointer(
        child: SizedBox(
          width: 68,
          height: 68,
          child: Stack(
            alignment: Alignment.center,
            children: [
              if (showTiltBar)
                Transform.rotate(
                  angle: tiltRadians,
                  child: Container(
                    width: 68,
                    height: 2.5,
                    decoration: BoxDecoration(
                      color: tiltBarColor,
                      borderRadius: BorderRadius.circular(2),
                    ),
                  ),
                ),
              AnimatedContainer(
                duration: const Duration(milliseconds: 140),
                curve: Curves.easeOut,
                width: 56,
                height: 56,
                decoration: BoxDecoration(
                  shape: BoxShape.circle,
                  border: Border.all(
                    color: color,
                    width: targetReady ? 3.4 : (targetAligned ? 2.8 : 2.2),
                  ),
                  boxShadow: [
                    if (targetReady || targetAligned)
                      BoxShadow(
                        color: color.withValues(alpha: 0.45),
                        blurRadius: 16,
                        spreadRadius: 1,
                      )
                    else
                      const BoxShadow(color: Colors.black54, blurRadius: 8),
                  ],
                ),
                alignment: Alignment.center,
                child: AnimatedContainer(
                  duration: const Duration(milliseconds: 140),
                  width: targetReady ? 10 : 6,
                  height: targetReady ? 10 : 6,
                  decoration: BoxDecoration(
                    shape: BoxShape.circle,
                    color: color,
                  ),
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildTargetMarker({
    required ({
      SphereCaptureTarget target,
      SphereTargetProjection projection,
    })
    item,
    required Rect imageRect,
    required bool isActive,
    required bool targetReady,
    required double timerProgress,
    required String timerLabel,
    required bool angleNeedsFix,
  }) {
    final centerX =
        imageRect.left + (item.projection.x + 1) * imageRect.width / 2;
    final centerY =
        imageRect.top + (item.projection.y + 1) * imageRect.height / 2;

    if (!isActive) {
      const diameter = 26.0;
      return Positioned(
        left: centerX - diameter / 2,
        top: centerY - diameter / 2,
        child: IgnorePointer(
          child: Semantics(
            label: 'Ponto de captura pendente',
            child: Container(
              key: Key('sphere_target_${item.target.id}'),
              width: diameter,
              height: diameter,
              decoration: BoxDecoration(
                shape: BoxShape.circle,
                color: SphereAccessibleColors.targetOrange.withValues(
                  alpha: 0.86,
                ),
                border: Border.all(
                  color: Colors.white.withValues(alpha: 0.9),
                  width: 1.6,
                ),
                boxShadow: [
                  BoxShadow(
                    color: SphereAccessibleColors.targetOrangeSoft.withValues(
                      alpha: 0.45,
                    ),
                    blurRadius: 8,
                  ),
                ],
              ),
            ),
          ),
        ),
      );
    }

    const ringDiameter = 56.0;
    const orangeDiameter = 40.0;
    const pillHeight = 24.0;
    const pillGap = 8.0;
    const widgetWidth = 76.0;
    const widgetHeight = pillHeight + pillGap + ringDiameter;

    final clampedLeft = (centerX - widgetWidth / 2)
        .clamp(4.0, math.max(4.0, imageRect.width - widgetWidth - 4.0))
        .toDouble();
    final rawTop = centerY - (pillHeight + pillGap + ringDiameter / 2);
    final clampedTop = rawTop
        .clamp(4.0, math.max(4.0, imageRect.height - widgetHeight - 4.0))
        .toDouble();

    final timerRingColor = targetReady
        ? SphereAccessibleColors.readyEmerald
        : angleNeedsFix
        ? SphereAccessibleColors.angleWarnRose
        : SphereAccessibleColors.timerComplementary;

    return Positioned(
      left: clampedLeft,
      top: clampedTop,
      width: widgetWidth,
      height: widgetHeight,
      child: IgnorePointer(
        child: Semantics(
          liveRegion: true,
          label: 'Alvo atual de captura, tempo restante $timerLabel',
          child: Column(
            mainAxisSize: MainAxisSize.min,
            children: [
              // Tempo numérico exibido acima do círculo laranja.
              Container(
                key: const Key('sphere_active_target_timer_text'),
                height: pillHeight,
                padding: const EdgeInsets.symmetric(horizontal: 8),
                decoration: BoxDecoration(
                  color: SphereAccessibleColors.hudSurface.withValues(
                    alpha: 0.92,
                  ),
                  borderRadius: BorderRadius.circular(12),
                  border: Border.all(color: timerRingColor, width: 1.4),
                  boxShadow: const [
                    BoxShadow(
                      color: Colors.black54,
                      blurRadius: 6,
                      offset: Offset(0, 2),
                    ),
                  ],
                ),
                alignment: Alignment.center,
                child: Text(
                  timerLabel,
                  style: TextStyle(
                    color: timerRingColor,
                    fontSize: 12.5,
                    fontWeight: FontWeight.w800,
                    fontFeatures: const [FontFeature.tabularFigures()],
                  ),
                ),
              ),
              const SizedBox(height: pillGap),
              // Círculo laranja com anel temporizador em cor complementar.
              SizedBox(
                width: ringDiameter,
                height: ringDiameter,
                child: Stack(
                  alignment: Alignment.center,
                  children: [
                    CustomPaint(
                      key: const Key('sphere_active_target_timer_ring'),
                      size: const ui.Size(ringDiameter, ringDiameter),
                      painter: _TargetTimerRingPainter(
                        progress: timerProgress,
                        ringColor: timerRingColor,
                        trackColor: timerRingColor.withValues(alpha: 0.28),
                      ),
                    ),
                    AnimatedContainer(
                      key: Key('sphere_target_${item.target.id}'),
                      duration: const Duration(milliseconds: 140),
                      width: orangeDiameter,
                      height: orangeDiameter,
                      decoration: BoxDecoration(
                        shape: BoxShape.circle,
                        color: targetReady
                            ? SphereAccessibleColors.readyEmerald
                            : SphereAccessibleColors.targetOrange,
                        border: Border.all(color: Colors.white, width: 2.2),
                        boxShadow: [
                          BoxShadow(
                            color: SphereAccessibleColors.targetOrange
                                .withValues(alpha: 0.5),
                            blurRadius: 12,
                          ),
                        ],
                      ),
                      alignment: Alignment.center,
                      child: targetReady
                          ? const Icon(
                              Icons.check_rounded,
                              size: 22,
                              color: SphereAccessibleColors.hudSurface,
                            )
                          : Container(
                              width: 10,
                              height: 10,
                              decoration: const BoxDecoration(
                                shape: BoxShape.circle,
                                color: Colors.white,
                              ),
                            ),
                    ),
                  ],
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildGuidancePill({
    required IconData icon,
    required String message,
    required Color pillBorder,
    required bool targetReady,
    required bool targetStabilizing,
    required bool rollNeedsFix,
    required SphereDeviceAngleValidation? angleValidation,
    required double? headingDelta,
    required double? elevationDelta,
  }) {
    final iconColor = targetReady
        ? SphereAccessibleColors.readyEmerald
        : rollNeedsFix
        ? SphereAccessibleColors.angleWarnRose
        : targetStabilizing
        ? SphereAccessibleColors.timerComplementary
        : SphereAccessibleColors.targetOrange;

    return Positioned(
      top: 14,
      left: 16,
      right: 16,
      child: IgnorePointer(
        child: Semantics(
          liveRegion: true,
          label: message,
          child: Column(
            mainAxisSize: MainAxisSize.min,
            children: [
              AnimatedContainer(
                duration: const Duration(milliseconds: 160),
                padding: const EdgeInsets.symmetric(
                  horizontal: 16,
                  vertical: 10,
                ),
                decoration: BoxDecoration(
                  color: SphereAccessibleColors.hudSurface.withValues(
                    alpha: 0.90,
                  ),
                  borderRadius: BorderRadius.circular(24),
                  border: Border.all(color: pillBorder, width: 1.5),
                  boxShadow: const [
                    BoxShadow(
                      color: Colors.black45,
                      blurRadius: 12,
                      offset: Offset(0, 4),
                    ),
                  ],
                ),
                child: Row(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    Icon(icon, size: 20, color: iconColor),
                    const SizedBox(width: 8),
                    Flexible(
                      child: Text(
                        message,
                        overflow: TextOverflow.ellipsis,
                        style: TextStyle(
                          color: targetReady
                              ? SphereAccessibleColors.readyEmerald
                              : Colors.white,
                          fontSize: 14,
                          fontWeight: FontWeight.w700,
                        ),
                      ),
                    ),
                  ],
                ),
              ),
              if (rollNeedsFix && angleValidation != null) ...[
                const SizedBox(height: 6),
                Container(
                  key: const Key('sphere_angle_deviation_badge'),
                  padding: const EdgeInsets.symmetric(
                    horizontal: 12,
                    vertical: 4,
                  ),
                  decoration: BoxDecoration(
                    color: SphereAccessibleColors.hudSurface.withValues(
                      alpha: 0.85,
                    ),
                    borderRadius: BorderRadius.circular(14),
                    border: Border.all(
                      color: SphereAccessibleColors.angleWarnRose.withValues(
                        alpha: 0.7,
                      ),
                    ),
                  ),
                  child: Text(
                    'Inclinação ${angleValidation.absoluteDeviationDegrees.round()}° '
                    '(margem ±${angleValidation.maxAllowedDeviationDegrees.round()}°)',
                    style: const TextStyle(
                      color: SphereAccessibleColors.angleWarnRose,
                      fontSize: 12,
                      fontWeight: FontWeight.w700,
                      fontFeatures: [FontFeature.tabularFigures()],
                    ),
                  ),
                ),
              ] else if (headingDelta != null && elevationDelta != null) ...[
                const SizedBox(height: 6),
                Container(
                  padding: const EdgeInsets.symmetric(
                    horizontal: 10,
                    vertical: 4,
                  ),
                  decoration: BoxDecoration(
                    color: Colors.black.withValues(alpha: 0.62),
                    borderRadius: BorderRadius.circular(14),
                  ),
                  child: Text(
                    '${headingDelta >= 0 ? '→' : '←'} '
                    '${headingDelta.abs().toStringAsFixed(0)}°   '
                    '${elevationDelta >= 0 ? '↑' : '↓'} '
                    '${elevationDelta.abs().toStringAsFixed(0)}°',
                    style: TextStyle(
                      color: Colors.white.withValues(alpha: 0.86),
                      fontSize: 12,
                      fontWeight: FontWeight.w600,
                      fontFeatures: const [FontFeature.tabularFigures()],
                    ),
                  ),
                ),
              ],
            ],
          ),
        ),
      ),
    );
  }
}

/// Pinta o anel de progresso do temporizador em cor complementar ao redor do
/// círculo laranja do alvo ativo.
class _TargetTimerRingPainter extends CustomPainter {
  const _TargetTimerRingPainter({
    required this.progress,
    required this.ringColor,
    required this.trackColor,
  });

  final double progress;
  final Color ringColor;
  final Color trackColor;

  @override
  void paint(Canvas canvas, ui.Size size) {
    final center = Offset(size.width / 2, size.height / 2);
    final radius = (math.min(size.width, size.height) - 5.0) / 2;

    final trackPaint = Paint()
      ..color = trackColor
      ..strokeWidth = 4.2
      ..style = PaintingStyle.stroke;
    canvas.drawCircle(center, radius, trackPaint);

    if (progress <= 0) return;

    final arcPaint = Paint()
      ..color = ringColor
      ..strokeWidth = 4.5
      ..strokeCap = StrokeCap.round
      ..style = PaintingStyle.stroke;
    canvas.drawArc(
      Rect.fromCircle(center: center, radius: radius),
      -math.pi / 2,
      2 * math.pi * progress.clamp(0.0, 1.0),
      false,
      arcPaint,
    );
  }

  @override
  bool shouldRepaint(covariant _TargetTimerRingPainter oldDelegate) =>
      oldDelegate.progress != progress ||
      oldDelegate.ringColor != ringColor ||
      oldDelegate.trackColor != trackColor;
}

/// Pinta a seta direcional em cor complementar guiando o usuário do 1º ao
/// último ponto (tanto em órbita ao redor da mira quanto apontando diretamente
/// para o círculo laranja visível na tela).
class _DirectionalArrowPainter extends CustomPainter {
  const _DirectionalArrowPainter({
    required this.center,
    required this.targetScreenPoint,
    required this.directionDx,
    required this.directionDy,
    required this.color,
  });

  final Offset center;
  final Offset? targetScreenPoint;
  final double directionDx;
  final double directionDy;
  final Color color;

  @override
  void paint(Canvas canvas, ui.Size size) {
    final Offset rawDir;
    if (targetScreenPoint != null) {
      rawDir = targetScreenPoint! - center;
    } else {
      rawDir = Offset(directionDx, directionDy);
    }

    final len = rawDir.distance;
    if (len < 1e-5) return;
    final unit = rawDir / len;
    final angle = math.atan2(unit.dy, unit.dx);

    if (targetScreenPoint != null) {
      // Seta conectando a borda externa da mira até o círculo laranja visível.
      const startOffset = 38.0;
      const endMargin = 36.0;
      if (len <= startOffset + endMargin + 10.0) return;
      final start = center + unit * startOffset;
      final tip = targetScreenPoint! - unit * endMargin;
      _drawShaftAndHead(canvas, start, tip, angle, headLength: 16.0);
    } else {
      // Seta orbital de alto contraste quando o próximo ponto está fora da tela.
      final orbitRadius = math.min(
        88.0,
        math.min(size.width, size.height) * 0.28,
      );
      final tail = center + unit * (orbitRadius - 24.0);
      final tip = center + unit * (orbitRadius + 10.0);
      _drawShaftAndHead(canvas, tail, tip, angle, headLength: 18.0);
    }
  }

  void _drawShaftAndHead(
    Canvas canvas,
    Offset start,
    Offset tip,
    double angle, {
    required double headLength,
  }) {
    final headBase = tip - Offset(math.cos(angle), math.sin(angle)) * (headLength * 0.72);

    // Sombra/contorno branco para legibilidade sobre cenas claras ou escuras.
    final haloPaint = Paint()
      ..color = Colors.black.withValues(alpha: 0.45)
      ..strokeWidth = 7.0
      ..strokeCap = StrokeCap.round
      ..style = PaintingStyle.stroke;
    canvas.drawLine(start, headBase, haloPaint);

    final shaftPaint = Paint()
      ..color = color
      ..strokeWidth = 4.0
      ..strokeCap = StrokeCap.round
      ..style = PaintingStyle.stroke;
    canvas.drawLine(start, headBase, shaftPaint);

    const wingSpread = 0.56;
    final leftWing = Offset(
      tip.dx - headLength * math.cos(angle - wingSpread),
      tip.dy - headLength * math.sin(angle - wingSpread),
    );
    final rightWing = Offset(
      tip.dx - headLength * math.cos(angle + wingSpread),
      tip.dy - headLength * math.sin(angle + wingSpread),
    );

    final arrowPath = Path()
      ..moveTo(tip.dx, tip.dy)
      ..lineTo(leftWing.dx, leftWing.dy)
      ..lineTo(headBase.dx, headBase.dy)
      ..lineTo(rightWing.dx, rightWing.dy)
      ..close();

    canvas.drawPath(
      arrowPath,
      Paint()
        ..color = color
        ..style = PaintingStyle.fill,
    );
    canvas.drawPath(
      arrowPath,
      Paint()
        ..color = Colors.white
        ..strokeWidth = 1.6
        ..strokeJoin = StrokeJoin.round
        ..style = PaintingStyle.stroke,
    );
  }

  @override
  bool shouldRepaint(covariant _DirectionalArrowPainter oldDelegate) =>
      oldDelegate.center != center ||
      oldDelegate.targetScreenPoint != targetScreenPoint ||
      oldDelegate.directionDx != directionDx ||
      oldDelegate.directionDy != directionDy ||
      oldDelegate.color != color;
}

class _PreStartHeroHint extends StatelessWidget {
  final SphereCaptureMode mode;

  const _PreStartHeroHint({required this.mode});

  @override
  Widget build(BuildContext context) {
    final isHorizontal = mode == SphereCaptureMode.horizontal;
    return Center(
      child: Padding(
        padding: const EdgeInsets.symmetric(horizontal: 32),
        child: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            Container(
              width: 84,
              height: 84,
              decoration: BoxDecoration(
                shape: BoxShape.circle,
                color: const Color(0xFF0E2530),
                border: Border.all(
                  color: SphereAccessibleColors.targetOrange.withValues(
                    alpha: 0.65,
                  ),
                  width: 2,
                ),
              ),
              child: Icon(
                isHorizontal
                    ? Icons.panorama_horizontal_rounded
                    : Icons.threesixty_rounded,
                size: 42,
                color: SphereAccessibleColors.targetOrange,
              ),
            ),
            const SizedBox(height: 20),
            Text(
              isHorizontal
                  ? 'Captura rápida horizontal'
                  : 'Captura esfera completa 360°',
              textAlign: TextAlign.center,
              style: const TextStyle(
                color: Colors.white,
                fontSize: 20,
                fontWeight: FontWeight.w700,
                letterSpacing: -0.2,
              ),
            ),
            const SizedBox(height: 8),
            Text(
              isHorizontal
                  ? 'Centralize cada círculo laranja, aguarde a contagem e siga a seta até o próximo ponto.'
                  : 'Mantenha o celular nivelado, centralize o círculo laranja durante a contagem e siga a seta para o próximo ponto.',
              textAlign: TextAlign.center,
              style: TextStyle(
                color: Colors.white.withValues(alpha: 0.76),
                fontSize: 14,
                height: 1.45,
              ),
            ),
          ],
        ),
      ),
    );
  }
}
