import 'dart:math' as math;

import 'package:flutter/foundation.dart';
import 'package:flutter/rendering.dart';

import '../../../core/math/quaternion_math.dart';
import '../controllers/spatial_capture_controller.dart';

class SpatialHudPainter extends CustomPainter {
  SpatialHudPainter({
    required ValueListenable<SpatialCaptureHudState> stateListenable,
    this.reticleRadius = 28.0,
  }) : _stateListenable = stateListenable,
       super(repaint: stateListenable);

  final ValueListenable<SpatialCaptureHudState> _stateListenable;
  final double reticleRadius;

  @override
  void paint(Canvas canvas, Size size) {
    if (size.isEmpty) {
      return;
    }

    final state = _stateListenable.value;
    final orientation = state.orientation;
    final center = Offset(size.width * 0.5, size.height * 0.5);

    _drawReticle(canvas, center, state.evaluation);

    if (orientation == null) {
      return;
    }

    final tanHalfH = math.tan(
      (state.horizontalFovDeg.clamp(10.0, 170.0) * 0.5) *
          QuaternionMath.degToRad,
    );
    final tanHalfV = math.tan(
      (state.verticalFovDeg.clamp(10.0, 170.0) * 0.5) *
          QuaternionMath.degToRad,
    );

    final activeId = state.evaluation.targetNode?.id;
    Offset? activeScreenPoint;
    bool activeVisible = false;

    for (final node in state.grid.nodes) {
      final local = QuaternionMath.worldToCamera(orientation, node.unitVector);
      final isCaptured = state.grid.isCaptured(node.id);
      final isActive = node.id == activeId;

      if (local.z >= -1e-4) {
        if (isActive) {
          activeVisible = false;
        }
        continue;
      }

      final nx = (local.x / -local.z) / tanHalfH;
      final ny = -(local.y / -local.z) / tanHalfV;
      final screenX = (nx + 1.0) * 0.5 * size.width;
      final screenY = (ny + 1.0) * 0.5 * size.height;
      final point = Offset(screenX, screenY);

      final insideViewport =
          screenX >= -24 &&
          screenX <= size.width + 24 &&
          screenY >= -24 &&
          screenY <= size.height + 24;

      if (isActive) {
        activeScreenPoint = point;
        activeVisible = insideViewport;
      }

      if (!insideViewport) {
        continue;
      }

      _drawNode(
        canvas: canvas,
        point: point,
        isCaptured: isCaptured,
        isActive: isActive,
        status: state.evaluation.status,
      );
    }

    final target = state.evaluation.targetNode;
    if (target != null && !activeVisible) {
      final local = QuaternionMath.worldToCamera(
        orientation,
        target.unitVector,
      );
      _drawDirectionGuide(canvas, center, size, local.x, -local.y);
    } else if (activeScreenPoint != null &&
        (activeScreenPoint - center).distance > reticleRadius * 1.4) {
      final linePaint = Paint()
        ..color = const Color(0x887DE2D1)
        ..strokeWidth = 1.5
        ..style = PaintingStyle.stroke;
      canvas.drawLine(center, activeScreenPoint, linePaint);
    }
  }

  void _drawReticle(
    Canvas canvas,
    Offset center,
    AutoShutterEvaluation evaluation,
  ) {
    final Color color = switch (evaluation.status) {
      AutoShutterStatus.ready ||
      AutoShutterStatus.completed => const Color(0xFF34D399),
      AutoShutterStatus.stabilizing => const Color(0xFFFBBF24),
      AutoShutterStatus.unstable => const Color(0xFFFB7185),
      AutoShutterStatus.misaligned => const Color(0xE6FFFFFF),
    };

    final ringPaint = Paint()
      ..color = color
      ..strokeWidth = evaluation.status == AutoShutterStatus.ready ? 3.2 : 2.0
      ..style = PaintingStyle.stroke;

    canvas.drawCircle(center, reticleRadius, ringPaint);
    canvas.drawCircle(center, 3.5, Paint()..color = color);

    if (evaluation.status == AutoShutterStatus.stabilizing &&
        evaluation.stabilizationProgress > 0.0) {
      final arcPaint = Paint()
        ..color = const Color(0xFF34D399)
        ..strokeWidth = 3.5
        ..strokeCap = StrokeCap.round
        ..style = PaintingStyle.stroke;
      canvas.drawArc(
        Rect.fromCircle(center: center, radius: reticleRadius + 6.0),
        -math.pi / 2.0,
        2.0 * math.pi * evaluation.stabilizationProgress,
        false,
        arcPaint,
      );
    }
  }

  void _drawNode({
    required Canvas canvas,
    required Offset point,
    required bool isCaptured,
    required bool isActive,
    required AutoShutterStatus status,
  }) {
    if (isCaptured) {
      canvas.drawCircle(
        point,
        6.0,
        Paint()..color = const Color(0x9934D399),
      );
      return;
    }

    final radius = isActive ? 14.0 : 9.0;
    final fillColor = isActive
        ? (status == AutoShutterStatus.ready
              ? const Color(0xFF34D399)
              : const Color(0xFFFBBF24))
        : const Color(0xCC102430);

    canvas.drawCircle(point, radius, Paint()..color = fillColor);
    canvas.drawCircle(
      point,
      radius,
      Paint()
        ..color = isActive ? const Color(0xFFFFFFFF) : const Color(0x99FFFFFF)
        ..strokeWidth = isActive ? 2.2 : 1.2
        ..style = PaintingStyle.stroke,
    );
  }

  void _drawDirectionGuide(
    Canvas canvas,
    Offset center,
    Size size,
    double dx,
    double dy,
  ) {
    final len = math.sqrt(dx * dx + dy * dy);
    final ux = len < 1e-6 ? 1.0 : dx / len;
    final uy = len < 1e-6 ? 0.0 : dy / len;
    final orbitRadius = math.min(size.width, size.height) * 0.34;
    final tip = Offset(
      center.dx + ux * orbitRadius,
      center.dy + uy * orbitRadius,
    );

    final angle = math.atan2(uy, ux);
    const wingLen = 13.0;
    const wingSpread = 0.55;
    final p1 = Offset(
      tip.dx - wingLen * math.cos(angle - wingSpread),
      tip.dy - wingLen * math.sin(angle - wingSpread),
    );
    final p2 = Offset(
      tip.dx - wingLen * math.cos(angle + wingSpread),
      tip.dy - wingLen * math.sin(angle + wingSpread),
    );

    final path = Path()
      ..moveTo(tip.dx, tip.dy)
      ..lineTo(p1.dx, p1.dy)
      ..lineTo(p2.dx, p2.dy)
      ..close();

    canvas.drawPath(path, Paint()..color = const Color(0xFFFBBF24));
  }

  @override
  bool shouldRepaint(covariant SpatialHudPainter oldDelegate) {
    return oldDelegate._stateListenable != _stateListenable ||
        oldDelegate.reticleRadius != reticleRadius;
  }
}
