import 'package:flutter/material.dart';

import '../../guidance/sphere_capture_guide.dart';
import 'sphere_capture_overlay.dart';

/// Painel acessível de progresso dos pontos da esfera (sem sequência numérica):
/// círculos laranja para pontos pendentes, anel azul-ciano complementar no
/// ponto ativo e check esmeralda nos pontos já capturados.
class SphereCoveragePanel extends StatelessWidget {
  final SphereCaptureGuide guide;
  final String? activeTargetId;
  final bool activeTargetAligned;

  const SphereCoveragePanel({
    super.key,
    required this.guide,
    required this.activeTargetId,
    required this.activeTargetAligned,
  });

  @override
  Widget build(BuildContext context) {
    final elevations =
        guide.targets.map((target) => target.elevation).toSet().toList()
          ..sort((a, b) => b.compareTo(a));

    return Container(
      padding: const EdgeInsets.all(12),
      decoration: BoxDecoration(
        color: Colors.black.withValues(alpha: 0.78),
        borderRadius: BorderRadius.circular(16),
      ),
      child: Column(
        children: [
          Row(
            mainAxisAlignment: MainAxisAlignment.spaceBetween,
            children: [
              const Text(
                'Progresso da captura',
                style: TextStyle(
                  color: Colors.white,
                  fontWeight: FontWeight.bold,
                ),
              ),
              Text(
                '${guide.capturedCount}/${guide.totalCount}',
                style: const TextStyle(
                  color: Colors.white70,
                  fontFeatures: [FontFeature.tabularFigures()],
                ),
              ),
            ],
          ),

          const SizedBox(height: 8),

          LinearProgressIndicator(
            value: guide.progress,
            minHeight: 5,
            borderRadius: BorderRadius.circular(8),
            backgroundColor: Colors.white24,
            color: SphereAccessibleColors.timerComplementary,
          ),

          const SizedBox(height: 8),
          Row(
            children: [
              Container(
                width: 12,
                height: 12,
                decoration: BoxDecoration(
                  color: activeTargetAligned
                      ? SphereAccessibleColors.readyEmerald
                      : SphereAccessibleColors.targetOrange,
                  shape: BoxShape.circle,
                  border: Border.all(
                    color: SphereAccessibleColors.timerComplementary,
                    width: 1.5,
                  ),
                ),
              ),
              const SizedBox(width: 6),
              Text(
                activeTargetAligned
                    ? 'Ponto atual alinhado'
                    : 'Próximo ponto',
                style: const TextStyle(color: Colors.white70, fontSize: 11.5),
              ),
              const SizedBox(width: 12),
              const Icon(
                Icons.check_circle_rounded,
                size: 13,
                color: SphereAccessibleColors.readyEmerald,
              ),
              const SizedBox(width: 4),
              const Text(
                'Capturado',
                style: TextStyle(color: Colors.white70, fontSize: 11.5),
              ),
            ],
          ),

          const SizedBox(height: 8),

          Expanded(
            child: ListView.builder(
              padding: EdgeInsets.zero,
              itemCount: elevations.length,
              itemBuilder: (context, index) {
                final elevation = elevations[index];

                return _buildRing(
                  '${elevation.toStringAsFixed(0)}°',
                  elevation,
                );
              },
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildRing(String label, double elevation) {
    final targets = guide.targets
        .where((target) => target.elevation == elevation)
        .toList();

    return Padding(
      padding: const EdgeInsets.symmetric(vertical: 4),
      child: Row(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          SizedBox(
            width: 45,
            child: Text(
              label,
              style: const TextStyle(color: Colors.white70, fontSize: 11),
            ),
          ),

          Expanded(
            child: Wrap(
              spacing: 6,
              runSpacing: 6,
              children: [
                for (final target in targets) _buildTargetMarker(target),
              ],
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildTargetMarker(SphereCaptureTarget target) {
    final captured = guide.isCaptured(target.id);
    final active = target.id == activeTargetId;

    return Semantics(
      label: captured
          ? 'Ponto capturado'
          : active
          ? 'Ponto atual de captura'
          : 'Ponto pendente',
      child: Container(
        key: Key('sphere_coverage_dot_${target.id}'),
        width: 24,
        height: 24,
        alignment: Alignment.center,
        decoration: BoxDecoration(
          shape: BoxShape.circle,
          color: captured
              ? SphereAccessibleColors.readyEmerald.withValues(alpha: 0.25)
              : active
              ? SphereAccessibleColors.targetOrange
              : SphereAccessibleColors.targetOrange.withValues(alpha: 0.28),
          border: Border.all(
            color: captured
                ? SphereAccessibleColors.readyEmerald
                : active
                ? SphereAccessibleColors.timerComplementary
                : SphereAccessibleColors.targetOrange.withValues(alpha: 0.85),
            width: active ? 2.2 : 1.3,
          ),
        ),
        child: captured
            ? const Icon(
                Icons.check_rounded,
                size: 14,
                color: SphereAccessibleColors.readyEmerald,
              )
            : active
            ? Container(
                width: 7,
                height: 7,
                decoration: const BoxDecoration(
                  shape: BoxShape.circle,
                  color: Colors.white,
                ),
              )
            : null,
      ),
    );
  }
}
