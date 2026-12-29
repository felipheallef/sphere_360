import 'dart:math' as math;

import 'sphere_core.dart';
import 'sphere_lens.dart';
import 'sphere_rotation.dart';

/// A photo as seen by the refiner; [rays] are feature directions in camera
/// space, in the same order as [features].
class SphereRefinerFrame {
  SphereRefinerFrame({
    required this.rotation,
    required this.lens,
    required this.features,
  }) : rays = [
         for (var i = 0; i < features.count; i++)
           _ray(lens, features.positions[i * 2], features.positions[i * 2 + 1]),
       ];

  final SphereRotation rotation;
  final SphereLens lens;
  final SphereFeatures features;
  final List<SphereVector> rays;

  static SphereVector _ray(SphereLens lens, double u, double v) {
    final p = undistort(lens, (u - lens.cx) / lens.fx, (v - lens.cy) / lens.fy);
    return SphereVector(p.x, -p.y, -1).normalized();
  }
}

/// Outcome of the refinement. Unless [succeeded], [rotations] are the sensor
/// rotations and [focalScale] is 1.
class SphereRefinement {
  const SphereRefinement({
    required this.rotations,
    required this.report,
    this.focalScale = 1,
    this.succeeded = false,
  });

  final List<SphereRotation> rotations;
  final double focalScale;
  final bool succeeded;

  /// `pose_refinement` section of `composition_report.json`.
  final Map<String, Object?> report;
}

typedef _Edge = ({
  int from,
  int to,
  SphereRotation rotation,
  int inliers,
  int matches,
});

/// Corrects sensor rotations by matching features between overlapping photos.
class SpherePoseRefiner {
  const SpherePoseRefiner();

  static const featureLongEdge = 1024;
  static const maxFeatures = 1500;
  static const gridBuckets = 8;

  static const _matchRatio = .8;
  static const _minMatches = 16;
  static const _minInliers = 12;
  static const _ransacThresholdDegrees = 2.0;

  /// Limit for one pair. Gyroscope drift accumulates around the sphere, so a
  /// whole correction may be larger.
  static const _maxPairDeviationDegrees = 18.0;
  static const _maxCorrectionDegrees = 30.0;

  static const _minSharedSamples = 10;
  static const _maxPairsPerFrame = 5;

  SphereRefinement refine(
    List<SphereRefinerFrame> frames, {
    required String requestedMode,
  }) {
    final watch = Stopwatch()..start();
    final sensor = [for (final frame in frames) frame.rotation];
    final pairs = overlappingPairs(frames);
    final edges = <_Edge>[];
    final observations = <SphereObservation>[];
    var matchesTotal = 0;
    double? errorBefore;
    double? errorAfter;
    var corrections = List.filled(frames.length, .0);

    SphereRefinement finish({
      String? fallbackReason,
      List<SphereRotation>? rotations,
      double focalScale = 1,
    }) {
      final succeeded = fallbackReason == null;
      return SphereRefinement(
        rotations: succeeded ? rotations! : sensor,
        focalScale: succeeded ? focalScale : 1,
        succeeded: succeeded,
        report: {
          'requested_mode': requestedMode,
          'executed_mode': succeeded ? requestedMode : 'DISABLED',
          'status': succeeded ? 'SUCCESS' : 'FALLBACK',
          'fallback_reason': fallbackReason,
          'frames_total': frames.length,
          'pairs_evaluated': pairs.length,
          'pairs_accepted': edges.length,
          'matches_total': matchesTotal,
          'inliers_total': observations.length,
          'mean_reprojection_error_before_px': errorBefore,
          'mean_reprojection_error_after_px': errorAfter,
          'max_rotation_correction_deg': corrections.fold<double>(0, math.max),
          'mean_rotation_correction_deg': corrections.isEmpty
              ? 0
              : corrections.reduce((a, b) => a + b) / corrections.length,
          'focal_scale': focalScale,
          'processing_time_ms': watch.elapsedMilliseconds,
          'matching_strategy':
              'CPP17_FAST9_RBRIEF_GRID_2PT_RANSAC_JOINT_FOCAL_BA',
          'frames': [
            for (var i = 0; i < frames.length; i++)
              {
                'index': i,
                'correction_degrees': corrections[i],
                'matches': _sum(edges, i, (edge) => edge.matches),
                'inliers': _sum(edges, i, (edge) => edge.inliers),
                'accepted': corrections[i] <= _maxCorrectionDegrees,
              },
          ],
        },
      );
    }

    if (frames.length < 2) {
      return finish(fallbackReason: 'fewer_than_two_frames');
    }
    if (pairs.isEmpty) {
      return finish(fallbackReason: 'no_geometric_overlap_pairs');
    }

    for (final (i, j) in pairs) {
      final first = frames[i];
      final second = frames[j];
      final matches = first.features.match(second.features, ratio: _matchRatio);
      matchesTotal += matches.length;
      if (matches.length < _minMatches) continue;
      final from = [for (final match in matches) first.rays[match.$1]];
      final to = [for (final match in matches) second.rays[match.$2]];
      final estimate = estimateRotation(
        from,
        to,
        thresholdDegrees: _ransacThresholdDegrees,
        minInliers: _minInliers,
        seed: i * 1009 + j,
      );
      if (estimate == null) continue;
      final inliers = estimate.inliers;
      // Probability that a pair really overlaps (Brown & Lowe, IJCV 2007).
      if (inliers.length <= 5.9 + .22 * matches.length) continue;
      final deviation = estimate.rotation.angleTo(
        sensor[j].conjugate * sensor[i],
      );
      if (_degrees(deviation) > _maxPairDeviationDegrees) continue;
      edges.add((
        from: i,
        to: j,
        rotation: estimate.rotation,
        inliers: inliers.length,
        matches: matches.length,
      ));
      for (final k in inliers) {
        observations.add((from: i, to: j, fromRay: from[k], toRay: to[k]));
      }
    }
    if (edges.isEmpty) return finish(fallbackReason: 'no_pair_accepted');

    final (:rotations, :focalScale) = adjustBundle(
      original: sensor,
      initial: _propagate(sensor, edges),
      observations: observations,
    );
    corrections = [
      for (var i = 0; i < frames.length; i++)
        _degrees(rotations[i].angleTo(sensor[i])),
    ];
    errorBefore = _meanError(frames, sensor, 1, observations);
    errorAfter = _meanError(frames, rotations, focalScale, observations);
    if (errorAfter > errorBefore * .995) {
      return finish(fallbackReason: 'reprojection_error_did_not_improve');
    }
    if (corrections.any((degrees) => degrees > _maxCorrectionDegrees)) {
      return finish(fallbackReason: 'rotation_correction_exceeded_limit');
    }
    return finish(rotations: rotations, focalScale: focalScale);
  }

  /// Pairs that share enough of the sphere according to the sensor.
  static List<(int, int)> overlappingPairs(List<SphereRefinerFrame> frames) {
    const columns = 72;
    const rows = 36;
    final shared = [for (final _ in frames) List.filled(frames.length, 0)];
    for (var y = 0; y < rows; y++) {
      final latitude = math.pi / 2 - math.pi * (y + .5) / rows;
      for (var x = 0; x < columns; x++) {
        final longitude = 2 * math.pi * (x + .5) / columns - math.pi;
        final direction = SphereVector(
          math.cos(latitude) * math.cos(longitude),
          math.cos(latitude) * math.sin(longitude),
          math.sin(latitude),
        );
        final visible = [
          for (final (i, frame) in frames.indexed)
            if (frame.lens.sees(frame.rotation.conjugate.rotate(direction))) i,
        ];
        for (var a = 0; a < visible.length; a++) {
          for (var b = a + 1; b < visible.length; b++) {
            shared[visible[a]][visible[b]]++;
          }
        }
      }
    }
    return [
      for (var i = 0; i < frames.length; i++)
        for (final j
            in ([
              for (var j = i + 1; j < frames.length; j++)
                if (shared[i][j] >= _minSharedSamples) j,
            ]..sort((a, b) => shared[i][b].compareTo(shared[i][a]))).take(
              _maxPairsPerFrame,
            ))
          (i, j),
    ];
  }

  /// Spreads pair rotations over the graph as a starting point for the bundle
  /// adjustment. The first frame of each connected group keeps its rotation.
  static List<SphereRotation> _propagate(
    List<SphereRotation> sensor,
    List<_Edge> edges,
  ) {
    final group = [for (var i = 0; i < sensor.length; i++) i];
    for (final edge in edges) {
      final a = group[edge.from];
      final b = group[edge.to];
      for (var i = 0; i < group.length; i++) {
        if (group[i] == a || group[i] == b) group[i] = math.min(a, b);
      }
    }
    bool isAnchor(int frame) => group[frame] == frame;

    final rotations = [...sensor];
    for (var iteration = 0; iteration < 24; iteration++) {
      for (final edge in edges) {
        final weight = (edge.inliers / (edge.inliers + 12)).clamp(.15, .75);
        if (!isAnchor(edge.to)) {
          rotations[edge.to] = rotations[edge.to].slerp(
            rotations[edge.from] * edge.rotation.conjugate,
            weight,
          );
        }
        if (!isAnchor(edge.from)) {
          rotations[edge.from] = rotations[edge.from].slerp(
            rotations[edge.to] * edge.rotation,
            weight,
          );
        }
      }
      for (var i = 0; i < rotations.length; i++) {
        if (!isAnchor(i)) rotations[i] = rotations[i].slerp(sensor[i], .01);
      }
    }
    return rotations;
  }

  static double _meanError(
    List<SphereRefinerFrame> frames,
    List<SphereRotation> rotations,
    double focalScale,
    List<SphereObservation> observations,
  ) {
    SphereVector scaled(SphereVector ray) => SphereVector(
      ray.x / focalScale,
      ray.y / focalScale,
      ray.z,
    ).normalized();

    var sum = .0;
    for (final o in observations) {
      final relative = rotations[o.to].conjugate * rotations[o.from];
      final angle = relative.rotate(scaled(o.fromRay)).angleTo(scaled(o.toRay));
      final a = frames[o.from].lens;
      final b = frames[o.to].lens;
      sum += angle * (a.fx + a.fy + b.fx + b.fy) / 4;
    }
    return sum / observations.length;
  }

  static int _sum(List<_Edge> edges, int frame, int Function(_Edge) value) =>
      edges
          .where((edge) => edge.from == frame || edge.to == frame)
          .fold(0, (sum, edge) => sum + value(edge));

  static double _degrees(double radians) => radians * 180 / math.pi;
}
