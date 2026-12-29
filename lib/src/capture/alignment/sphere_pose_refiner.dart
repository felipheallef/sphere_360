import 'dart:math' as math;

import '../../camera/models/sphere_camera_intrinsics.dart';
import 'sphere_rotation.dart';

/// Defaults match `SpherePoseRefiner.Config` on Android.
class SphereAlignmentConfig {
  const SphereAlignmentConfig({
    this.featureLongEdge = 512,
    this.maxFeatures = 1500,
    this.ratioTest = .80,
    this.minMatches = 16,
    this.minInliers = 12,
    this.ransacIterations = 240,
    this.ransacThresholdDegrees = 2,
    this.maxSensorDeviationDegrees = 6,
    this.maxCorrectionDegrees = 5,
    this.minPairCoverageSamples = 10,
    this.maxEdgesPerFrame = 5,
    this.iterations = 8,
    this.sensorRegularization = .08,
  });

  final int featureLongEdge;
  final int maxFeatures;
  final double ratioTest;
  final int minMatches;
  final int minInliers;
  final int ransacIterations;
  final double ransacThresholdDegrees;
  final double maxSensorDeviationDegrees;
  final double maxCorrectionDegrees;
  final int minPairCoverageSamples;
  final int maxEdgesPerFrame;
  final int iterations;
  final double sensorRegularization;
}

/// One upright photo. [intrinsics] are in pixels of a [width] x [height] image.
class SphereAlignmentFrame {
  const SphereAlignmentFrame({
    required this.rotation,
    required this.intrinsics,
    required this.width,
    required this.height,
  });

  final SphereRotation rotation;
  final SphereCameraIntrinsics intrinsics;
  final int width;
  final int height;

  /// Unit camera-space direction seen by a pixel (optical axis on -Z).
  SphereVector bearing(double u, double v) => SphereVector(
    (u - intrinsics.cx) / intrinsics.fx,
    -(v - intrinsics.cy) / intrinsics.fy,
    -1,
  ).normalized();

  bool sees(SphereVector world) {
    final local = rotation.conjugate.rotate(world);
    if (-local.z <= 1e-6) return false;
    final u = intrinsics.cx + intrinsics.fx * local.x / -local.z;
    final v = intrinsics.cy - intrinsics.fy * local.y / -local.z;
    return u >= 0 && u <= width - 1 && v >= 0 && v <= height - 1;
  }
}

/// Supplies image evidence, so the geometry can be tested without OpenCV.
abstract interface class SphereFeatureSource {
  /// Bearings of the features detected in a frame.
  List<SphereVector> bearings(int frame);

  /// Pairs of indices into the bearings of [from] and [to].
  List<(int, int)> match(int from, int to);
}

class SphereRelativeRotation {
  const SphereRelativeRotation({
    required this.from,
    required this.to,
    required this.rotation,
    required this.inliers,
  });

  final int from;
  final int to;

  /// Maps camera vectors of [from] to camera vectors of [to].
  final SphereRotation rotation;
  final int inliers;
}

class SphereRefinement {
  const SphereRefinement({
    required this.rotations,
    this.fallbackReason,
    this.pairsEvaluated = 0,
    this.pairsAccepted = 0,
    this.matches = 0,
    this.inliers = 0,
    this.errorBeforeDegrees,
    this.errorAfterDegrees,
  });

  /// Refined rotations, or the untouched sensor rotations on fallback.
  final List<SphereRotation> rotations;
  final String? fallbackReason;
  final int pairsEvaluated;
  final int pairsAccepted;
  final int matches;
  final int inliers;
  final double? errorBeforeDegrees;
  final double? errorAfterDegrees;

  bool get applied => fallbackReason == null;
}

const _degrees = 180 / math.pi;

/// Dart port of the Android `SpherePoseRefiner`: corrects sensor rotations
/// using features matched between overlapping photos.
class SpherePoseRefiner {
  const SpherePoseRefiner([this.config = const SphereAlignmentConfig()]);

  final SphereAlignmentConfig config;

  SphereRefinement refine(
    List<SphereAlignmentFrame> frames,
    SphereFeatureSource features,
  ) {
    final original = [for (final f in frames) f.rotation.normalized()];
    if (frames.length < 2) {
      return SphereRefinement(
        rotations: original,
        fallbackReason: 'fewer_than_two_frames',
      );
    }
    final candidates = overlappingPairs(frames);
    final edges = <SphereRelativeRotation>[];
    final observations = <(int, int, SphereVector, SphereVector)>[];
    var matchCount = 0;

    SphereRefinement fallback(String reason, {double? before, double? after}) =>
        SphereRefinement(
          rotations: original,
          fallbackReason: reason,
          pairsEvaluated: candidates.length,
          pairsAccepted: edges.length,
          matches: matchCount,
          inliers: observations.length,
          errorBeforeDegrees: before,
          errorAfterDegrees: after,
        );

    if (candidates.isEmpty) return fallback('no_geometric_overlap_pairs');

    for (final (i, j) in candidates) {
      final matches = features.match(i, j);
      matchCount += matches.length;
      if (matches.length < config.minMatches) continue;
      final from = [for (final m in matches) features.bearings(i)[m.$1]];
      final to = [for (final m in matches) features.bearings(j)[m.$2]];
      final estimate = estimateRotation(from, to, seed: i * 1009 + j);
      if (estimate == null) continue;
      final (rotation, inliers) = estimate;
      final sensor = original[j].conjugate * original[i];
      if (rotation.angleTo(sensor) * _degrees >
          config.maxSensorDeviationDegrees) {
        continue;
      }
      edges.add(
        SphereRelativeRotation(
          from: i,
          to: j,
          rotation: rotation,
          inliers: inliers.length,
        ),
      );
      for (final k in inliers) {
        observations.add((i, j, from[k], to[k]));
      }
    }
    if (edges.isEmpty) {
      return fallback('no_pair_passed_match_inlier_or_sensor_consistency');
    }

    final refined = optimize(original, edges);
    final before = _meanError(original, observations);
    final after = _meanError(refined, observations);
    if (after > before * .995) {
      return fallback(
        'global_reprojection_error_did_not_improve',
        before: before,
        after: after,
      );
    }
    for (var i = 0; i < refined.length; i++) {
      if (refined[i].angleTo(original[i]) * _degrees >
          config.maxCorrectionDegrees) {
        return fallback(
          'rotation_correction_exceeded_configured_limit',
          before: before,
          after: after,
        );
      }
    }
    return SphereRefinement(
      rotations: refined,
      pairsEvaluated: candidates.length,
      pairsAccepted: edges.length,
      matches: matchCount,
      inliers: observations.length,
      errorBeforeDegrees: before,
      errorAfterDegrees: after,
    );
  }

  /// Overlap is measured with projected sphere samples, not center angles.
  List<(int, int)> overlappingPairs(List<SphereAlignmentFrame> frames) {
    final n = frames.length;
    final counts = [for (var i = 0; i < n; i++) List.filled(n, 0)];
    for (var y = 0; y < 36; y++) {
      final lat = math.pi / 2 - math.pi * (y + .5) / 36;
      for (var x = 0; x < 72; x++) {
        final lon = 2 * math.pi * (x + .5) / 72 - math.pi;
        final direction = SphereVector(
          math.cos(lat) * math.cos(lon),
          math.cos(lat) * math.sin(lon),
          math.sin(lat),
        );
        final visible = [
          for (var i = 0; i < n; i++)
            if (frames[i].sees(direction)) i,
        ];
        for (var a = 0; a < visible.length; a++) {
          for (var b = a + 1; b < visible.length; b++) {
            counts[visible[a]][visible[b]]++;
          }
        }
      }
    }
    final pairs = <(int, int)>[];
    for (var i = 0; i < n; i++) {
      final neighbours = [
        for (var j = i + 1; j < n; j++)
          if (counts[i][j] >= config.minPairCoverageSamples) j,
      ]..sort((a, b) => counts[i][b].compareTo(counts[i][a]));
      for (final j in neighbours.take(config.maxEdgesPerFrame)) {
        pairs.add((i, j));
      }
    }
    return pairs;
  }

  /// RANSAC over three-match samples, then a least-squares fit on the inliers.
  (SphereRotation, List<int>)? estimateRotation(
    List<SphereVector> from,
    List<SphereVector> to, {
    required int seed,
  }) {
    if (from.length < 3) return null;
    final random = math.Random(seed);
    final minCosine = math.cos(config.ransacThresholdDegrees / _degrees);
    List<int> inliersOf(SphereRotation rotation) => [
      for (var i = 0; i < from.length; i++)
        if (rotation.rotate(from[i]).dot(to[i]) >= minCosine) i,
    ];

    var best = const <int>[];
    for (var n = 0; n < config.ransacIterations; n++) {
      final sample = {for (var k = 0; k < 3; k++) random.nextInt(from.length)};
      if (sample.length < 3) continue;
      final inliers = inliersOf(
        solveRotation(
          [for (final i in sample) from[i]],
          [for (final i in sample) to[i]],
        ),
      );
      if (inliers.length > best.length) best = inliers;
    }
    if (best.length < config.minInliers) return null;
    final rotation = solveRotation(
      [for (final i in best) from[i]],
      [for (final i in best) to[i]],
    );
    return (rotation, best);
  }

  /// Gauss-Seidel over the pair graph. Frame 0 anchors the heading and every
  /// other frame is pulled back slightly toward its sensor rotation.
  List<SphereRotation> optimize(
    List<SphereRotation> original,
    List<SphereRelativeRotation> edges,
  ) {
    final q = [...original];
    for (var n = 0; n < config.iterations; n++) {
      for (final edge in edges) {
        final alpha = (edge.inliers / (edge.inliers + 12)).clamp(.15, .75);
        if (edge.to != 0) {
          final target = q[edge.from] * edge.rotation.conjugate;
          q[edge.to] = q[edge.to].slerp(target, alpha);
        }
        if (edge.from != 0) {
          final target = q[edge.to] * edge.rotation;
          q[edge.from] = q[edge.from].slerp(target, alpha);
        }
      }
      for (var i = 1; i < q.length; i++) {
        q[i] = q[i].slerp(original[i], config.sensorRegularization);
      }
    }
    return q;
  }

  double _meanError(
    List<SphereRotation> rotations,
    List<(int, int, SphereVector, SphereVector)> observations,
  ) {
    var sum = .0;
    for (final (from, to, a, b) in observations) {
      final predicted = (rotations[to].conjugate * rotations[from]).rotate(a);
      sum += math.acos(predicted.dot(b).clamp(-1.0, 1.0));
    }
    return sum / observations.length * _degrees;
  }
}
