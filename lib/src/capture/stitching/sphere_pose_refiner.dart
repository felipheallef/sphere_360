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

/// Pairs that agree, and their matches as the bundle adjustment needs them.
class _Links {
  int evaluated = 0;
  int matches = 0;
  final edges = <_Edge>[];
  final observations = <SphereObservation>[];
}

/// Corrects sensor rotations by matching features between overlapping photos.
///
/// Phones measure tilt against gravity, so it is always right to a few degrees.
/// Heading comes from integrating the gyroscope and may drift by tens of
/// degrees in one turn. So the first pass matches features at the same
/// elevation over a wide range of headings and lets them vote for the drift;
/// the second one matches again, close to the solution of the first.
class SpherePoseRefiner {
  const SpherePoseRefiner();

  static const featureLongEdge = 1024;
  static const maxFeatures = 1500;
  static const gridBuckets = 8;

  static const _minInliers = 12;

  /// Drift builds up with each photo, so photos taken one after the other
  /// cannot be far apart. Seen on real phones: up to 5° per photo.
  static double _maxDriftDegrees(int photosBetween) =>
      math.min(45, 8 + 4.0 * photosBetween);

  static const _maxTiltDegrees = 5.0;
  static const _maxTiltCorrectionDegrees = 10.0;
  static const _maxDisagreementDegrees = 5.0;

  static const _minSharedSamples = 10;
  static const _maxPairsPerFrame = 5;

  SphereRefinement refine(
    List<SphereRefinerFrame> frames, {
    required String requestedMode,
  }) {
    final watch = Stopwatch()..start();
    final sensor = [for (final frame in frames) frame.rotation];
    var links = _Links();
    double? errorBefore;
    double? errorAfter;
    var corrections = List.filled(frames.length, .0);
    var tilts = List.filled(frames.length, .0);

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
          'pairs_evaluated': links.evaluated,
          'pairs_accepted': links.edges.length,
          'matches_total': links.matches,
          'inliers_total': links.observations.length,
          'mean_reprojection_error_before_px': errorBefore,
          'mean_reprojection_error_after_px': errorAfter,
          'max_rotation_correction_deg': corrections.fold<double>(0, math.max),
          'mean_rotation_correction_deg': corrections.isEmpty
              ? 0
              : corrections.reduce((a, b) => a + b) / corrections.length,
          'max_tilt_correction_deg': tilts.fold<double>(0, math.max),
          'focal_scale': focalScale,
          'processing_time_ms': watch.elapsedMilliseconds,
          'matching_strategy':
              'CPP17_FAST9_RBRIEF_GRAVITY_GUIDED_2PT_RANSAC_JOINT_FOCAL_BA',
          'frames': [
            for (var i = 0; i < frames.length; i++)
              {
                'index': i,
                'correction_degrees': corrections[i],
                'matches': _sum(links.edges, i, (edge) => edge.matches),
                'inliers': _sum(links.edges, i, (edge) => edge.inliers),
                'accepted': tilts[i] <= _maxTiltCorrectionDegrees,
              },
          ],
        },
      );
    }

    if (frames.length < 2) {
      return finish(fallbackReason: 'fewer_than_two_frames');
    }
    links = _link(
      frames,
      sensor,
      1,
      elevationDegrees: 4,
      azimuthDegrees: _maxDriftDegrees,
      ratio: .85,
    );
    if (links.evaluated == 0) {
      return finish(fallbackReason: 'no_geometric_overlap_pairs');
    }
    if (links.edges.isEmpty) return finish(fallbackReason: 'no_pair_accepted');
    var solution = _solve(sensor, links);

    final closer = _link(
      frames,
      solution.rotations,
      solution.focalScale,
      elevationDegrees: 3,
      azimuthDegrees: (_) => 3,
      ratio: .9,
    );
    if (closer.edges.length >= links.edges.length) {
      links = closer;
      solution = _solve(sensor, links);
    }

    final (:rotations, :focalScale) = solution;
    corrections = [
      for (var i = 0; i < frames.length; i++)
        _degrees(rotations[i].angleTo(sensor[i])),
    ];
    tilts = [
      for (var i = 0; i < frames.length; i++)
        _degrees(_up(rotations[i]).angleTo(_up(sensor[i]))),
    ];
    errorBefore = _meanError(frames, sensor, 1, links.observations);
    errorAfter = _meanError(frames, rotations, focalScale, links.observations);
    if (errorAfter > errorBefore * .995) {
      return finish(fallbackReason: 'reprojection_error_did_not_improve');
    }
    if (tilts.any((degrees) => degrees > _maxTiltCorrectionDegrees)) {
      return finish(fallbackReason: 'tilt_correction_exceeded_limit');
    }
    return finish(rotations: rotations, focalScale: focalScale);
  }

  /// Matches every overlapping pair, assuming the photos are near [rotations].
  static _Links _link(
    List<SphereRefinerFrame> frames,
    List<SphereRotation> rotations,
    double focalScale, {
    required double elevationDegrees,
    required double Function(int photosBetween) azimuthDegrees,
    required double ratio,
  }) {
    final links = _Links();
    final directions = [
      for (final (i, frame) in frames.indexed)
        [
          for (final ray in frame.rays)
            rotations[i].rotate(_scaled(ray, focalScale)),
        ],
    ];
    for (final (i, j) in overlappingPairs(frames, rotations)) {
      links.evaluated++;
      final window = azimuthDegrees(j - i);
      final matches = frames[i].features.match(
        frames[j].features,
        directions: directions[i],
        otherDirections: directions[j],
        maxElevationDegrees: elevationDegrees,
        maxAzimuthDegrees: window,
        ratio: ratio,
      );
      links.matches += matches.length;
      final agreeing = _sameTurn(matches, directions[i], directions[j]);
      if (agreeing.length < _minInliers) continue;
      // Random matches spread evenly over all headings.
      final byChance = matches.length * _turnToleranceDegrees / window;
      if (window > 4 * _turnToleranceDegrees &&
          agreeing.length < 2 * byChance) {
        continue;
      }

      final from = [for (final match in agreeing) frames[i].rays[match.$1]];
      final to = [for (final match in agreeing) frames[j].rays[match.$2]];
      final estimate = estimateRotation(
        [for (final ray in from) _scaled(ray, focalScale)],
        [for (final ray in to) _scaled(ray, focalScale)],
        thresholdDegrees: 1.5,
        minInliers: _minInliers,
        seed: i * 1009 + j,
      );
      if (estimate == null) continue;
      final tilt = estimate.rotation
          .rotate(_up(rotations[i]))
          .angleTo(_up(rotations[j]));
      if (_degrees(tilt) > _maxTiltDegrees) continue;
      links.edges.add((
        from: i,
        to: j,
        rotation: estimate.rotation,
        inliers: estimate.inliers.length,
        matches: matches.length,
      ));
      for (final k in estimate.inliers) {
        links.observations.add((
          from: i,
          to: j,
          fromRay: from[k],
          toRay: to[k],
        ));
      }
    }
    return links;
  }

  static const _turnToleranceDegrees = 2.5;

  /// Largest group of matches explained by one turn about the vertical.
  static List<(int, int)> _sameTurn(
    List<(int, int)> matches,
    List<SphereVector> from,
    List<SphereVector> to,
  ) {
    double heading(SphereVector v) => math.atan2(v.y, v.x);
    // Turn and horizontal radius; the heading is undefined near the zenith.
    final turns = [
      for (final (a, b) in matches)
        (
          _wrap(heading(from[a]) - heading(to[b])),
          math.max(.2, math.sqrt(1 - math.min(1, from[a].z * from[a].z))),
        ),
    ];
    const tolerance = _turnToleranceDegrees * math.pi / 180;
    var best = const <int>[];
    for (final (candidate, _) in turns) {
      final group = [
        for (final (k, (turn, radius)) in turns.indexed)
          if (_wrap(turn - candidate).abs() * radius <= tolerance) k,
      ];
      if (group.length > best.length) best = group;
    }
    return [for (final k in best) matches[k]];
  }

  /// Solves for all photos, then once more without the pairs that contradict
  /// the others: repeated textures can agree on a turn that is wrong.
  static ({List<SphereRotation> rotations, double focalScale}) _solve(
    List<SphereRotation> sensor,
    _Links links,
  ) {
    final solution = _solveAll(sensor, links);
    final wrong = {
      for (final edge in links.edges)
        if (_degrees(
              (solution.rotations[edge.to].conjugate *
                      solution.rotations[edge.from])
                  .angleTo(edge.rotation),
            ) >
            _maxDisagreementDegrees)
          (edge.from, edge.to),
    };
    if (wrong.isEmpty) return solution;
    links.edges.removeWhere((edge) => wrong.contains((edge.from, edge.to)));
    links.observations.removeWhere((o) => wrong.contains((o.from, o.to)));
    return _solveAll(sensor, links);
  }

  static ({List<SphereRotation> rotations, double focalScale}) _solveAll(
    List<SphereRotation> sensor,
    _Links links,
  ) {
    final initial = _chain(sensor, links.edges);
    return adjustBundle(
      // Same tilt as the sensor, but without its heading drift.
      original: [
        for (var i = 0; i < sensor.length; i++)
          _turn(_headingChange(sensor[i], initial[i])) * sensor[i],
      ],
      initial: initial,
      observations: links.observations,
    );
  }

  /// Pairs that share enough of the sphere, most overlap first.
  static List<(int, int)> overlappingPairs(
    List<SphereRefinerFrame> frames,
    List<SphereRotation> rotations,
  ) {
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
            if (frame.lens.sees(rotations[i].conjugate.rotate(direction))) i,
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

  /// Follows the strongest pairs from photo to photo. Photos without any pair
  /// get the heading drift of the ones taken just before and after them.
  static List<SphereRotation> _chain(
    List<SphereRotation> sensor,
    List<_Edge> edges,
  ) {
    final rotations = [...sensor];
    final group = [for (var i = 0; i < sensor.length; i++) i];
    final strongest = [...edges]
      ..sort((a, b) => b.inliers.compareTo(a.inliers));
    for (final edge in strongest) {
      final kept = group[edge.from];
      final moved = group[edge.to];
      if (kept == moved) continue;
      // Moves the whole group of `to`, which keeps its own pairs aligned.
      final target = rotations[edge.from] * edge.rotation.conjugate;
      final change = target * rotations[edge.to].conjugate;
      for (var i = 0; i < group.length; i++) {
        if (group[i] != moved) continue;
        group[i] = kept;
        rotations[i] = change * rotations[i];
      }
    }

    final sizes = <int, int>{};
    for (final id in group) {
      sizes[id] = (sizes[id] ?? 0) + 1;
    }
    final main = sizes.entries.reduce((a, b) => b.value > a.value ? b : a).key;
    final known = [
      for (var i = 0; i < group.length; i++)
        if (group[i] == main) (i, _headingChange(sensor[i], rotations[i])),
    ];
    double driftAt(int index) {
      final before = known.where((k) => k.$1 <= index).lastOrNull;
      final after = known.where((k) => k.$1 >= index).firstOrNull;
      if (before == null || after == null) return (before ?? after)!.$2;
      if (before.$1 == after.$1) return before.$2;
      final t = (index - before.$1) / (after.$1 - before.$1);
      return before.$2 + t * _wrap(after.$2 - before.$2);
    }

    for (final id in sizes.keys) {
      if (id == main) continue;
      final members = [
        for (var i = 0; i < group.length; i++)
          if (group[i] == id) i,
      ];
      var x = .0, y = .0;
      for (final i in members) {
        final missing = driftAt(i) - _headingChange(sensor[i], rotations[i]);
        x += math.cos(missing);
        y += math.sin(missing);
      }
      final turn = _turn(math.atan2(y, x));
      for (final i in members) {
        rotations[i] = turn * rotations[i];
      }
    }
    // The first photo was taken before any drift, so its heading is right.
    final north = _turn(-_headingChange(sensor[0], rotations[0]));
    return [for (final rotation in rotations) north * rotation];
  }

  static SphereRotation _turn(double radians) =>
      SphereRotation.axisAngle(const SphereVector(0, 0, 1), radians);

  static double _headingChange(SphereRotation from, SphereRotation to) {
    final change = to * from.conjugate;
    return _wrap(2 * math.atan2(change.z, change.w));
  }

  /// World up as seen by the camera.
  static SphereVector _up(SphereRotation rotation) =>
      rotation.conjugate.rotate(const SphereVector(0, 0, 1));

  static double _wrap(double radians) =>
      radians - 2 * math.pi * (radians / (2 * math.pi)).roundToDouble();

  static SphereVector _scaled(SphereVector ray, double focalScale) =>
      SphereVector(ray.x / focalScale, ray.y / focalScale, ray.z).normalized();

  static double _meanError(
    List<SphereRefinerFrame> frames,
    List<SphereRotation> rotations,
    double focalScale,
    List<SphereObservation> observations,
  ) {
    var sum = .0;
    for (final o in observations) {
      final relative = rotations[o.to].conjugate * rotations[o.from];
      final angle = relative
          .rotate(_scaled(o.fromRay, focalScale))
          .angleTo(_scaled(o.toRay, focalScale));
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
