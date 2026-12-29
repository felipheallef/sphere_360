import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:sphere_360/src/camera/models/sphere_camera_calibration.dart';
import 'package:sphere_360/src/camera/models/sphere_camera_intrinsics.dart';
import 'package:sphere_360/src/capture/alignment/sphere_photo_geometry.dart';
import 'package:sphere_360/src/capture/alignment/sphere_pose_refiner.dart';
import 'package:sphere_360/src/capture/alignment/sphere_rotation.dart';

import 'support/synthetic_session.dart';

const _deg = math.pi / 180;

void main() {
  test('solveRotation returns the rotation, not its inverse', () {
    final random = math.Random(1);
    for (final degrees in [1.0, 5.0, 20.0, 30.0, 45.0, 120.0]) {
      final truth = SphereRotation.axisAngle(
        const SphereVector(.2, 1, -.1),
        degrees * _deg,
      );
      for (final count in [3, 100]) {
        final from = _bearings(random, count);
        final solved = solveRotation(from, from.map(truth.rotate).toList());
        expect(solved.angleTo(truth) / _deg, lessThan(1e-4));
      }
    }
  });

  test('estimateRotation ignores 40% wrong matches', () {
    final random = math.Random(2);
    final truth = SphereRotation.axisAngle(
      const SphereVector(0, 1, 0),
      30 * _deg,
    );
    final from = _bearings(random, 100);
    final to = from.map(truth.rotate).toList();
    to.setRange(0, 40, _bearings(random, 40));

    final (rotation, inliers) = const SpherePoseRefiner().estimateRotation(
      from,
      to,
      seed: 1,
    )!;
    expect(rotation.angleTo(truth) / _deg, lessThan(.3));
    expect(inliers.length, greaterThanOrEqualTo(60));
  });

  test('refine reduces sensor errors and keeps frame 0 fixed', () {
    final random = math.Random(3);
    final truth = [for (var i = 0; i < 12; i++) headingRotation(i * 30)];
    final sensor = [
      for (final (i, q) in truth.indexed)
        i == 0
            ? q
            : q *
                  SphereRotation.axisAngle(
                    SphereVector(
                      random.nextDouble() - .5,
                      random.nextDouble() - .5,
                      random.nextDouble() - .5,
                    ),
                    1.5 * _deg,
                  ),
    ];
    final result = const SpherePoseRefiner().refine([
      for (final q in sensor) _frame(q),
    ], _WorldPoints(truth));

    expect(result.fallbackReason, isNull);
    expect(result.rotations.first.angleTo(truth.first), lessThan(1e-9));
    double error(List<SphereRotation> r) =>
        [for (var i = 1; i < 12; i++) r[i].angleTo(truth[i]) / _deg]
            .reduce((a, b) => a + b);
    expect(error(result.rotations), lessThan(error(sensor) * .6));
  });

  test('falls back to sensor rotations without image evidence', () {
    final frames = [_frame(headingRotation(0)), _frame(headingRotation(30))];
    final result = const SpherePoseRefiner().refine(frames, _NoMatches());
    expect(
      result.fallbackReason,
      'no_pair_passed_match_inlier_or_sensor_consistency',
    );
    expect(result.rotations[1].angleTo(frames[1].rotation), lessThan(1e-9));
  });

  test('intrinsics follow the EXIF rotation and the 16:9 crop', () {
    // 4000x3000 sensor, stored as a 1920x1080 landscape JPEG rotated by EXIF.
    final k = uprightIntrinsics(
      header: const SphereJpegHeader(width: 1920, height: 1080, orientation: 6),
      horizontalFov: 50,
      verticalFov: 70,
      calibration: const SphereCameraCalibration(
        cameraId: '0',
        activeArray: [0, 0, 4000, 3000],
        intrinsicCalibration: [3000, 3010, 2010, 1490, 0],
      ),
    );
    const scale = 1920 / 4000;
    expect(k.fx, closeTo(3010 * scale, 1e-6));
    expect(k.fy, closeTo(3000 * scale, 1e-6));
    expect(k.cx, closeTo((3000 - 1 - 1490 - 375) * scale, 1e-6));
    expect(k.cy, closeTo(2010 * scale, 1e-6));
  });
}

List<SphereVector> _bearings(math.Random random, int count) => [
  for (var i = 0; i < count; i++)
    SphereVector(
      random.nextDouble() - .5,
      random.nextDouble() * 1.4 - .7,
      -1,
    ).normalized(),
];

SphereAlignmentFrame _frame(SphereRotation rotation) => SphereAlignmentFrame(
  rotation: rotation,
  width: 480,
  height: 640,
  intrinsics: SphereCameraIntrinsics(
    fx: 240 / math.tan(syntheticHorizontalFov / 2 * _deg),
    fy: 320 / math.tan(syntheticVerticalFov / 2 * _deg),
    cx: 239.5,
    cy: 319.5,
  ),
);

/// Perfect matches of random world points seen by the true cameras.
class _WorldPoints implements SphereFeatureSource {
  _WorldPoints(List<SphereRotation> truth) {
    final random = math.Random(4);
    final points = [
      for (var i = 0; i < 3000; i++)
        SphereVector(
          random.nextDouble() * 2 - 1,
          random.nextDouble() * 2 - 1,
          random.nextDouble() * 2 - 1,
        ).normalized(),
    ];
    for (final rotation in truth) {
      final frame = _frame(rotation);
      final visible = [
        for (var i = 0; i < points.length; i++)
          if (frame.sees(points[i])) i,
      ];
      _ids.add(visible);
      _local.add([
        for (final i in visible) rotation.conjugate.rotate(points[i]),
      ]);
    }
  }

  final _ids = <List<int>>[];
  final _local = <List<SphereVector>>[];

  @override
  List<SphereVector> bearings(int frame) => _local[frame];

  @override
  List<(int, int)> match(int from, int to) => [
    for (final (i, id) in _ids[from].indexed)
      if (_ids[to].contains(id)) (i, _ids[to].indexOf(id)),
  ];
}

class _NoMatches implements SphereFeatureSource {
  @override
  List<SphereVector> bearings(int frame) => const [];

  @override
  List<(int, int)> match(int from, int to) => const [];
}
