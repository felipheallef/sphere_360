import 'dart:math' as math;

import 'package:dartcv4/dartcv.dart' as cv;

import '../../camera/models/sphere_camera_intrinsics.dart';
import 'sphere_photo_geometry.dart';
import 'sphere_pose_refiner.dart';
import 'sphere_rotation.dart';

/// ORB features and Hamming matching through OpenCV. Call [dispose] when done:
/// descriptors live in native memory.
class SphereOpenCvFeatures implements SphereFeatureSource {
  SphereOpenCvFeatures(this.config)
    : _orb = cv.ORB.create(nFeatures: config.maxFeatures),
      _matcher = cv.BFMatcher.create(type: cv.NORM_HAMMING);

  final SphereAlignmentConfig config;
  final cv.ORB _orb;
  final cv.BFMatcher _matcher;
  final _bearings = <List<SphereVector>>[];
  final _descriptors = <cv.Mat>[];

  @override
  List<SphereVector> bearings(int frame) => _bearings[frame];

  /// Detects features in the next frame. [intrinsics] refer to the full-size
  /// upright photo described by [header].
  void addPhoto(
    String path,
    SphereJpegHeader header,
    SphereCameraIntrinsics intrinsics,
  ) {
    final longEdge = math.max(header.width, header.height);
    // imread applies the EXIF rotation; the reduced modes decode directly at
    // 1/2, 1/4 or 1/8 size, which keeps time and memory low.
    final flags = switch (longEdge ~/ config.featureLongEdge) {
      >= 8 => cv.IMREAD_REDUCED_GRAYSCALE_8,
      >= 4 => cv.IMREAD_REDUCED_GRAYSCALE_4,
      >= 2 => cv.IMREAD_REDUCED_GRAYSCALE_2,
      _ => cv.IMREAD_GRAYSCALE,
    };
    final disposers = <void Function()>[];
    try {
      final decoded = cv.imread(path, flags: flags);
      disposers.add(decoded.dispose);
      if (decoded.isEmpty) throw FormatException('cannot decode photo', path);

      final scale = math.min(1.0, config.featureLongEdge / longEdge);
      final width = math.max(2, (header.uprightWidth * scale).round());
      final height = math.max(2, (header.uprightHeight * scale).round());
      final gray = cv.resize(decoded, (
        width,
        height,
      ), interpolation: cv.INTER_AREA);
      disposers.add(gray.dispose);

      final mask = cv.Mat.empty();
      disposers.add(mask.dispose);
      final (keypoints, descriptors) = _orb.detectAndCompute(gray, mask);
      disposers.add(keypoints.dispose);
      _descriptors.add(descriptors);

      final sx = width / header.uprightWidth;
      final sy = height / header.uprightHeight;
      final frame = SphereAlignmentFrame(
        rotation: SphereRotation.identity,
        width: width,
        height: height,
        intrinsics: SphereCameraIntrinsics(
          fx: intrinsics.fx * sx,
          fy: intrinsics.fy * sy,
          // Pixel centers are at integers, hence the half-pixel shift.
          cx: (intrinsics.cx + .5) * sx - .5,
          cy: (intrinsics.cy + .5) * sy - .5,
        ),
      );
      _bearings.add([
        for (final keypoint in keypoints) frame.bearing(keypoint.x, keypoint.y),
      ]);
    } finally {
      for (final dispose in disposers) {
        dispose();
      }
    }
  }

  @override
  List<(int, int)> match(int from, int to) {
    final query = _descriptors[from];
    final train = _descriptors[to];
    if (query.isEmpty || train.isEmpty) return const [];
    final neighbours = _matcher.knnMatch(query, train, 2);
    try {
      final matches = <(int, int)>[];
      // Every element access copies out of native memory, so read once and
      // free eagerly instead of leaving thousands of objects to the GC.
      for (final pair in neighbours) {
        if (pair.length >= 2) {
          final best = pair[0];
          final second = pair[1];
          if (best.distance < config.ratioTest * second.distance) {
            matches.add((best.queryIdx, best.trainIdx));
          }
          best.dispose();
          second.dispose();
        }
        pair.dispose();
      }
      return matches;
    } finally {
      neighbours.dispose();
    }
  }

  void dispose() {
    for (final descriptors in _descriptors) {
      descriptors.dispose();
    }
    _descriptors.clear();
    _matcher.dispose();
    _orb.dispose();
  }
}
