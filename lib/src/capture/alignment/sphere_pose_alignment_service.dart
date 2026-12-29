import 'dart:convert';
import 'dart:io';
import 'dart:isolate';

import '../../camera/models/sphere_camera_calibration.dart';
import 'sphere_opencv_features.dart';
import 'sphere_photo_geometry.dart';
import 'sphere_pose_refiner.dart';
import 'sphere_rotation.dart';

class SpherePoseAlignment {
  const SpherePoseAlignment({required this.orientations, required this.report});

  /// Corrected `[w, x, y, z]` for each entry of `frames` in `session.json`,
  /// null where the photo was skipped. Null as a whole on fallback.
  final List<List<double>?>? orientations;
  final Map<String, Object?> report;

  bool get applied => orientations != null;
}

/// Aligns the photos of a stored session on a background isolate.
///
/// `session.json` keeps the sensor orientations. The outcome is described in
/// [reportFileName] next to it.
class SpherePoseAlignmentService {
  const SpherePoseAlignmentService({
    this.config = const SphereAlignmentConfig(),
  });

  static const reportFileName = 'pose_alignment_report.json';

  final SphereAlignmentConfig config;

  /// Never throws: any failure is reported as a fallback to sensor poses.
  Future<SpherePoseAlignment> align(String sessionDirectory) async {
    final config = this.config;
    SpherePoseAlignment result;
    try {
      result = await Isolate.run(() => _align(sessionDirectory, config));
    } catch (error) {
      result = SpherePoseAlignment(
        orientations: null,
        report: {'status': 'FALLBACK', 'fallbackReason': 'exception: $error'},
      );
    }
    try {
      await File('$sessionDirectory/$reportFileName').writeAsString(
        const JsonEncoder.withIndent('  ').convert(result.report),
      );
    } on FileSystemException {
      // The report is diagnostic only.
    }
    return result;
  }
}

SpherePoseAlignment _align(String directory, SphereAlignmentConfig config) {
  final total = Stopwatch()..start();
  final manifest =
      jsonDecode(File('$directory/session.json').readAsStringSync()) as Map;
  final rawFrames = manifest['frames'] as List;
  final horizontalFov = (manifest['horizontalFov'] as num).toDouble();
  final verticalFov = (manifest['verticalFov'] as num).toDouble();
  final rawCalibration = manifest['cameraCalibration'];
  final calibration = rawCalibration is Map
      ? SphereCameraCalibration.fromJson(
          Map<String, dynamic>.from(rawCalibration),
        )
      : null;

  final manifestIndexes = <int>[];
  final frames = <SphereAlignmentFrame>[];
  final features = SphereOpenCvFeatures(config);
  try {
    for (var i = 0; i < rawFrames.length; i++) {
      final raw = rawFrames[i] as Map;
      final orientation = raw['orientation'];
      final photo = _photoFile(directory, raw['path'] as String);
      if (orientation is! Map || photo == null) continue;
      double component(String key) => (orientation[key] as num).toDouble();
      final header = SphereJpegHeader.read(photo);
      final intrinsics = uprightIntrinsics(
        header: header,
        horizontalFov: horizontalFov,
        verticalFov: verticalFov,
        calibration: calibration,
      );
      features.addPhoto(photo.path, header, intrinsics);
      manifestIndexes.add(i);
      frames.add(
        SphereAlignmentFrame(
          rotation: SphereRotation(
            component('w'),
            component('x'),
            component('y'),
            component('z'),
          ).normalized(),
          intrinsics: intrinsics,
          width: header.uprightWidth,
          height: header.uprightHeight,
        ),
      );
    }
    final featuresMs = total.elapsedMilliseconds;
    final refinement = SpherePoseRefiner(config).refine(frames, features);

    final orientations = List<List<double>?>.filled(rawFrames.length, null);
    final corrections = <double>[];
    for (var i = 0; i < frames.length; i++) {
      final q = refinement.rotations[i];
      orientations[manifestIndexes[i]] = [q.w, q.x, q.y, q.z];
      corrections.add(q.angleTo(frames[i].rotation) * 57.29577951308232);
    }
    return SpherePoseAlignment(
      orientations: refinement.applied ? orientations : null,
      report: {
        'engine': 'dartcv4',
        'status': refinement.applied ? 'SUCCESS' : 'FALLBACK',
        'fallbackReason': refinement.fallbackReason,
        'frames': frames.length,
        'pairsEvaluated': refinement.pairsEvaluated,
        'pairsAccepted': refinement.pairsAccepted,
        'matches': refinement.matches,
        'inliers': refinement.inliers,
        'errorBeforeDegrees': refinement.errorBeforeDegrees,
        'errorAfterDegrees': refinement.errorAfterDegrees,
        'correctionDegrees': corrections,
        'featuresMs': featuresMs,
        'totalMs': total.elapsedMilliseconds,
      },
    );
  } finally {
    features.dispose();
  }
}

/// Stored paths can be stale: iOS moves the app container between installs.
File? _photoFile(String directory, String path) {
  final stored = File(path);
  if (stored.existsSync()) return stored;
  final local = File('$directory/${stored.uri.pathSegments.last}');
  return local.existsSync() ? local : null;
}
