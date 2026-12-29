import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';

import '../models/sphere_panorama_result.dart';
import 'sphere_core.dart';
import 'sphere_jpeg.dart';
import 'sphere_lens.dart';
import 'sphere_pose_refiner.dart';
import 'sphere_rotation.dart';

typedef SphereProgressCallback = void Function(String stage, double progress);

/// Turns a capture session into a 4096 x 2048 equirectangular `panorama.jpg`.
///
/// Synchronous and slow: call it through `SpherePanoramaService`, which runs it
/// in a worker isolate.
class SpherePanoramaStitcher {
  const SpherePanoramaStitcher();

  static const width = 4096;
  static const height = 2048;
  static const _jpegQuality = 95;

  SpherePanoramaResult stitch({
    required String sessionDirectory,
    required String strategy,
    required String poseRefinement,
    SphereProgressCallback? onProgress,
  }) {
    final watch = Stopwatch()..start();
    final progress = onProgress ?? (_, _) {};
    final refine = poseRefinement.toUpperCase() != 'DISABLED';

    progress('reading_frames', .02);
    final manifest = jsonDecode(
      File('$sessionDirectory/session.json').readAsStringSync(),
    ) as Map<String, dynamic>;
    final frames = <_Frame>[];
    final refinerFrames = <SphereRefinerFrame>[];
    final stored = manifest['frames'] as List? ?? const [];
    for (final (i, raw) in stored.indexed) {
      final frame = _Frame.read(
        raw as Map<String, dynamic>,
        manifest,
        sessionDirectory,
        extractFeatures: refine,
      );
      if (frame == null) continue;
      frames.add(frame);
      if (refine) {
        refinerFrames.add(
          SphereRefinerFrame(
            rotation: frame.rotation,
            lens: frame.lens,
            features: frame.features!,
          ),
        );
      }
      progress('reading_frames', .02 + .13 * (i + 1) / stored.length);
    }
    if (frames.isEmpty) {
      throw const FormatException('Nenhuma fotografia válida na sessão.');
    }

    progress('refining_pose', .15);
    final Map<String, Object?> poseReport;
    if (refine) {
      final refinement = const SpherePoseRefiner().refine(
        refinerFrames,
        requestedMode: poseRefinement,
      );
      poseReport = refinement.report;
      for (final (i, frame) in frames.indexed) {
        frame
          ..rotation = refinement.rotations[i]
          ..lens = frame.lens.scaleFocal(refinement.focalScale);
      }
    } else {
      poseReport = {
        'requested_mode': poseRefinement,
        'executed_mode': 'DISABLED',
        'status': 'DISABLED',
        'fallback_reason': 'mode_disabled',
        'frames_total': frames.length,
      };
    }

    // Many frames use a smaller seam plan to bound memory and time.
    final compact = frames.length > 20;
    final lowWidth = compact ? 512 : 1024;
    final lowHeight = lowWidth ~/ 2;
    final stitcher = SphereStitcher(
      frames: frames.length,
      lowWidth: lowWidth,
      lowHeight: lowHeight,
      width: width,
      height: height,
    );
    try {
      for (final (i, frame) in frames.indexed) {
        frame.withPhoto(
          (photo) => stitcher.project(i, photo, frame.rotation, frame.lens),
        );
        progress('projecting', .20 + .15 * (i + 1) / frames.length);
      }
      progress('optimizing_seams', .35);
      stitcher.solveSeams(radius: compact ? 3 : 6);
      for (final (i, frame) in frames.indexed) {
        frame.withPhoto((photo) => stitcher.compose(i, photo));
        progress('composing_4k', .50 + .35 * (i + 1) / frames.length);
      }
      stitcher.blend();
      for (var i = 0; i < frames.length && stitcher.needsFill; i++) {
        frames[i].withPhoto((photo) => stitcher.fill(i, photo));
      }
      final stats = stitcher.finish();

      progress('encoding', .90);
      final panorama = File('$sessionDirectory/panorama.jpg');
      final reportFile = File('$sessionDirectory/composition_report.json');
      final report = <String, Object?>{
        'method': 'dart_ffi_cpp17_core',
        'nativeCoreVersion': sphereCoreVersion,
        'requestedComposition': strategy,
        'executedComposition': 'GRAPHCUT_FLOW_VIGNETTE_MULTIBAND_RGB_LINEAR_4K',
        'photosProcessed': frames.length,
        'width': width,
        'height': height,
        'projectedPixelPercent': stats.coveragePercent,
        'uncoveredPixelPercent': 100 - stats.coveragePercent,
        'lowResolution': '${lowWidth}x$lowHeight',
        'exposureGains': [
          for (var i = 0; i < frames.length; i++) stitcher.exposureGain(i),
        ],
        'vignetteC1': stats.vignetteC1,
        'vignetteC2': stats.vignetteC2,
        'seamFlowApplied': stats.seamFlowActivePixels > 0,
        'seamFlowActivePixels': stats.seamFlowActivePixels,
        'microHolesFilled': stats.microHolesFilled,
        'nadirPatchApplied': stats.nadirPatchedPixels > 0,
        'nadirPatchDegrees': stats.nadirPatchDegrees,
        'gpano': true,
        'warnings': const <String>[],
        'pose_refinement': poseReport,
      };
      // Written last, and atomically, so that a failure at any step leaves the
      // previous panorama in place.
      _replace(
        panorama,
        addPanoramaMetadata(
          stitcher.encodeJpeg(quality: _jpegQuality),
          width: width,
          height: height,
          colorProfile: frames.first.colorProfile,
        ),
      );
      report['processingTimeMs'] = watch.elapsedMilliseconds;
      _replace(
        reportFile,
        utf8.encode(const JsonEncoder.withIndent('  ').convert(report)),
      );
      progress('done', 1);
      return SpherePanoramaResult(
        path: panorama.path,
        width: width,
        height: height,
        coveragePercent: stats.coveragePercent,
        reportPath: reportFile.path,
        warnings: const [],
      );
    } finally {
      stitcher.dispose();
    }
  }

  static void _replace(File file, Uint8List bytes) {
    final temporary = File('${file.path}.tmp');
    try {
      temporary
        ..writeAsBytesSync(bytes, flush: true)
        ..renameSync(file.path);
    } catch (_) {
      if (temporary.existsSync()) temporary.deleteSync();
      rethrow;
    }
  }
}

class _Frame {
  _Frame._({
    required this.file,
    required this.exifOrientation,
    required this.colorProfile,
    required this.rotation,
    required this.lens,
    required this.features,
  });

  final File file;
  final int exifOrientation;
  final Uint8List colorProfile;
  SphereRotation rotation;
  SphereLens lens;
  final SphereFeatures? features;

  /// Null when the photo has no orientation or its file is gone.
  static _Frame? read(
    Map<String, dynamic> raw,
    Map<String, dynamic> manifest,
    String sessionDirectory, {
    required bool extractFeatures,
  }) {
    final orientation = raw['orientation'] as Map<String, dynamic>?;
    final file = _resolve(raw['path'] as String? ?? '', sessionDirectory);
    if (orientation == null || file == null) return null;
    double component(String key) => (orientation[key] as num).toDouble();

    final jpeg = file.readAsBytesSync();
    final metadata = SphereJpegMetadata.read(jpeg);
    final photo = SpherePhoto.decode(
      jpeg,
      exifOrientation: metadata.orientation,
    );
    try {
      return _Frame._(
        file: file,
        exifOrientation: metadata.orientation,
        colorProfile: metadata.colorProfile,
        rotation: SphereRotation(
          component('w'),
          component('x'),
          component('y'),
          component('z'),
        ).normalized(),
        lens: SphereLens.fromSession(
          manifest,
          width: photo.width,
          height: photo.height,
          exifOrientation: metadata.orientation,
        ),
        features: extractFeatures
            ? photo.extractFeatures(
                longEdge: SpherePoseRefiner.featureLongEdge,
                maxFeatures: SpherePoseRefiner.maxFeatures,
                gridBuckets: SpherePoseRefiner.gridBuckets,
              )
            : null,
      );
    } finally {
      photo.dispose();
    }
  }

  /// Decodes the photo again; only one is kept in memory at a time.
  void withPhoto(void Function(SpherePhoto photo) action) {
    final photo = SpherePhoto.decode(
      file.readAsBytesSync(),
      exifOrientation: exifOrientation,
    );
    try {
      action(photo);
    } finally {
      photo.dispose();
    }
  }

  /// iOS moves the app container on updates, so stored absolute paths may be
  /// stale; the file name in the session folder is still valid.
  static File? _resolve(String path, String sessionDirectory) {
    if (path.isEmpty) return null;
    final name = path.split('/').last;
    for (final candidate in [
      path,
      '$sessionDirectory/$name',
      '$sessionDirectory/$path',
    ]) {
      final file = File(candidate);
      if (file.existsSync()) return file;
    }
    return null;
  }
}
