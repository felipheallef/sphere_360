import 'dart:ffi';
import 'dart:typed_data';

import 'package:ffi/ffi.dart';

import '../../native/sphere_core_bindings.g.dart' as native;
import 'sphere_lens.dart';
import 'sphere_rotation.dart';

String get sphereCoreVersion =>
    native.sphere_core_version().cast<Utf8>().toDartString();

/// Decoded upright photo in native memory. Call [dispose] when done.
class SpherePhoto {
  SpherePhoto._(this._image)
    : width = native.sphere_image_width(_image),
      height = native.sphere_image_height(_image);

  /// Halves the photo while its long edge stays at or above [minLongEdge].
  factory SpherePhoto.decode(
    Uint8List jpeg, {
    required int exifOrientation,
    int minLongEdge = 2048,
  }) => using((arena) {
    final data = arena<Uint8>(jpeg.length);
    data.asTypedList(jpeg.length).setAll(0, jpeg);
    final image = native.sphere_image_decode_jpeg(
      data,
      jpeg.length,
      exifOrientation,
      minLongEdge,
    );
    if (image == nullptr) {
      throw const FormatException('Não foi possível decodificar a fotografia.');
    }
    return SpherePhoto._(image);
  });

  final Pointer<native.SphereImage> _image;
  final int width;
  final int height;

  SphereFeatures extractFeatures({
    required int longEdge,
    required int maxFeatures,
    required int gridBuckets,
  }) => using((arena) {
    final positions = arena<Float>(maxFeatures * 2);
    final descriptors = arena<Uint8>(maxFeatures * _descriptorBytes);
    final count = native.sphere_image_extract_features(
      _image,
      longEdge,
      maxFeatures,
      gridBuckets,
      positions,
      descriptors,
    );
    return SphereFeatures(
      Float32List.fromList(positions.asTypedList(count * 2)),
      Uint8List.fromList(descriptors.asTypedList(count * _descriptorBytes)),
    );
  });

  void dispose() => native.sphere_image_free(_image);
}

const _descriptorBytes = 32;

/// Feature positions (x, y pairs in photo pixels) and 256-bit descriptors.
class SphereFeatures {
  const SphereFeatures(this.positions, this.descriptors);

  final Float32List positions;
  final Uint8List descriptors;

  int get count => positions.length ~/ 2;

  /// Index pairs (this, other) of mutual best matches that pass Lowe's ratio
  /// test, among features whose world directions are close enough.
  List<(int, int)> match(
    SphereFeatures other, {
    required List<SphereVector> directions,
    required List<SphereVector> otherDirections,
    required double maxElevationDegrees,
    required double maxAzimuthDegrees,
    required double ratio,
  }) {
    if (count == 0 || other.count == 0) return const [];
    return using((arena) {
      final first = arena<Int32>(count);
      final second = arena<Int32>(count);
      final matches = native.sphere_match_in_window(
        count,
        arena.copyBytes(descriptors),
        arena.copyVectors(directions),
        other.count,
        arena.copyBytes(other.descriptors),
        arena.copyVectors(otherDirections),
        maxElevationDegrees,
        maxAzimuthDegrees,
        ratio,
        64,
        first,
        second,
      );
      return [for (var i = 0; i < matches; i++) (first[i], second[i])];
    });
  }
}

/// Rotation that maps `from` to `to`, and the indices of the pairs that agree.
({SphereRotation rotation, List<int> inliers})? estimateRotation(
  List<SphereVector> from,
  List<SphereVector> to, {
  required double thresholdDegrees,
  required int minInliers,
  required int seed,
}) {
  if (from.length != to.length || from.length < 2) return null;
  return using((arena) {
    final quaternion = arena<Double>(4);
    final mask = arena<Uint8>(from.length);
    final count = native.sphere_ransac_2pt_rotation(
      from.length,
      arena.copyVectors(from),
      arena.copyVectors(to),
      thresholdDegrees,
      minInliers,
      seed,
      quaternion,
      mask,
    );
    if (count < minInliers) return null;
    return (
      rotation: _readRotation(quaternion, 0),
      inliers: [
        for (var i = 0; i < from.length; i++)
          if (mask[i] != 0) i,
      ],
    );
  });
}

/// The same scene point seen as a ray by two photos.
typedef SphereObservation = ({
  int from,
  int to,
  SphereVector fromRay,
  SphereVector toRay,
});

/// Refines all rotations and a shared focal scale, starting at [initial] and
/// staying close to [original]; also levels the horizon.
({List<SphereRotation> rotations, double focalScale}) adjustBundle({
  required List<SphereRotation> original,
  required List<SphereRotation> initial,
  required List<SphereObservation> observations,
  bool optimizeFocal = true,
}) => using((arena) {
  final from = arena<Int32>(observations.length);
  final to = arena<Int32>(observations.length);
  for (final (i, observation) in observations.indexed) {
    from[i] = observation.from;
    to[i] = observation.to;
  }
  final out = arena<Double>(original.length * 4);
  final focalScale = arena<Double>()..value = 1;
  native.sphere_bundle_adjust_joint(
    original.length,
    arena.copyRotations(original),
    arena.copyRotations(initial),
    observations.length,
    from,
    to,
    arena.copyVectors([for (final o in observations) o.fromRay]),
    arena.copyVectors([for (final o in observations) o.toRay]),
    optimizeFocal ? 1 : 0,
    1,
    out,
    focalScale,
  );
  return (
    rotations: [
      for (var i = 0; i < original.length; i++) _readRotation(out, i),
    ],
    focalScale: focalScale.value,
  );
});

SphereVector undistort(SphereLens lens, double x, double y) {
  if (!lens.hasDistortion) return SphereVector(x, y, 1);
  return using((arena) {
    final outX = arena<Double>();
    final outY = arena<Double>();
    native.sphere_undistort_point(
      x,
      y,
      lens.k1,
      lens.k2,
      lens.k3,
      lens.p1,
      lens.p2,
      outX,
      outY,
    );
    return SphereVector(outX.value, outY.value, 1);
  });
}

typedef SphereStitchStats = ({
  double vignetteC1,
  double vignetteC2,
  double coveragePercent,
  double nadirPatchDegrees,
  int seamFlowActivePixels,
  int microHolesFilled,
  int nadirPatchedPixels,
});

/// Native stitcher; see `sphere_core.h` for the call order. Call [dispose] when
/// done.
class SphereStitcher {
  SphereStitcher({
    required int frames,
    required int lowWidth,
    required int lowHeight,
    required this.width,
    required this.height,
  }) : _stitcher = native.sphere_stitcher_create(
         frames,
         lowWidth,
         lowHeight,
         width,
         height,
       ) {
    if (_stitcher == nullptr) _fail('create');
  }

  final Pointer<native.SphereStitcher> _stitcher;
  final int width;
  final int height;

  void project(
    int frame,
    SpherePhoto photo,
    SphereRotation rotation,
    SphereLens lens,
  ) => using((arena) {
    final camera = arena<native.SphereCamera>();
    camera.ref
      ..qw = rotation.w
      ..qx = rotation.x
      ..qy = rotation.y
      ..qz = rotation.z
      ..fx = lens.fx
      ..fy = lens.fy
      ..cx = lens.cx
      ..cy = lens.cy
      ..k1 = lens.k1
      ..k2 = lens.k2
      ..k3 = lens.k3
      ..p1 = lens.p1
      ..p2 = lens.p2;
    _check(
      native.sphere_stitcher_project(_stitcher, frame, camera, photo._image),
      'project',
    );
  });

  void solveSeams({required int radius}) =>
      _check(native.sphere_stitcher_solve_seams(_stitcher, radius), 'seams');

  double exposureGain(int frame) =>
      native.sphere_stitcher_exposure_gain(_stitcher, frame);

  void compose(int frame, SpherePhoto photo) => _check(
    native.sphere_stitcher_compose(_stitcher, frame, photo._image),
    'compose',
  );

  void blend() => _check(native.sphere_stitcher_blend(_stitcher), 'blend');

  bool get needsFill => native.sphere_stitcher_needs_fill(_stitcher) != 0;

  void fill(int frame, SpherePhoto photo) => _check(
    native.sphere_stitcher_fill(_stitcher, frame, photo._image),
    'fill',
  );

  SphereStitchStats finish() => using((arena) {
    final stats = arena<native.SphereStitchStats>();
    _check(native.sphere_stitcher_finish(_stitcher, stats), 'finish');
    final s = stats.ref;
    return (
      vignetteC1: s.vignette_c1,
      vignetteC2: s.vignette_c2,
      coveragePercent: s.coverage_percent,
      nadirPatchDegrees: s.nadir_patch_degrees,
      seamFlowActivePixels: s.seam_flow_active_pixels,
      microHolesFilled: s.micro_holes_filled,
      nadirPatchedPixels: s.nadir_patched_pixels,
    );
  });

  Uint8List encodeJpeg({required int quality}) => using((arena) {
    final length = arena<Int32>();
    final data = native.sphere_stitcher_encode_jpeg(_stitcher, quality, length);
    if (data == nullptr) _fail('encode');
    try {
      return Uint8List.fromList(data.asTypedList(length.value));
    } finally {
      native.sphere_buffer_free(data);
    }
  });

  void dispose() => native.sphere_stitcher_free(_stitcher);

  static void _check(int succeeded, String step) {
    if (succeeded == 0) _fail(step);
  }

  static Never _fail(String step) =>
      throw StateError('Falha ao montar a panorâmica (etapa $step).');
}

SphereRotation _readRotation(Pointer<Double> values, int index) {
  final q = values + index * 4;
  return SphereRotation(q[0], q[1], q[2], q[3]).normalized();
}

extension on Arena {
  Pointer<Uint8> copyBytes(Uint8List bytes) {
    final out = this<Uint8>(bytes.length);
    out.asTypedList(bytes.length).setAll(0, bytes);
    return out;
  }

  Pointer<Double> copyVectors(List<SphereVector> vectors) {
    final out = this<Double>(vectors.length * 3);
    for (final (i, v) in vectors.indexed) {
      out[i * 3] = v.x;
      out[i * 3 + 1] = v.y;
      out[i * 3 + 2] = v.z;
    }
    return out;
  }

  Pointer<Double> copyRotations(List<SphereRotation> rotations) {
    final out = this<Double>(rotations.length * 4);
    for (final (i, q) in rotations.indexed) {
      out[i * 4] = q.w;
      out[i * 4 + 1] = q.x;
      out[i * 4 + 2] = q.y;
      out[i * 4 + 3] = q.z;
    }
    return out;
  }
}
