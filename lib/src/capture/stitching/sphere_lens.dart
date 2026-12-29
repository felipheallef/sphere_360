import 'dart:math' as math;

import 'sphere_rotation.dart';

/// Intrinsics and Brown-Conrady distortion, in pixels of an upright photo.
class SphereLens {
  const SphereLens({
    required this.fx,
    required this.fy,
    required this.cx,
    required this.cy,
    this.k1 = 0,
    this.k2 = 0,
    this.k3 = 0,
    this.p1 = 0,
    this.p2 = 0,
  });

  final double fx;
  final double fy;
  final double cx;
  final double cy;
  final double k1;
  final double k2;
  final double k3;
  final double p1;
  final double p2;

  bool get hasDistortion =>
      [k1, k2, k3, p1, p2].any((coefficient) => coefficient.abs() > 1e-6);

  SphereLens scaleFocal(double scale) => SphereLens(
    fx: fx * scale,
    fy: fy * scale,
    cx: cx,
    cy: cy,
    k1: k1,
    k2: k2,
    k3: k3,
    p1: p1,
    p2: p2,
  );

  /// Whether the undistorted projection of a camera ray lands on the photo.
  bool sees(SphereVector ray) {
    if (-ray.z <= 1e-6) return false;
    final u = cx + fx * ray.x / -ray.z;
    final v = cy - fy * ray.y / -ray.z;
    return u >= 0 && v >= 0 && u <= cx * 2 && v <= cy * 2;
  }

  /// Lens of a [width] x [height] upright photo of the capture session in
  /// [manifest] (`session.json`).
  static SphereLens fromSession(
    Map<String, dynamic> manifest, {
    required int width,
    required int height,
    required int exifOrientation,
  }) {
    final calibration = manifest['cameraCalibration'] as Map<String, dynamic>?;
    final raw = _numbers(calibration, 'intrinsicCalibration');
    if (calibration == null || raw.length < 4 || !_plausibleFocal(raw)) {
      return _fromFieldOfView(manifest, width, height);
    }

    // Intrinsics refer to the sensor array, not to the photo, which may be
    // binned, cropped or reduced.
    var (refWidth, refHeight) = _referenceSize(calibration, width, height);
    var [fx, fy, cx, cy, ...] = raw;
    // Some devices report a real focal length but a (0, 0) optical center,
    // which would shift every photo by half its field of view.
    if ((cx / refWidth - .5).abs() > _maxCenterOffset ||
        (cy / refHeight - .5).abs() > _maxCenterOffset) {
      cx = (refWidth - 1) / 2;
      cy = (refHeight - 1) / 2;
    }
    final rotated = width < height && refWidth > refHeight;
    final rotated270 =
        exifOrientation == 8 ||
        (exifOrientation == 1 && manifest['sensorOrientation'] == 270);
    if (rotated) {
      (fx, fy) = (fy, fx);
      (cx, cy) = rotated270
          ? (cy, refWidth - 1 - cx)
          : (refHeight - 1 - cy, cx);
      (refWidth, refHeight) = (refHeight, refWidth);
    }

    // CameraX may deliver a centered 16:9 crop of a 4:3 array.
    final aspect = width / height;
    if (refWidth / refHeight > aspect) {
      final cropped = refHeight * aspect;
      cx -= (refWidth - cropped) / 2;
      refWidth = cropped;
    } else {
      final cropped = refWidth / aspect;
      cy -= (refHeight - cropped) / 2;
      refHeight = cropped;
    }

    final distortion = _distortion(calibration);
    // Tangential coefficients follow the axes when the photo is rotated.
    final (p1, p2) = switch ((rotated, rotated270)) {
      (true, true) => (-distortion[4], distortion[3]),
      (true, false) => (distortion[4], -distortion[3]),
      _ => (distortion[3], distortion[4]),
    };
    return SphereLens(
      fx: fx * width / refWidth,
      fy: fy * height / refHeight,
      cx: cx * width / refWidth,
      cy: cy * height / refHeight,
      k1: distortion[0],
      k2: distortion[1],
      k3: distortion[2],
      p1: p1,
      p2: p2,
    );
  }

  /// Largest believable distance between the optical center and the middle of
  /// the sensor, as a fraction of its size. Real lenses stay within a few
  /// percent.
  static const _maxCenterOffset = .1;

  /// Sensor pixels are square, so both focal lengths must nearly match.
  static bool _plausibleFocal(List<double> raw) =>
      raw[0] > 0 && raw[1] > 0 && (raw[0] / raw[1] - 1).abs() < .1;

  static SphereLens _fromFieldOfView(
    Map<String, dynamic> manifest,
    int width,
    int height,
  ) {
    double focal(int size, String key) {
      final degrees = (manifest[key] as num?)?.toDouble() ?? 0;
      if (degrees <= 0) throw FormatException('$key ausente na sessão.');
      return size / (2 * math.tan(degrees * math.pi / 360));
    }

    // Pixels are square. When the preview and the photo have different aspect
    // ratios, horizontalFov may be cropped while verticalFov stays reliable.
    final fy = focal(height, 'verticalFov');
    final fx = focal(width, 'horizontalFov');
    return SphereLens(
      fx: (fx - fy).abs() / fy > .03 ? fy : fx,
      fy: fy,
      cx: (width - 1) / 2,
      cy: (height - 1) / 2,
    );
  }

  static (double, double) _referenceSize(
    Map<String, dynamic> calibration,
    int width,
    int height,
  ) {
    for (final key in ['preCorrectionActiveArray', 'activeArray']) {
      final array = _numbers(calibration, key);
      if (array.length < 4) continue;
      final size = (array[2] - array[0], array[3] - array[1]);
      if (size.$1 > 0 && size.$2 > 0) return size;
    }
    final jpegWidth = (calibration['jpegWidth'] as num?)?.toDouble() ?? 0;
    final jpegHeight = (calibration['jpegHeight'] as num?)?.toDouble() ?? 0;
    if (jpegWidth > 0 && jpegHeight > 0) return (jpegWidth, jpegHeight);
    return (width.toDouble(), height.toDouble());
  }

  /// k1, k2, k3, p1, p2; zero when the device already corrected the photo.
  static List<double> _distortion(Map<String, dynamic> calibration) {
    final mode = '${calibration['distortionCorrectionMode'] ?? ''}'
        .toUpperCase();
    final corrected = mode.contains('HIGH_QUALITY') || mode.contains('FAST');
    final values = _numbers(calibration, 'distortion');
    return corrected || values.length < 5 ? List.filled(5, 0) : values;
  }

  static List<double> _numbers(Map<String, dynamic>? map, String key) => [
    for (final value in map?[key] as List? ?? const [])
      (value as num).toDouble(),
  ];
}
