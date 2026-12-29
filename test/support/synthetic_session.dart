import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:dartcv4/dartcv.dart' as cv;
import 'package:sphere_360/src/capture/alignment/sphere_rotation.dart';

const syntheticHorizontalFov = 56.0;
const syntheticVerticalFov = 70.7;

/// Upright camera on the horizon; world Z points up.
SphereRotation headingRotation(double degrees) =>
    SphereRotation.axisAngle(
      const SphereVector(0, 0, 1),
      degrees * math.pi / 180,
    ) *
    SphereRotation.axisAngle(const SphereVector(1, 0, 0), math.pi / 2);

/// Photos of a textured sphere with exactly known rotations, stored as a
/// capture session whose sensor orientations carry a known error.
class SyntheticSession {
  SyntheticSession._(this._texture, this.truth, this.sensor);

  final _Texture _texture;
  final List<SphereRotation> truth;
  final List<SphereRotation> sensor;

  static SyntheticSession create(
    Directory directory, {
    int photos = 12,
    double sensorErrorDegrees = 1.5,
    bool storedSideways = false,
    int width = 480,
    int height = 640,
  }) {
    final random = math.Random(7);
    final texture = _Texture(random);
    final truth = <SphereRotation>[];
    final sensor = <SphereRotation>[];
    final frames = <Map<String, Object?>>[];
    for (var i = 0; i < photos; i++) {
      final rotation = headingRotation(i * 360 / photos);
      double axis() => random.nextDouble() * 2 - 1;
      // Frame 0 anchors the refinement, so its error cannot be observed.
      final measured = i == 0
          ? rotation
          : rotation *
                SphereRotation.axisAngle(
                  SphereVector(axis(), axis(), axis()),
                  sensorErrorDegrees * math.pi / 180,
                );
      final path = '${directory.path}/photo_$i.jpg';
      _writePhoto(path, texture, rotation, width, height, storedSideways);
      truth.add(rotation);
      sensor.add(measured);
      frames.add({
        'path': path,
        'capturedAt': '2026-01-01T00:00:00.000Z',
        'orientation': {
          'w': measured.w,
          'x': measured.x,
          'y': measured.y,
          'z': measured.z,
          'timestampNanos': i,
        },
      });
    }
    File('${directory.path}/session.json').writeAsStringSync(
      jsonEncode({
        'id': 'synthetic',
        'createdAt': '2026-01-01T00:00:00.000Z',
        'horizontalFov': syntheticHorizontalFov,
        'verticalFov': syntheticVerticalFov,
        'cameraCalibration': null,
        'frames': frames,
      }),
    );
    return SyntheticSession._(texture, truth, sensor);
  }

  double meanErrorDegrees(List<SphereRotation> rotations) {
    var sum = .0;
    for (var i = 1; i < truth.length; i++) {
      sum += rotations[i].angleTo(truth[i]) * 180 / math.pi;
    }
    return sum / (truth.length - 1);
  }

  /// Mean gray-level difference between a stitched panorama and the real scene,
  /// limited to the band around the horizon that every photo covers.
  double panoramaError(String path) {
    final full = cv.imread(path, flags: cv.IMREAD_GRAYSCALE);
    final small = cv.resize(full, (
      _Texture.width,
      _Texture.height,
    ), interpolation: cv.INTER_AREA);
    final pixels = small.data;
    const top = _Texture.height ~/ 3;
    var sum = 0;
    for (var i = top * _Texture.width; i < 2 * top * _Texture.width; i++) {
      sum += (pixels[i] - _texture.pixels[i]).abs();
    }
    full.dispose();
    small.dispose();
    return sum / (top * _Texture.width);
  }
}

void _writePhoto(
  String path,
  _Texture texture,
  SphereRotation rotation,
  int width,
  int height,
  bool sideways,
) {
  final fx = width / (2 * math.tan(syntheticHorizontalFov * math.pi / 360));
  final fy = height / (2 * math.tan(syntheticVerticalFov * math.pi / 360));
  final pixels = Uint8List(width * height * 3);
  var o = 0;
  for (var v = 0; v < height; v++) {
    for (var u = 0; u < width; u++) {
      final world = rotation.rotate(
        SphereVector(
          (u - (width - 1) / 2) / fx,
          -(v - (height - 1) / 2) / fy,
          -1,
        ).normalized(),
      );
      final value = texture.sample(world);
      pixels[o++] = value;
      pixels[o++] = value;
      pixels[o++] = value;
    }
  }
  final upright = cv.Mat.fromList(height, width, cv.MatType.CV_8UC3, pixels);
  final stored = sideways
      ? cv.rotate(upright, cv.ROTATE_90_COUNTERCLOCKWISE)
      : upright;
  if (!cv.imwrite(path, stored)) throw StateError('cannot write $path');
  if (sideways) {
    stored.dispose();
    _insertExifOrientation(File(path), 6);
  }
  upright.dispose();
}

void _insertExifOrientation(File file, int orientation) {
  final jpeg = file.readAsBytesSync();
  final exif = [
    0xff, 0xe1, 0x00, 0x22, // APP1, 34 bytes
    0x45, 0x78, 0x69, 0x66, 0x00, 0x00, // Exif
    0x4d, 0x4d, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x08, // big endian TIFF
    0x00, 0x01, // one entry: orientation, SHORT, count 1
    0x01, 0x12, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00, orientation, 0, 0,
    0x00, 0x00, 0x00, 0x00,
  ];
  file.writeAsBytesSync([...jpeg.take(2), ...exif, ...jpeg.skip(2)]);
}

/// Equirectangular map of random overlapping rectangles, bilinearly sampled.
class _Texture {
  _Texture(math.Random random) {
    pixels.fillRange(0, pixels.length, 128);
    for (var n = 0; n < 9000; n++) {
      final w = 6 + random.nextInt(34);
      final h = 6 + random.nextInt(34);
      final left = random.nextInt(width);
      final top = random.nextInt(height - h);
      final value = 20 + random.nextInt(216);
      for (var y = top; y < top + h; y++) {
        for (var x = left; x < left + w; x++) {
          pixels[y * width + x % width] = value;
        }
      }
    }
  }

  static const width = 2048;
  static const height = 1024;
  final pixels = Uint8List(width * height);

  int sample(SphereVector d) {
    final x = (math.atan2(d.y, d.x) / (2 * math.pi) + .5) * width;
    final y = (.5 - math.asin(d.z.clamp(-1.0, 1.0)) / math.pi) * (height - 1);
    final x0 = x.floor();
    final y0 = y.floor().clamp(0, height - 2);
    final fx = x - x0;
    final fy = y - y0;
    int at(int dx, int dy) => pixels[(y0 + dy) * width + (x0 + dx) % width];
    return ((at(0, 0) * (1 - fx) + at(1, 0) * fx) * (1 - fy) +
            (at(0, 1) * (1 - fx) + at(1, 1) * fx) * fy)
        .round();
  }
}
