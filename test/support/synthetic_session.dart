import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:image/image.dart' as img;
import 'package:sphere_360/src/capture/stitching/sphere_rotation.dart';

const syntheticHorizontalFov = 56.0;
const syntheticVerticalFov = 70.7;

/// Upright camera at [heading] and [pitch] degrees; world Z points up.
SphereRotation cameraRotation(double heading, [double pitch = 0]) =>
    SphereRotation.axisAngle(
      const SphereVector(0, 0, 1),
      heading * math.pi / 180,
    ) *
    SphereRotation.axisAngle(
      const SphereVector(1, 0, 0),
      (90 + pitch) * math.pi / 180,
    );

/// Photos of a textured sphere with exactly known rotations, stored as a
/// capture session whose sensor orientations carry a known error.
class SyntheticSession {
  SyntheticSession._(this.directory, this._scene, this.truth, this.sensor);

  final Directory directory;
  final _Scene _scene;
  final List<SphereRotation> truth;
  final List<SphereRotation> sensor;

  static SyntheticSession create(
    Directory directory, {
    int photos = 12,
    double sensorErrorDegrees = 1.5,
    double headingDriftDegrees = 0,
    bool storedSideways = false,
    int width = 480,
    int height = 640,
    List<double> exposures = const [1],
    Map<String, Object?>? calibration,
  }) {
    final random = math.Random(7);
    final scene = _Scene(random);
    final truth = <SphereRotation>[];
    final sensor = <SphereRotation>[];
    final frames = <Map<String, Object?>>[];
    for (var i = 0; i < photos; i++) {
      final rotation = cameraRotation(i * 360 / photos);
      double axis() => random.nextDouble() * 2 - 1;
      // Frame 0 anchors the refinement, so its error cannot be observed.
      final drifted = cameraRotation(i * (360 - headingDriftDegrees) / photos);
      final measured = i == 0
          ? rotation
          : drifted *
                SphereRotation.axisAngle(
                  SphereVector(axis(), axis(), axis()),
                  sensorErrorDegrees * math.pi / 180,
                );
      final path = '${directory.path}/photo_$i.jpg';
      _writePhoto(
        path,
        scene,
        rotation,
        width,
        height,
        storedSideways,
        exposures[i % exposures.length],
      );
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
        'cameraCalibration': calibration,
        'frames': frames,
      }),
    );
    return SyntheticSession._(directory, scene, truth, sensor);
  }

  /// Mean error of the rotation between consecutive photos.
  double meanPairErrorDegrees(List<SphereRotation> rotations) {
    var sum = .0;
    for (var i = 0; i < truth.length; i++) {
      final j = (i + 1) % truth.length;
      final expected = truth[j].conjugate * truth[i];
      sum += (rotations[j].conjugate * rotations[i]).angleTo(expected);
    }
    return sum / truth.length * 180 / math.pi;
  }

  /// Mean gray-level difference between a stitched panorama and the real scene,
  /// limited to the band around the horizon that every photo covers.
  double panoramaError(String path) {
    final panorama = img.decodeJpg(File(path).readAsBytesSync())!;
    final step = panorama.width ~/ _Scene.width;
    const top = _Scene.height ~/ 3;
    var sum = .0;
    for (var y = top; y < 2 * top; y++) {
      for (var x = 0; x < _Scene.width; x++) {
        var value = .0;
        for (var dy = 0; dy < step; dy++) {
          for (var dx = 0; dx < step; dx++) {
            value += panorama.getPixel(x * step + dx, y * step + dy).g;
          }
        }
        // Longitude decreases with x in the panorama (it is seen from inside).
        final expected = _scene.pixels[y * _Scene.width + _Scene.width - 1 - x];
        sum += (value / (step * step) - expected).abs();
      }
    }
    return sum / (top * _Scene.width);
  }
}

void _writePhoto(
  String path,
  _Scene scene,
  SphereRotation rotation,
  int width,
  int height,
  bool sideways,
  double exposure,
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
      final value = (scene.sample(world) * exposure).round().clamp(0, 255);
      pixels[o++] = value;
      pixels[o++] = value;
      pixels[o++] = value;
    }
  }
  final upright = img.Image.fromBytes(
    width: width,
    height: height,
    bytes: pixels.buffer,
    numChannels: 3,
  );
  final stored = sideways ? img.copyRotate(upright, angle: -90) : upright;
  final jpeg = img.encodeJpg(stored, quality: 95);
  File(path).writeAsBytesSync(sideways ? withExifOrientation(jpeg, 6) : jpeg);
}

Uint8List withExifOrientation(Uint8List jpeg, int orientation) =>
    Uint8List.fromList([
      ...jpeg.take(2),
      0xff, 0xe1, 0x00, 0x22, // APP1, 34 bytes
      0x45, 0x78, 0x69, 0x66, 0x00, 0x00, // Exif
      0x4d, 0x4d, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x08, // big endian TIFF
      0x00, 0x01, // one entry: orientation, SHORT, count 1
      0x01, 0x12, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00, orientation, 0, 0,
      0x00, 0x00, 0x00, 0x00,
      ...jpeg.skip(2),
    ]);

/// Equirectangular map of random overlapping rectangles, bilinearly sampled.
class _Scene {
  _Scene(math.Random random) {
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

  double sample(SphereVector d) {
    final x = (math.atan2(d.y, d.x) / (2 * math.pi) + .5) * width - .5;
    final y = (.5 - math.asin(d.z.clamp(-1.0, 1.0)) / math.pi) * height - .5;
    final x0 = x.floor();
    final y0 = y.floor().clamp(0, height - 2);
    final fx = x - x0;
    final fy = (y - y0).clamp(0.0, 1.0);
    int at(int dx, int dy) => pixels[(y0 + dy) * width + (x0 + dx) % width];
    return (at(0, 0) * (1 - fx) + at(1, 0) * fx) * (1 - fy) +
        (at(0, 1) * (1 - fx) + at(1, 1) * fx) * fy;
  }
}
