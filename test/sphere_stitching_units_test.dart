import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:image/image.dart' as img;
import 'package:sphere_360/src/capture/stitching/sphere_core.dart';
import 'package:sphere_360/src/capture/stitching/sphere_jpeg.dart';
import 'package:sphere_360/src/capture/stitching/sphere_lens.dart';
import 'package:sphere_360/src/capture/stitching/sphere_pose_refiner.dart';
import 'package:sphere_360/src/capture/stitching/sphere_rotation.dart';

import 'support/synthetic_session.dart';

SphereRefinerFrame _syntheticFrame(String path, SphereRotation rotation) {
  final photo = SpherePhoto.decode(
    File(path).readAsBytesSync(),
    exifOrientation: 1,
  );
  try {
    return SphereRefinerFrame(
      rotation: rotation,
      lens: SphereLens.fromSession(
        const {
          'horizontalFov': syntheticHorizontalFov,
          'verticalFov': syntheticVerticalFov,
        },
        width: photo.width,
        height: photo.height,
        exifOrientation: 1,
      ),
      features: photo.extractFeatures(
        longEdge: SpherePoseRefiner.featureLongEdge,
        maxFeatures: SpherePoseRefiner.maxFeatures,
        gridBuckets: SpherePoseRefiner.gridBuckets,
      ),
    );
  } finally {
    photo.dispose();
  }
}

void main() {
  group('native core', () {
    test('applies every EXIF orientation', () {
      // Reference: the `image` package.
      final stored = img.Image(width: 96, height: 64);
      for (final pixel in stored) {
        pixel.setRgb(pixel.x * 2, pixel.y * 3, pixel.x < 30 ? 220 : 20);
      }
      final jpeg = img.encodeJpg(stored, quality: 100);
      for (var orientation = 1; orientation <= 8; orientation++) {
        final tagged = withExifOrientation(jpeg, orientation);
        expect(SphereJpegMetadata.read(tagged).orientation, orientation);
        final photo = SpherePhoto.decode(tagged, exifOrientation: orientation);
        addTearDown(photo.dispose);
        final expected = img.bakeOrientation(img.decodeJpg(tagged)!);
        expect(
          (photo.width, photo.height),
          (expected.width, expected.height),
          reason: 'orientation $orientation',
        );
      }
    });

    test('halves large photos but not below the limit', () {
      final jpeg = img.encodeJpg(img.Image(width: 400, height: 300));
      (int, int) sizeFor(int minLongEdge) {
        final photo = SpherePhoto.decode(
          jpeg,
          exifOrientation: 6,
          minLongEdge: minLongEdge,
        );
        addTearDown(photo.dispose);
        return (photo.width, photo.height);
      }

      expect(sizeFor(201), (300, 400));
      expect(sizeFor(200), (150, 200));
      expect(sizeFor(100), (75, 100));
    });

    test('recovers a 30° rotation among wrong matches', () {
      final truth = SphereRotation.axisAngle(
        const SphereVector(.2, 1, -.1),
        math.pi / 6,
      );
      final random = math.Random(3);
      SphereVector ray() => SphereVector(
        random.nextDouble() - .5,
        random.nextDouble() - .5,
        -1,
      ).normalized();
      final from = [for (var i = 0; i < 100; i++) ray()];
      final to = [
        for (final (i, v) in from.indexed) i < 60 ? truth.rotate(v) : ray(),
      ];
      final estimate = estimateRotation(
        from,
        to,
        thresholdDegrees: 2,
        minInliers: 12,
        seed: 1,
      )!;
      expect(estimate.rotation.angleTo(truth) * 180 / math.pi, lessThan(.3));
      expect(estimate.inliers.where((i) => i < 60), hasLength(60));
    });
  });

  group('lens', () {
    const fieldOfView = {'horizontalFov': 60.0, 'verticalFov': 75.0};

    SphereLens lens(
      Map<String, dynamic> manifest, {
      int width = 300,
      int height = 400,
      int exif = 6,
    }) => SphereLens.fromSession(
      manifest,
      width: width,
      height: height,
      exifOrientation: exif,
    );

    test('uses the vertical FOV when the horizontal one is cropped', () {
      final fy = 200 / math.tan(37.5 * math.pi / 180);
      final cropped = lens({...fieldOfView, 'horizontalFov': 40.0});
      expect(cropped.fy, closeTo(fy, 1e-9));
      expect(cropped.fx, closeTo(fy, 1e-9));
      expect(lens(fieldOfView).fx, closeTo(150 / math.tan(math.pi / 6), 1e-9));
    });

    Map<String, dynamic> calibrated([Map<String, dynamic> extra = const {}]) =>
        {
          ...fieldOfView,
          'cameraCalibration': {
            'intrinsicCalibration': [3000.0, 3100.0, 2100.0, 1400.0, 0.0],
            'preCorrectionActiveArray': [0, 0, 4000, 3000],
            'distortion': [.1, .2, .3, .01, .02],
            'distortionCorrectionMode': 'unknown',
            ...extra,
          },
        };

    test('rotates and scales sensor intrinsics', () {
      final right = lens(calibrated());
      expect(right.fx, closeTo(310, 1e-9));
      expect(right.fy, closeTo(300, 1e-9));
      expect(right.cx, closeTo((3000 - 1 - 1400) / 10, 1e-9));
      expect(right.cy, closeTo(210, 1e-9));
      expect((right.p1, right.p2), (.02, -.01));

      final left = lens(calibrated(), exif: 8);
      expect(left.cx, closeTo(140, 1e-9));
      expect(left.cy, closeTo((4000 - 1 - 2100) / 10, 1e-9));
      expect((left.p1, left.p2), (-.02, .01));
    });

    test('replaces intrinsics that cannot be real', () {
      final centered = lens(
        calibrated({
          'intrinsicCalibration': [2766.0, 2766.0, 0.0, 0.0, 0.0],
        }),
      );
      expect((centered.cx, centered.cy), (149.95, 199.95));
      expect(centered.fx, closeTo(276.6, 1e-9));

      final byFieldOfView = lens(
        calibrated({
          'intrinsicCalibration': [0.0, 0.0, 0.0, 0.0, 0.0],
        }),
      );
      expect(byFieldOfView.fy, lens(fieldOfView).fy);
    });

    test('ignores distortion already corrected by the device', () {
      expect(lens(calibrated()).hasDistortion, isTrue);
      final corrected = lens(
        calibrated({'distortionCorrectionMode': 'HIGH_QUALITY'}),
      );
      expect(corrected.hasDistortion, isFalse);
    });

    test('undistort is the inverse of the lens distortion', () {
      const distorted = SphereLens(
        fx: 1,
        fy: 1,
        cx: 0,
        cy: 0,
        k1: .1,
        k2: -.02,
        p1: .001,
      );
      const x = .3, y = -.2;
      const r2 = x * x + y * y;
      const radial = 1 + .1 * r2 - .02 * r2 * r2;
      final result = undistort(
        distorted,
        x * radial + 2 * .001 * x * y,
        y * radial + .001 * (r2 + 2 * y * y),
      );
      expect(result.x, closeTo(x, 1e-6));
      expect(result.y, closeTo(y, 1e-6));
    });
  });

  test('panorama metadata keeps the JFIF header and the color profile', () {
    final jpeg = img.encodeJpg(img.Image(width: 16, height: 8));
    final profile = Uint8List.fromList([
      0xff, 0xe2, 0x00, 0x12, // APP2, 18 bytes
      ...'ICC_PROFILE\u0000'.codeUnits, 1, 1, 7, 9,
    ]);
    final result = addPanoramaMetadata(
      jpeg,
      width: 16,
      height: 8,
      colorProfile: profile,
    );
    expect(result.sublist(0, 4), [0xff, 0xd8, 0xff, 0xe0]);
    expect(SphereJpegMetadata.read(result).colorProfile, profile);
    expect(img.decodeJpg(result)!.width, 16);
  });

  group('refiner', () {
    final empty = SphereFeatures(Float32List(0), Uint8List(0));
    const lens = SphereLens(fx: 226, fy: 226, cx: 120, cy: 160);
    SphereRefinerFrame frame(double heading) => SphereRefinerFrame(
      rotation: cameraRotation(heading),
      lens: lens,
      features: empty,
    );

    test('only compares photos that overlap', () {
      final frames = [for (var i = 0; i < 8; i++) frame(i * 45)];
      expect(
        SpherePoseRefiner.overlappingPairs(frames, [
          for (final frame in frames) frame.rotation,
        ]),
        [(0, 1), (0, 7), for (var i = 1; i < 7; i++) (i, i + 1)],
      );
    });

    // Motorola edge 60 pro: each turn of the gyroscope falls 25° short.
    for (final drift in [.0, 25.0]) {
      test('aligns neighboring photos (heading drift: $drift°)', () {
        final directory = Directory.systemTemp.createTempSync('refiner');
        addTearDown(() => directory.deleteSync(recursive: true));
        final session = SyntheticSession.create(
          directory,
          headingDriftDegrees: drift,
        );
        final frames = [
          for (final (i, rotation) in session.sensor.indexed)
            _syntheticFrame('${directory.path}/photo_$i.jpg', rotation),
        ];
        final result = const SpherePoseRefiner().refine(
          frames,
          requestedMode: 'VISUAL_REFINEMENT',
        );
        expect(result.succeeded, isTrue);
        expect(result.focalScale, closeTo(1, .005));
        expect(result.report['pairs_accepted'], 12);
        // The whole panorama may still be tilted: the core levels the horizon
        // to the average of the sensors.
        expect(session.meanPairErrorDegrees(session.sensor), greaterThan(1.5));
        expect(session.meanPairErrorDegrees(result.rotations), lessThan(.05));
      });
    }

    test('ignores a pair that contradicts the others', () {
      final random = math.Random(3);
      final truth = [for (var i = 0; i < 3; i++) cameraRotation(i * 15)];
      final positions = [for (final _ in truth) <double>[]];
      final descriptors = [for (final _ in truth) <int>[]];
      void share(int from, int to, int count, {double wrongTurn = 0}) {
        final turn = SphereRotation.axisAngle(
          const SphereVector(0, 0, 1),
          wrongTurn * math.pi / 180,
        );
        for (var added = 0; added < count;) {
          final world = cameraRotation(
            (from + to) * 7.5 + random.nextDouble() * 30 - 15,
            random.nextDouble() * 50 - 25,
          ).rotate(const SphereVector(0, 0, -1));
          final a = truth[from].conjugate.rotate(world);
          final b = truth[to].conjugate.rotate(turn.rotate(world));
          if (!lens.sees(a) || !lens.sees(b)) continue;
          final descriptor = [for (var i = 0; i < 32; i++) random.nextInt(256)];
          for (final (frame, ray) in [(from, a), (to, b)]) {
            positions[frame].addAll([
              lens.cx - lens.fx * ray.x / ray.z,
              lens.cy + lens.fy * ray.y / ray.z,
            ]);
            descriptors[frame].addAll(descriptor);
          }
          added++;
        }
      }

      share(0, 1, 60);
      share(1, 2, 60);
      share(0, 2, 15, wrongTurn: 10);
      final result = const SpherePoseRefiner().refine([
        for (final (i, rotation) in truth.indexed)
          SphereRefinerFrame(
            // The sensor is off by a degree, so there is something to refine.
            rotation: i == 1 ? cameraRotation(16) : rotation,
            lens: lens,
            features: SphereFeatures(
              Float32List.fromList(positions[i]),
              Uint8List.fromList(descriptors[i]),
            ),
          ),
      ], requestedMode: 'VISUAL_REFINEMENT');
      expect(result.report['pairs_accepted'], 2);
      final relative = result.rotations[2].conjugate * result.rotations[0];
      final error = relative.angleTo(truth[2].conjugate * truth[0]);
      expect(error * 180 / math.pi, lessThan(.05));
    });

    test('falls back to the sensor without usable features', () {
      final frames = [frame(0), frame(20)];
      final result = const SpherePoseRefiner().refine(
        frames,
        requestedMode: 'VISUAL_REFINEMENT',
      );
      expect(result.succeeded, isFalse);
      expect(result.focalScale, 1);
      expect(result.rotations, [frames[0].rotation, frames[1].rotation]);
      expect(result.report['fallback_reason'], 'no_pair_accepted');
    });
  });
}
