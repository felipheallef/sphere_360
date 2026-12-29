import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:image/image.dart' as img;
import 'package:sphere_360/sphere_360.dart';

import 'support/synthetic_session.dart';

void main() {
  late Directory directory;
  setUp(() => directory = Directory.systemTemp.createTempSync('panorama'));
  tearDown(() => directory.deleteSync(recursive: true));

  Future<SpherePanoramaResult> generate(String refinement) =>
      SpherePanoramaService().generate(
        sessionDirectory: directory.path,
        poseRefinement: refinement,
      );

  Map<String, dynamic> reportOf(SpherePanoramaResult result) =>
      jsonDecode(File(result.reportPath).readAsStringSync())
          as Map<String, dynamic>;

  for (final sideways in [false, true]) {
    test('refined poses improve the panorama (sideways: $sideways)', () async {
      final session = SyntheticSession.create(
        directory,
        storedSideways: sideways,
      );
      final sensorError = session.panoramaError(
        (await generate('DISABLED')).path,
      );
      final result = await generate('VISUAL_REFINEMENT');
      final refinedError = session.panoramaError(result.path);
      printOnFailure('$sensorError -> $refinedError');

      expect(refinedError, lessThan(sensorError * .5));
      final pose = reportOf(result)['pose_refinement'] as Map;
      expect(pose['status'], 'SUCCESS');
      expect(
        pose['mean_reprojection_error_after_px'],
        lessThan(pose['mean_reprojection_error_before_px'] as num),
      );
    });
  }

  // Redmi 23129RA5FL reports the right focal length but a (0, 0) center.
  test('stitches when the device reports no optical center', () async {
    const longEdge = 640 / 2 / .7093; // 640 px across syntheticVerticalFov.
    final session = SyntheticSession.create(
      directory,
      calibration: const {
        'intrinsicCalibration': [longEdge, longEdge, 0, 0, 0],
        'preCorrectionActiveArray': [0, 0, 640, 480],
      },
    );
    final result = await generate('VISUAL_REFINEMENT');
    final error = session.panoramaError(result.path);
    printOnFailure('error $error');
    expect(error, lessThan(12));
    expect(reportOf(result)['pose_refinement']['status'], 'SUCCESS');
  });

  test('writes a 4K 360° JPEG and reports ordered progress', () async {
    SyntheticSession.create(directory, photos: 8, sensorErrorDegrees: 0);
    final events = <Map<String, dynamic>>[];
    final subscription = SpherePanoramaService().progressEvents.listen(
      events.add,
    );
    addTearDown(subscription.cancel);

    final result = await generate('DISABLED');
    final jpeg = File(result.path).readAsBytesSync();
    final size = img.JpegDecoder().startDecode(jpeg)!;
    expect((size.width, size.height), (4096, 2048));
    expect(
      latin1.decode(jpeg.sublist(0, 2000)),
      contains('GPano:ProjectionType="equirectangular"'),
    );
    expect(result.coveragePercent, inInclusiveRange(30, 60));
    expect(reportOf(result)['pose_refinement']['status'], 'DISABLED');

    final progress = [for (final event in events) event['progress'] as double];
    expect(progress, [...progress]..sort());
    expect(events.last, {'stage': 'done', 'progress': 1.0});
  });

  test('evens out exposure differences between photos', () async {
    SyntheticSession.create(
      directory,
      sensorErrorDegrees: 0,
      exposures: [1, .8],
    );
    final gains =
        (reportOf(await generate('DISABLED'))['exposureGains'] as List)
            .cast<double>();
    for (var i = 0; i < gains.length; i += 2) {
      expect(gains[i + 1], greaterThan(gains[i] * 1.2));
    }
  });

  test('keeps the previous panorama when generation fails', () async {
    SyntheticSession.create(directory, photos: 2);
    final panorama = File('${directory.path}/panorama.jpg')
      ..writeAsStringSync('previous');
    File('${directory.path}/photo_1.jpg').writeAsStringSync('not a JPEG');

    await expectLater(generate('DISABLED'), throwsFormatException);
    expect(panorama.readAsStringSync(), 'previous');
    expect(
      directory.listSync().where((file) => file.path.endsWith('.tmp')),
      isEmpty,
    );
  });

  test('skips photos without orientation and rejects empty sessions', () async {
    SyntheticSession.create(directory, photos: 2);
    final file = File('${directory.path}/session.json');
    final manifest = jsonDecode(file.readAsStringSync()) as Map;
    final frames = manifest['frames'] as List;
    (frames[0] as Map)['orientation'] = null;
    file.writeAsStringSync(jsonEncode(manifest));
    expect(reportOf(await generate('DISABLED'))['photosProcessed'], 1);

    (frames[1] as Map)['orientation'] = null;
    file.writeAsStringSync(jsonEncode(manifest));
    await expectLater(generate('DISABLED'), throwsFormatException);
  });

  test('finds photos after the session folder moved', () async {
    SyntheticSession.create(directory, photos: 2);
    final file = File('${directory.path}/session.json');
    file.writeAsStringSync(
      file.readAsStringSync().replaceAll(directory.path, '/old/container'),
    );
    expect(reportOf(await generate('DISABLED'))['photosProcessed'], 2);
  });

  test('straight photo of the front lands at the center', () async {
    // A left/right mark checks that the panorama is not mirrored.
    final photo = img.Image(width: 480, height: 640);
    img.fill(photo, color: img.ColorRgb8(128, 128, 128));
    img.fillRect(
      photo,
      x1: 360,
      y1: 300,
      x2: 420,
      y2: 340,
      color: img.ColorRgb8(255, 0, 0),
    );
    File('${directory.path}/a.jpg').writeAsBytesSync(img.encodeJpg(photo));
    final q = cameraRotation(-90); // Looks along +X, longitude 0.
    File('${directory.path}/session.json').writeAsStringSync(
      jsonEncode({
        'horizontalFov': syntheticHorizontalFov,
        'verticalFov': syntheticVerticalFov,
        'frames': [
          {
            'path': 'a.jpg',
            'orientation': {'w': q.w, 'x': q.x, 'y': q.y, 'z': q.z},
          },
        ],
      }),
    );
    final result = await generate('DISABLED');
    final panorama = img.decodeJpg(File(result.path).readAsBytesSync())!;
    final focal = 240 / math.tan(syntheticHorizontalFov * math.pi / 360);
    final offset = math.atan(150 / focal) / (2 * math.pi) * 4096;
    final marked = panorama.getPixel(2048 + offset.round(), 1024);
    final opposite = panorama.getPixel(2048 - offset.round(), 1024);
    expect(marked.r - marked.g, greaterThan(150));
    expect((opposite.r - opposite.g).abs(), lessThan(20));
  });
}
