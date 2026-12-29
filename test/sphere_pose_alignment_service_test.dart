import 'dart:convert';
import 'dart:io';

import 'package:flutter/services.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:sphere_360/src/capture/alignment/sphere_pose_alignment_service.dart';
import 'package:sphere_360/src/capture/alignment/sphere_rotation.dart';
import 'package:sphere_360/src/capture/services/sphere_panorama_service.dart';

import 'support/synthetic_session.dart';

void main() {
  TestWidgetsFlutterBinding.ensureInitialized();

  late Directory directory;
  setUp(() => directory = Directory.systemTemp.createTempSync('alignment'));
  tearDown(() => directory.deleteSync(recursive: true));

  for (final sideways in [false, true]) {
    test(
      'recovers known poses with OpenCV (EXIF rotated: $sideways)',
      () async {
        final session = SyntheticSession.create(
          directory,
          storedSideways: sideways,
        );
        final manifest = File('${directory.path}/session.json');
        final manifestBefore = manifest.readAsStringSync();

        final result = await const SpherePoseAlignmentService().align(
          directory.path,
        );

        printOnFailure('${result.report}');
        expect(result.applied, isTrue);
        final aligned = [
          for (final q in result.orientations!)
            SphereRotation(q![0], q[1], q[2], q[3]),
        ];
        final before = session.meanErrorDegrees(session.sensor);
        final after = session.meanErrorDegrees(aligned);
        // ignore: avoid_print
        print(
          'pose error ${before.toStringAsFixed(3)}° -> '
          '${after.toStringAsFixed(3)}°, ${result.report}',
        );
        expect(after, lessThan(before * .6));
        expect(manifest.readAsStringSync(), manifestBefore);
        final report = File(
          '${directory.path}/${SpherePoseAlignmentService.reportFileName}',
        );
        expect(jsonDecode(report.readAsStringSync())['status'], 'SUCCESS');
      },
    );
  }

  test('reports a fallback instead of throwing', () async {
    final result = await const SpherePoseAlignmentService().align(
      directory.path,
    );
    expect(result.applied, isFalse);
    expect(result.report['status'], 'FALLBACK');
  });

  group('SpherePanoramaService', () {
    const channel = MethodChannel('sphere_360');
    Map<Object?, Object?>? arguments;
    setUp(() {
      TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger
          .setMockMethodCallHandler(channel, (call) async {
            arguments = call.arguments as Map;
            return {
              'path': 'p',
              'width': 2,
              'height': 1,
              'coveragePercent': 1.0,
              'reportPath': 'r',
            };
          });
    });
    tearDown(
      () => TestDefaultBinaryMessengerBinding.instance.defaultBinaryMessenger
          .setMockMethodCallHandler(channel, null),
    );

    test('keeps native refinement unless Dart alignment is enabled', () async {
      await SpherePanoramaService().generate(sessionDirectory: 'd');
      expect(arguments!['poseRefinement'], 'VISUAL_REFINEMENT');
      expect(arguments!.containsKey('alignedOrientations'), isFalse);
    });

    test('sends aligned poses and disables native refinement', () async {
      final poses = [
        [1.0, 0.0, 0.0, 0.0],
        null,
      ];
      await SpherePanoramaService(
        useDartAlignment: true,
        alignmentService: _FakeAlignment(poses),
      ).generate(sessionDirectory: 'd');
      expect(arguments!['poseRefinement'], 'DISABLED');
      expect(arguments!['alignedOrientations'], poses);
    });
  });
}

class _FakeAlignment extends SpherePoseAlignmentService {
  const _FakeAlignment(this.poses);

  final List<List<double>?> poses;

  @override
  Future<SpherePoseAlignment> align(String sessionDirectory) async =>
      SpherePoseAlignment(orientations: poses, report: const {});
}
