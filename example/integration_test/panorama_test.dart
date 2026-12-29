import 'dart:convert';
import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:integration_test/integration_test.dart';
import 'package:sphere_360/sphere_360.dart';

import '../../test/support/synthetic_session.dart';

/// Stitches known scenes on this device and compares them with the truth.
void main() {
  IntegrationTestWidgetsFlutterBinding.ensureInitialized();

  Future<double> stitch(SyntheticSession session, String refinement) async {
    final watch = Stopwatch()..start();
    final result = await SpherePanoramaService().generate(
      sessionDirectory: session.directory.path,
      poseRefinement: refinement,
    );
    final milliseconds = watch.elapsedMilliseconds;
    final error = session.panoramaError(result.path);
    final report = jsonDecode(File(result.reportPath).readAsStringSync());
    // ignore: avoid_print
    print(
      'RESULT ${Platform.operatingSystem} $refinement '
      'error=${error.toStringAsFixed(2)} ms=$milliseconds '
      'coverage=${result.coveragePercent.toStringAsFixed(2)} '
      'pose=${report['pose_refinement']['status']}',
    );
    return error;
  }

  test('refined poses improve the panorama', () async {
    final directory = Directory.systemTemp.createTempSync('panorama');
    addTearDown(() => directory.deleteSync(recursive: true));
    final session = SyntheticSession.create(directory);

    final sensorError = await stitch(session, 'DISABLED');
    final refinedError = await stitch(session, 'VISUAL_REFINEMENT');
    expect(refinedError, lessThan(sensorError * .8));
  }, timeout: const Timeout(Duration(minutes: 5)));
}
