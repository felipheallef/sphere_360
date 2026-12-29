import 'dart:convert';
import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:integration_test/integration_test.dart';
import 'package:sphere_360/sphere_360.dart';

import '../../test/support/synthetic_session.dart';

/// Runs the Dart alignment and the real native stitcher on this device.
void main() {
  IntegrationTestWidgetsFlutterBinding.ensureInitialized();

  test('aligned poses improve the native panorama', () async {
    final directory = Directory.systemTemp.createTempSync('alignment');
    addTearDown(() => directory.deleteSync(recursive: true));
    final session = SyntheticSession.create(directory);

    Future<double> stitch({required bool aligned}) async {
      final result = await SpherePanoramaService(useDartAlignment: aligned)
          .generate(sessionDirectory: directory.path);
      final report = jsonDecode(File(result.reportPath).readAsStringSync());
      expect(report['dartAlignment'], aligned);
      // ignore: avoid_print
      print('aligned=$aligned native refiner: ${report['pose_refinement']}');
      return session.panoramaError(result.path);
    }

    final sensorError = await stitch(aligned: false);
    final alignedError = await stitch(aligned: true);
    // ignore: avoid_print
    print(
      '${Platform.operatingSystem}: panorama error '
      '${sensorError.toStringAsFixed(2)} -> ${alignedError.toStringAsFixed(2)}',
    );
    expect(alignedError, lessThan(sensorError * .8));
  }, timeout: const Timeout(Duration(minutes: 5)));
}
