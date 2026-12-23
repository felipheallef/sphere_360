import 'dart:convert';
import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:flutter/widgets.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:image/image.dart' as img;
import 'package:panorama_viewer/panorama_viewer.dart';
import 'package:sphere_360/sphere_360.dart';
import 'package:vector_math/vector_math_64.dart';

class _DirectHttpOverrides extends HttpOverrides {}

Uint8List _makeSolidJpeg(int width, int height, int r, int g, int b) {
  final image = img.Image(width: width, height: height);
  img.fill(image, color: img.ColorRgb8(r, g, b));
  return Uint8List.fromList(img.encodeJpg(image, quality: 92));
}

void main() {
  group('EquirectangularStitchingService', () {
    late Directory tempDir;

    setUp(() async {
      tempDir = await Directory.systemTemp.createTemp('sphere_stitch_test_');
    });

    tearDown(() async {
      if (await tempDir.exists()) {
        await tempDir.delete(recursive: true);
      }
    });

    test('stitches frames locally in an Isolate into a 2:1 equirectangular JPEG', () async {
      final framePath = '${tempDir.path}/frame_001.jpg';
      await File(framePath).writeAsBytes(_makeSolidJpeg(64, 64, 30, 180, 90));

      final metadata = SessionMetadata(
        sessionId: 'local_test',
        createdAtMs: 1700000000000,
        frames: [
          FramePoseMetadata.fromQuaternion(
            id: 'ring_0_0',
            filePath: framePath,
            quaternion: Quaternion.identity(),
            fov: const FrameFovData(horizontalDeg: 90.0, verticalDeg: 90.0),
            timestampMs: 1700000000000,
          ),
        ],
      );

      final outputPath = '${tempDir.path}/panorama_local.jpg';
      final service = EquirectangularStitchingService();
      final outcome = await service.stitchLocally(
        metadata: metadata,
        outputPath: outputPath,
        config: const EquirectangularExportConfig(width: 128, height: 64),
      );

      expect(outcome.width, 128);
      expect(outcome.height, 64);
      expect(outcome.usedFrameCount, 1);
      expect(outcome.coverageFraction, greaterThan(0.05));
      expect(File(outputPath).existsSync(), isTrue);

      final decoded = img.decodeImage(await File(outputPath).readAsBytes());
      expect(decoded, isNotNull);
      expect(decoded!.width, 128);
      expect(decoded.height, 64);
    });

    test('uploads frames and session_metadata.json for remote 2K export', () async {
      await HttpOverrides.runWithHttpOverrides(() async {
        final framePath = '${tempDir.path}/frame_001.jpg';
        await File(framePath).writeAsBytes(_makeSolidJpeg(32, 32, 10, 20, 30));

        final metadata = SessionMetadata(
          sessionId: 'remote_test',
          createdAtMs: 1700000000000,
          frames: [
            FramePoseMetadata.fromQuaternion(
              id: 'ring_0_0',
              filePath: framePath,
              quaternion: Quaternion.identity(),
              fov: const FrameFovData(horizontalDeg: 90.0, verticalDeg: 70.0),
              timestampMs: 1700000000000,
            ),
          ],
        );

        await CapturePersistenceIsolate().writeSessionMetadata(
          sessionDirectoryPath: tempDir.path,
          metadata: metadata,
        );

        var receivedBody = '';
        final server = await HttpServer.bind(InternetAddress.loopbackIPv4, 0);
        addTearDown(() => server.close(force: true));

        final serverPanoBytes = _makeSolidJpeg(64, 32, 200, 100, 50);
        server.listen((request) async {
          final bytes = await request.fold<List<int>>(
            <int>[],
            (acc, chunk) => acc..addAll(chunk),
          );
          receivedBody = utf8.decode(bytes, allowMalformed: true);
          request.response
            ..statusCode = HttpStatus.ok
            ..headers.contentType = ContentType.json
            ..write(
              jsonEncode({
                'job_id': 'job_123',
                'panorama_base64': base64Encode(serverPanoBytes),
                'metadata': {'engine': 'cloud_2k'},
              }),
            );
          await request.response.close();
        });

        final outputPath = '${tempDir.path}/panorama_remote.jpg';
        final service = EquirectangularStitchingService();
        final result = await service.uploadForRemoteStitching(
          sessionDirectoryPath: tempDir.path,
          metadata: metadata,
          endpointUri: Uri.parse('http://127.0.0.1:${server.port}/stitch'),
          outputPath: outputPath,
        );

        expect(result.width, 2048);
        expect(result.height, 1024);
        expect(result.remoteJobId, 'job_123');
        expect(File(outputPath).existsSync(), isTrue);
        expect(receivedBody, contains('name="session_metadata"'));
        expect(receivedBody, contains('name="frames"'));
        expect(receivedBody, contains('remote_test'));
      }, _DirectHttpOverrides());
    });
  });

  group('RectilinearAiEditService', () {
    late Directory tempDir;

    setUp(() async {
      tempDir = await Directory.systemTemp.createTemp('sphere_rect_ai_test_');
    });

    tearDown(() async {
      if (await tempDir.exists()) {
        await tempDir.delete(recursive: true);
      }
    });

    test('extracts rectilinear viewport and blends edited patch back into 2:1 sphere', () async {
      final sourcePath = '${tempDir.path}/base_sphere.jpg';
      final editedPath = '${tempDir.path}/edited_sphere.jpg';
      await File(sourcePath).writeAsBytes(_makeSolidJpeg(256, 128, 20, 40, 220));

      final aiService = RectilinearAiEditService();
      final nadirSpec = const RectilinearViewportSpec(
        id: 'nadir',
        yawRad: 0.0,
        pitchRad: -math.pi / 2.0,
        fovDeg: 90.0,
        width: 96,
        height: 96,
      );

      final result = await aiService.editViewportsAndBlendBack(
        equirectangularPath: sourcePath,
        outputPath: editedPath,
        specs: [nadirSpec],
        prompt: 'Clean tripod from nadir floor',
        targetWidth: 256,
        targetHeight: 128,
        editor: (viewportBytes, spec, prompt) async {
          final decoded = img.decodeImage(viewportBytes);
          expect(decoded, isNotNull);
          expect(decoded!.width, 96);
          expect(decoded.height, 96);
          return _makeSolidJpeg(96, 96, 220, 30, 30);
        },
      );

      expect(File(result.editedPanoramaPath).existsSync(), isTrue);
      final blended = img.decodeImage(await File(editedPath).readAsBytes())!;
      final zenithPixel = blended.getPixel(128, 4);
      final nadirPixel = blended.getPixel(128, 124);

      expect(zenithPixel.b, greaterThan(180));
      expect(zenithPixel.r, lessThan(60));
      expect(nadirPixel.r, greaterThan(180));
      expect(nadirPixel.b, lessThan(60));
    });
  });

  group('EquirectangularPanoramaViewer and SpatialHudPainter', () {
    test('enforces 2048x1024 default texture cap via ResizeImage', () {
      final base = MemoryImage(_makeSolidJpeg(64, 32, 10, 10, 10));
      final capped = EquirectangularPanoramaViewer.capTextureProvider(base);
      expect(capped, isA<ResizeImage>());
      final resized = capped as ResizeImage;
      expect(resized.width, 2048);
      expect(resized.height, 1024);
    });

    testWidgets('renders PanoramaViewer and SpatialHudPainter without errors', (
      tester,
    ) async {
      final provider = MemoryImage(_makeSolidJpeg(64, 32, 100, 150, 200));
      final hudNotifier = ValueNotifier<SpatialCaptureHudState>(
        SpatialCaptureHudState(
          grid: SphericalGrid.standardRings(),
          orientation: Quaternion.identity(),
          evaluation: const AutoShutterEvaluation(
            status: AutoShutterStatus.stabilizing,
            shouldFire: false,
            stabilizationProgress: 0.5,
          ),
          horizontalFovDeg: 84.0,
          verticalFovDeg: 66.0,
          exposureLocked: true,
          focusLocked: true,
          pendingWrites: 0,
        ),
      );
      addTearDown(hudNotifier.dispose);

      await tester.pumpWidget(
        Directionality(
          textDirection: TextDirection.ltr,
          child: Stack(
            children: [
              EquirectangularPanoramaViewer(image: provider),
              CustomPaint(
                size: const Size(300, 500),
                painter: SpatialHudPainter(stateListenable: hudNotifier),
              ),
            ],
          ),
        ),
      );

      expect(find.byType(PanoramaViewer), findsOneWidget);
      expect(find.byType(CustomPaint), findsWidgets);
    });
  });
}
