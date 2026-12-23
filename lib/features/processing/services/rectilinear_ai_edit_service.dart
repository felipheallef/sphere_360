import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';

import '../../../core/isolates/processing_isolate.dart';
import '../models/stitching_models.dart';

typedef RectilinearViewportEditor =
    Future<Uint8List> Function(
      Uint8List viewportJpegBytes,
      RectilinearViewportSpec spec,
      String prompt,
    );

class RectilinearAiEditException implements Exception {
  const RectilinearAiEditException(this.message);

  final String message;

  @override
  String toString() => message;
}

class RectilinearAiEditService {
  RectilinearAiEditService({
    ProcessingIsolate? processingIsolate,
    HttpClient? httpClient,
  }) : _processingIsolate = processingIsolate ?? const ProcessingIsolate(),
       _httpClient = httpClient ?? HttpClient();

  final ProcessingIsolate _processingIsolate;
  final HttpClient _httpClient;

  Future<Map<String, Uint8List>> extractViewports({
    required String equirectangularPath,
    required List<RectilinearViewportSpec> specs,
    int jpegQuality = 94,
  }) async {
    final source = File(equirectangularPath);
    if (!await source.exists()) {
      throw RectilinearAiEditException(
        'Equirectangular panorama not found: $equirectangularPath',
      );
    }
    final bytes = await source.readAsBytes();
    final extracted = <String, Uint8List>{};
    for (final spec in specs) {
      extracted[spec.id] = await _processingIsolate.extractRectilinearViewport(
        equirectangularJpegBytes: bytes,
        spec: spec,
        jpegQuality: jpegQuality,
      );
    }
    return extracted;
  }

  Future<RectilinearAiEditResult> editViewportsAndBlendBack({
    required String equirectangularPath,
    required String outputPath,
    required List<RectilinearViewportSpec> specs,
    required String prompt,
    required RectilinearViewportEditor editor,
    double featherFraction = 0.12,
    int targetWidth = 2048,
    int targetHeight = 1024,
    int jpegQuality = 94,
  }) async {
    if (specs.isEmpty) {
      throw const RectilinearAiEditException(
        'At least one RectilinearViewportSpec must be provided.',
      );
    }
    final source = File(equirectangularPath);
    if (!await source.exists()) {
      throw RectilinearAiEditException(
        'Equirectangular panorama not found: $equirectangularPath',
      );
    }

    var workingEquirectangularBytes = await source.readAsBytes();

    for (final spec in specs) {
      final rectilinearBytes = await _processingIsolate
          .extractRectilinearViewport(
            equirectangularJpegBytes: workingEquirectangularBytes,
            spec: spec,
            jpegQuality: jpegQuality,
          );

      final editedRectilinearBytes = await editor(
        rectilinearBytes,
        spec,
        prompt,
      );

      workingEquirectangularBytes = await _processingIsolate
          .blendRectilinearBack(
            equirectangularJpegBytes: workingEquirectangularBytes,
            editedViewportJpegBytes: editedRectilinearBytes,
            spec: spec,
            featherFraction: featherFraction,
            jpegQuality: jpegQuality,
          );
    }

    final outputFile = File(outputPath);
    await outputFile.parent.create(recursive: true);
    final tempFile = File('$outputPath.tmp');
    await tempFile.writeAsBytes(workingEquirectangularBytes, flush: true);
    await tempFile.rename(outputFile.path);

    return RectilinearAiEditResult(
      originalPath: equirectangularPath,
      editedPanoramaPath: outputFile.path,
      editedViewports: List<RectilinearViewportSpec>.unmodifiable(specs),
      width: targetWidth,
      height: targetHeight,
    );
  }

  RectilinearViewportEditor createHttpEditor({
    required Uri endpointUri,
    Map<String, String>? headers,
    Duration timeout = const Duration(minutes: 3),
  }) {
    return (
      Uint8List viewportJpegBytes,
      RectilinearViewportSpec spec,
      String prompt,
    ) async {
      final boundary =
          'Sphere360RectEdit-${DateTime.now().microsecondsSinceEpoch}';
      final builder = BytesBuilder(copy: false);

      void addField(String name, String value) {
        builder.add(
          utf8.encode(
            '--$boundary\r\n'
            'Content-Disposition: form-data; name="$name"\r\n\r\n'
            '$value\r\n',
          ),
        );
      }

      addField('viewport_id', spec.id);
      addField('prompt', prompt);
      addField('fov_deg', spec.fovDeg.toStringAsFixed(2));
      builder.add(
        utf8.encode(
          '--$boundary\r\n'
          'Content-Disposition: form-data; name="image"; filename="${spec.id}.jpg"\r\n'
          'Content-Type: image/jpeg\r\n\r\n',
        ),
      );
      builder.add(viewportJpegBytes);
      builder.add(utf8.encode('\r\n--$boundary--\r\n'));
      final payload = builder.takeBytes();

      final request = await _httpClient.postUrl(endpointUri).timeout(timeout);
      request.headers
        ..set(
          HttpHeaders.contentTypeHeader,
          'multipart/form-data; boundary=$boundary',
        )
        ..set(HttpHeaders.acceptHeader, 'application/json, image/jpeg')
        ..set(HttpHeaders.contentLengthHeader, payload.length);
      headers?.forEach(request.headers.set);
      request.add(payload);

      final response = await request.close().timeout(timeout);
      final responseBytes = BytesBuilder(copy: false);
      await for (final chunk in response) {
        responseBytes.add(chunk);
      }
      final data = responseBytes.takeBytes();

      if (response.statusCode != HttpStatus.ok) {
        throw RectilinearAiEditException(
          'AI viewport editor failed with HTTP ${response.statusCode}.',
        );
      }

      final mime = response.headers.contentType?.mimeType ?? '';
      if (mime == 'image/jpeg' || mime == 'image/png') {
        return data;
      }

      final decoded = jsonDecode(utf8.decode(data));
      if (decoded is! Map || decoded['image_base64'] is! String) {
        throw const RectilinearAiEditException(
          'AI viewport response did not contain image_base64.',
        );
      }
      return base64Decode(decoded['image_base64'] as String);
    };
  }
}
