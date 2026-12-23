import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';

import '../../../core/isolates/processing_isolate.dart';
import '../../capture/models/session_metadata.dart';
import '../models/stitching_models.dart';

class EquirectangularStitchingException implements Exception {
  const EquirectangularStitchingException(this.message);

  final String message;

  @override
  String toString() => message;
}

class EquirectangularStitchingService {
  EquirectangularStitchingService({
    ProcessingIsolate? processingIsolate,
    HttpClient? httpClient,
  }) : _processingIsolate = processingIsolate ?? const ProcessingIsolate(),
       _httpClient = httpClient ?? HttpClient();

  final ProcessingIsolate _processingIsolate;
  final HttpClient _httpClient;

  Future<EquirectangularStitchOutcome> stitch({
    required String sessionDirectoryPath,
    required SessionMetadata metadata,
    required String outputPath,
    EquirectangularExportConfig config = const EquirectangularExportConfig(),
    OpenCvLocalStitchRunner? openCvRunner,
    Map<String, String>? remoteHeaders,
  }) async {
    if (config.mode == StitchingExecutionMode.remoteBackend) {
      final endpoint = config.remoteEndpointUri;
      if (endpoint == null) {
        throw const EquirectangularStitchingException(
          'remoteEndpointUri is required when StitchingExecutionMode.remoteBackend is selected.',
        );
      }
      final remote = await uploadForRemoteStitching(
        sessionDirectoryPath: sessionDirectoryPath,
        metadata: metadata,
        endpointUri: endpoint,
        outputPath: outputPath,
        config: config,
        headers: remoteHeaders,
      );
      return EquirectangularStitchOutcome(
        outputPath: remote.outputPath,
        width: remote.width,
        height: remote.height,
        coverageFraction: 1.0,
        usedFrameCount: metadata.frames.length,
        engine: 'remote_backend',
      );
    }

    return stitchLocally(
      metadata: metadata,
      outputPath: outputPath,
      config: config,
      openCvRunner: openCvRunner,
    );
  }

  Future<EquirectangularStitchOutcome> stitchLocally({
    required SessionMetadata metadata,
    required String outputPath,
    EquirectangularExportConfig config = const EquirectangularExportConfig(),
    OpenCvLocalStitchRunner? openCvRunner,
  }) {
    if (metadata.frames.isEmpty) {
      throw const EquirectangularStitchingException(
        'Cannot stitch a session without captured frames.',
      );
    }
    return _processingIsolate.stitchEquirectangular(
      EquirectangularStitchRequest(
        frames: metadata.frames,
        outputPath: outputPath,
        width: config.width,
        height: config.height,
        jpegQuality: config.jpegQuality,
      ),
      openCvRunner: openCvRunner,
    );
  }

  Future<RemoteStitchUploadResult> uploadForRemoteStitching({
    required String sessionDirectoryPath,
    required SessionMetadata metadata,
    required Uri endpointUri,
    required String outputPath,
    EquirectangularExportConfig config = const EquirectangularExportConfig(),
    Map<String, String>? headers,
    Duration connectTimeout = const Duration(seconds: 20),
    Duration responseTimeout = const Duration(minutes: 4),
  }) async {
    if (metadata.frames.isEmpty) {
      throw const EquirectangularStitchingException(
        'Cannot upload a session without captured frames.',
      );
    }

    final metadataFile = File(
      '$sessionDirectoryPath/${SessionMetadata.fileName}',
    );
    final metadataBytes = await metadataFile.exists()
        ? await metadataFile.readAsBytes()
        : Uint8List.fromList(utf8.encode(jsonEncode(metadata.toJson())));

    final boundary = 'Sphere360Stitch-${DateTime.now().microsecondsSinceEpoch}';
    final bodyBuilder = BytesBuilder(copy: false);

    void appendField(String name, String value) {
      bodyBuilder.add(
        utf8.encode(
          '--$boundary\r\n'
          'Content-Disposition: form-data; name="$name"\r\n\r\n'
          '$value\r\n',
        ),
      );
    }

    void appendFile({
      required String fieldName,
      required String filename,
      required String contentType,
      required Uint8List bytes,
    }) {
      bodyBuilder.add(
        utf8.encode(
          '--$boundary\r\n'
          'Content-Disposition: form-data; name="$fieldName"; filename="$filename"\r\n'
          'Content-Type: $contentType\r\n\r\n',
        ),
      );
      bodyBuilder.add(bytes);
      bodyBuilder.add(const [13, 10]);
    }

    appendField('session_id', metadata.sessionId);
    appendField('target_width', config.width.toString());
    appendField('target_height', config.height.toString());
    appendFile(
      fieldName: 'session_metadata',
      filename: SessionMetadata.fileName,
      contentType: 'application/json',
      bytes: metadataBytes,
    );

    for (final frame in metadata.frames) {
      final file = File(frame.filePath);
      if (!await file.exists()) {
        throw EquirectangularStitchingException(
          'Missing frame file for upload: ${frame.filePath}',
        );
      }
      final filename = file.uri.pathSegments.isNotEmpty
          ? file.uri.pathSegments.last
          : '${frame.id}.jpg';
      appendFile(
        fieldName: 'frames',
        filename: filename,
        contentType: 'image/jpeg',
        bytes: await file.readAsBytes(),
      );
    }

    bodyBuilder.add(utf8.encode('--$boundary--\r\n'));
    final payloadBytes = bodyBuilder.takeBytes();

    final request = await _httpClient
        .postUrl(endpointUri)
        .timeout(connectTimeout);
    request.headers
      ..set(
        HttpHeaders.contentTypeHeader,
        'multipart/form-data; boundary=$boundary',
      )
      ..set(HttpHeaders.acceptHeader, 'application/json, image/jpeg')
      ..set(HttpHeaders.contentLengthHeader, payloadBytes.length);
    headers?.forEach(request.headers.set);

    request.add(payloadBytes);
    final response = await request.close().timeout(responseTimeout);

    final responseBytesBuilder = BytesBuilder(copy: false);
    await for (final chunk in response) {
      responseBytesBuilder.add(chunk);
    }
    final responseBytes = responseBytesBuilder.takeBytes();

    if (response.statusCode != HttpStatus.ok) {
      final detail = utf8.decode(responseBytes, allowMalformed: true);
      throw EquirectangularStitchingException(
        'Remote stitching failed with HTTP ${response.statusCode}: '
        '${detail.substring(0, detail.length.clamp(0, 400))}',
      );
    }

    Uint8List panoramaBytes;
    String? remoteJobId;
    var responseMetadata = const <String, dynamic>{};

    final contentType = response.headers.contentType?.mimeType ?? '';
    if (contentType == 'image/jpeg' || contentType == 'image/png') {
      panoramaBytes = responseBytes;
    } else {
      final decoded = jsonDecode(utf8.decode(responseBytes));
      if (decoded is! Map) {
        throw const EquirectangularStitchingException(
          'Invalid JSON payload returned by remote stitching backend.',
        );
      }
      final encodedImage =
          (decoded['panorama_base64'] ?? decoded['image_base64']) as String?;
      if (encodedImage == null || encodedImage.isEmpty) {
        throw const EquirectangularStitchingException(
          'Remote stitching response missing panorama_base64/image_base64.',
        );
      }
      panoramaBytes = base64Decode(encodedImage);
      remoteJobId = decoded['job_id'] as String?;
      if (decoded['metadata'] is Map) {
        responseMetadata = Map<String, dynamic>.from(
          decoded['metadata'] as Map,
        );
      }
    }

    final outputFile = File(outputPath);
    await outputFile.parent.create(recursive: true);
    final tempFile = File('$outputPath.tmp');
    await tempFile.writeAsBytes(panoramaBytes, flush: true);
    await tempFile.rename(outputFile.path);

    return RemoteStitchUploadResult(
      outputPath: outputFile.path,
      width: config.width,
      height: config.height,
      remoteJobId: remoteJobId,
      metadata: responseMetadata,
    );
  }
}
