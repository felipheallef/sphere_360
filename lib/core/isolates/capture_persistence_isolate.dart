import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:isolate';
import 'dart:typed_data';

import 'package:image/image.dart' as img;

import '../../features/capture/models/session_metadata.dart';

class FramePersistRequest {
  const FramePersistRequest({
    required this.sourcePath,
    required this.destinationPath,
    this.jpegQuality = 92,
    this.maxLongEdge,
    this.reencode = false,
    this.deleteSource = false,
    this.maxFileSizeBytes,
    this.minAdaptiveJpegQuality = 72,
  });

  final String sourcePath;
  final String destinationPath;
  final int jpegQuality;
  final int? maxLongEdge;
  final bool reencode;
  final bool deleteSource;
  final int? maxFileSizeBytes;
  final int minAdaptiveJpegQuality;
}

class FramePersistResult {
  const FramePersistResult({
    required this.destinationPath,
    required this.byteLength,
    this.width,
    this.height,
  });

  final String destinationPath;
  final int byteLength;
  final int? width;
  final int? height;
}

class CapturePersistenceIsolate {
  Future<void> _serialQueue = Future<void>.value();

  Future<FramePersistResult> persistFrame(FramePersistRequest request) {
    return _enqueue(() => Isolate.run(() => _persistFrameSync(request)));
  }

  Future<String> writeSessionMetadata({
    required String sessionDirectoryPath,
    required SessionMetadata metadata,
  }) {
    final jsonMap = metadata.toJson();
    final targetPath = '$sessionDirectoryPath/${SessionMetadata.fileName}';
    return _enqueue(
      () => Isolate.run(() => _writeJsonAtomicallySync(targetPath, jsonMap)),
    );
  }

  Future<String> writeRawJson({
    required String targetPath,
    required Map<String, dynamic> payload,
  }) {
    return _enqueue(
      () => Isolate.run(() => _writeJsonAtomicallySync(targetPath, payload)),
    );
  }

  Future<SessionMetadata?> readSessionMetadata(String sessionDirectoryPath) {
    final targetPath = '$sessionDirectoryPath/${SessionMetadata.fileName}';
    return Isolate.run(() => _readSessionMetadataSync(targetPath));
  }

  Future<void> drain() => _serialQueue;

  Future<T> _enqueue<T>(Future<T> Function() task) {
    final completer = Completer<T>();
    _serialQueue = _serialQueue.then((_) async {
      try {
        completer.complete(await task());
      } catch (error, stackTrace) {
        completer.completeError(error, stackTrace);
      }
    });
    return completer.future;
  }

  static FramePersistResult _persistFrameSync(FramePersistRequest request) {
    final source = File(request.sourcePath);
    if (!source.existsSync()) {
      throw FileSystemException('Source frame not found', request.sourcePath);
    }

    final destination = File(request.destinationPath);
    destination.parent.createSync(recursive: true);
    final tempFile = File('${request.destinationPath}.tmp');

    if (!request.reencode && request.maxLongEdge == null) {
      final bytes = source.readAsBytesSync();
      tempFile.writeAsBytesSync(bytes, flush: true);
      tempFile.renameSync(destination.path);
      _deleteSourceIfRequested(source, destination, request.deleteSource);
      return FramePersistResult(
        destinationPath: destination.path,
        byteLength: bytes.length,
      );
    }

    final rawBytes = source.readAsBytesSync();
    final decoded = img.decodeImage(rawBytes);
    if (decoded == null) {
      tempFile.writeAsBytesSync(rawBytes, flush: true);
      tempFile.renameSync(destination.path);
      _deleteSourceIfRequested(source, destination, request.deleteSource);
      return FramePersistResult(
        destinationPath: destination.path,
        byteLength: rawBytes.length,
      );
    }

    var processed = img.bakeOrientation(decoded);
    final maxEdge = request.maxLongEdge;
    if (maxEdge != null &&
        maxEdge > 0 &&
        (processed.width > maxEdge || processed.height > maxEdge)) {
      processed = processed.width >= processed.height
          ? img.copyResize(processed, width: maxEdge)
          : img.copyResize(processed, height: maxEdge);
    }

    final initialQuality = request.jpegQuality.clamp(50, 100);
    var encoded = Uint8List.fromList(
      img.encodeJpg(processed, quality: initialQuality),
    );
    final maxBytes = request.maxFileSizeBytes;
    if (maxBytes != null && maxBytes > 0 && encoded.length > maxBytes) {
      final minQuality = request.minAdaptiveJpegQuality.clamp(
        50,
        initialQuality,
      );
      if (minQuality < initialQuality) {
        final ratio = maxBytes / encoded.length;
        final adaptedQuality = (initialQuality * ratio)
            .round()
            .clamp(minQuality, initialQuality - 5);
        encoded = Uint8List.fromList(
          img.encodeJpg(processed, quality: adaptedQuality),
        );
      }
    }
    tempFile.writeAsBytesSync(encoded, flush: true);
    tempFile.renameSync(destination.path);
    _deleteSourceIfRequested(source, destination, request.deleteSource);

    return FramePersistResult(
      destinationPath: destination.path,
      byteLength: encoded.length,
      width: processed.width,
      height: processed.height,
    );
  }

  static void _deleteSourceIfRequested(
    File source,
    File destination,
    bool deleteSource,
  ) {
    if (!deleteSource || source.path == destination.path) return;
    try {
      if (source.existsSync()) {
        source.deleteSync();
      }
    } catch (_) {
      // Falha ao limpar o cache temporário não invalida o frame já copiado.
    }
  }

  static String _writeJsonAtomicallySync(
    String targetPath,
    Map<String, dynamic> payload,
  ) {
    final target = File(targetPath);
    target.parent.createSync(recursive: true);
    final tempFile = File('$targetPath.tmp');
    final encoded = const JsonEncoder.withIndent('  ').convert(payload);
    tempFile.writeAsStringSync(encoded, flush: true);
    tempFile.renameSync(target.path);
    return target.path;
  }

  static SessionMetadata? _readSessionMetadataSync(String targetPath) {
    final file = File(targetPath);
    if (!file.existsSync()) {
      return null;
    }
    final decoded = jsonDecode(file.readAsStringSync());
    if (decoded is! Map) {
      return null;
    }
    return SessionMetadata.fromJson(Map<String, dynamic>.from(decoded));
  }
}
