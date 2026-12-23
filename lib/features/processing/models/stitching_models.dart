import '../../../core/isolates/processing_isolate.dart';

enum StitchingExecutionMode {
  localIsolate,
  remoteBackend,
}

class EquirectangularExportConfig {
  const EquirectangularExportConfig({
    this.width = 2048,
    this.height = 1024,
    this.jpegQuality = 92,
    this.mode = StitchingExecutionMode.localIsolate,
    this.remoteEndpointUri,
  }) : assert(width > 0 && height > 0 && width == height * 2);

  final int width;
  final int height;
  final int jpegQuality;
  final StitchingExecutionMode mode;
  final Uri? remoteEndpointUri;
}

class RemoteStitchUploadResult {
  const RemoteStitchUploadResult({
    required this.outputPath,
    required this.width,
    required this.height,
    this.remoteJobId,
    this.metadata = const <String, dynamic>{},
  });

  final String outputPath;
  final int width;
  final int height;
  final String? remoteJobId;
  final Map<String, dynamic> metadata;
}

class RectilinearAiEditResult {
  const RectilinearAiEditResult({
    required this.originalPath,
    required this.editedPanoramaPath,
    required this.editedViewports,
    required this.width,
    required this.height,
  });

  final String originalPath;
  final String editedPanoramaPath;
  final List<RectilinearViewportSpec> editedViewports;
  final int width;
  final int height;
}
