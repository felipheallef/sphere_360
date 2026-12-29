/// Formatos suportados para armazenamento dos quadros de captura 360°.
enum SpherePhotoFormat {
  /// JPEG 8-bit sRGB com orientação EXIF consolidada: universalmente suportado
  /// pelos stitchers nativos Android/iOS (`sphere_core`), leve em disco e
  /// rápido para gravação em `Isolate`.
  jpeg,
}

/// Política de tamanho e formato das fotografias capturadas (Option 1 —
/// Optimized JPEG): `2048 px` na aresta longa e qualidade JPEG `85%`
/// (~400–700 KB por foto), mantendo 100% de compatibilidade e nitidez para o
/// stitcher nativo C++17 em 4K (`4096×2048`) sem compressão adaptativa
/// agressiva que degrade detalhes.
class SpherePhotoCaptureConfig {
  const SpherePhotoCaptureConfig({
    this.format = SpherePhotoFormat.jpeg,
    this.maxLongEdge = 2048,
    this.jpegQuality = 85,
    this.maxFileSizeBytes,
    this.minAdaptiveJpegQuality = 85,
    this.reencode = true,
  });

  /// Perfil padrão (Option 1 — Optimized JPEG): `2048 px` max long edge,
  /// qualidade `85%` (~400–700 KB/foto), compatível com o stitcher 4K C++17.
  const SpherePhotoCaptureConfig.accessible()
    : format = SpherePhotoFormat.jpeg,
      maxLongEdge = 2048,
      jpegQuality = 85,
      maxFileSizeBytes = null,
      minAdaptiveJpegQuality = 85,
      reencode = true;

  /// Perfil que preserva o arquivo original sem recodificação (útil para
  /// depuração ou comparação de qualidade bruta).
  const SpherePhotoCaptureConfig.passthrough()
    : format = SpherePhotoFormat.jpeg,
      maxLongEdge = null,
      jpegQuality = 92,
      maxFileSizeBytes = null,
      minAdaptiveJpegQuality = 85,
      reencode = false;

  final SpherePhotoFormat format;
  final int? maxLongEdge;
  final int jpegQuality;
  final int? maxFileSizeBytes;
  final int minAdaptiveJpegQuality;
  final bool reencode;

  String get fileExtension => switch (format) {
    SpherePhotoFormat.jpeg => 'jpg',
  };
}
