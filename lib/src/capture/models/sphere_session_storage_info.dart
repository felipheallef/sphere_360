/// Categoria de um arquivo armazenado dentro da pasta de uma sessão 360°.
enum SphereStorageFileCategory {
  panorama,
  frame,
  report,
  other,
}

/// Metadados de um arquivo individual dentro de uma sessão persistida.
class SphereStorageFileItem {
  const SphereStorageFileItem({
    required this.name,
    required this.path,
    required this.bytes,
    required this.category,
  });

  final String name;
  final String path;
  final int bytes;
  final SphereStorageFileCategory category;
}

/// Detalhamento de uso de disco de uma sessão panorâmica persistida.
class SphereSessionStorageInfo {
  const SphereSessionStorageInfo({
    required this.sessionId,
    required this.directoryPath,
    required this.modifiedAt,
    required this.panoramaBytes,
    required this.framesBytes,
    required this.reportsBytes,
    required this.otherBytes,
    required this.frameCount,
    required this.reportCount,
    required this.files,
    this.createdAt,
    this.panoramaPath,
    this.thumbnailPath,
    this.capturePlanId,
  });

  final String sessionId;
  final String directoryPath;
  final DateTime modifiedAt;
  final DateTime? createdAt;
  final String? panoramaPath;
  final String? thumbnailPath;
  final String? capturePlanId;
  final int panoramaBytes;
  final int framesBytes;
  final int reportsBytes;
  final int otherBytes;
  final int frameCount;
  final int reportCount;
  final List<SphereStorageFileItem> files;

  int get totalBytes => panoramaBytes + framesBytes + reportsBytes + otherBytes;

  bool get hasPanorama => panoramaPath != null;

  bool get hasRawFrames => frameCount > 0;

  bool get isHorizontalPanorama =>
      capturePlanId?.startsWith('horizontal_') ?? false;

  /// Espaço recuperável ao remover frames crus e arquivos diagnósticos
  /// preservando o `panorama.jpg` final, o `session.json` e o
  /// `session_metadata.json`.
  int get reclaimableBytes {
    if (!hasPanorama) return 0;
    var sum = 0;
    for (final file in files) {
      final lower = file.name.toLowerCase();
      if (lower == 'panorama.jpg' ||
          lower == 'session.json' ||
          lower == 'session_metadata.json') {
        continue;
      }
      sum += file.bytes;
    }
    return sum;
  }

  /// Formata bytes em representação legível (B, KB, MB, GB).
  static String formatBytes(int bytes) {
    if (bytes < 1024) return '$bytes B';
    const kb = 1024.0;
    const mb = kb * 1024.0;
    const gb = mb * 1024.0;
    if (bytes < mb) return '${(bytes / kb).toStringAsFixed(1)} KB';
    if (bytes < gb) return '${(bytes / mb).toStringAsFixed(1)} MB';
    return '${(bytes / gb).toStringAsFixed(2)} GB';
  }
}
