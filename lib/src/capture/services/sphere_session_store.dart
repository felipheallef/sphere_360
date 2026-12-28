import 'dart:io';
import 'dart:convert';
import 'dart:math';

import 'package:path_provider/path_provider.dart';
import 'package:vector_math/vector_math_64.dart';

import '../../../core/isolates/capture_persistence_isolate.dart';
import '../../../core/math/quaternion_math.dart';
import '../../../features/capture/models/session_metadata.dart';
import '../../orientation/sphere_orientation.dart';
import '../../camera/models/sphere_camera_calibration.dart';
import '../models/sphere_capture_session.dart';
import '../models/sphere_session_storage_info.dart';
import '../models/sphere_stored_session.dart';

/// Persiste e consulta as fotografias capturadas pelo plugin.
class SphereSessionStore {
  const SphereSessionStore({
    this.documentsDirectoryProvider,
    this.temporaryDirectoryProvider,
  });

  final Future<Directory> Function()? documentsDirectoryProvider;
  final Future<Directory> Function()? temporaryDirectoryProvider;

  static final Random _random = Random.secure();

  /// IDs não dependem apenas do relógio, evitando colisões em sessões
  /// iniciadas em sequência ou em dispositivos com baixa resolução temporal.
  static String generateSessionId() {
    final timestamp = DateTime.now().microsecondsSinceEpoch;
    final suffix = _random.nextInt(1 << 32).toRadixString(36);
    return '${timestamp}_$suffix';
  }

  Future<Directory> sessionsDirectory() async {
    final documents =
        await (documentsDirectoryProvider?.call() ??
            getApplicationDocumentsDirectory());
    final directory = Directory('${documents.path}/sphere_360/sessions');
    await directory.create(recursive: true);
    return directory;
  }

  Future<Directory> sessionDirectory(String sessionId) async {
    if (sessionId.trim().isEmpty ||
        sessionId.contains('/') ||
        sessionId.contains('\\')) {
      throw ArgumentError.value(
        sessionId,
        'sessionId',
        'identificador inválido',
      );
    }
    final sessions = await sessionsDirectory();
    final directory = Directory('${sessions.path}/$sessionId');
    await directory.create(recursive: true);
    return directory;
  }

  Future<String> sessionDirectoryPath(String sessionId) async {
    return (await sessionDirectory(sessionId)).path;
  }

  /// Remove somente os diretórios pertencentes à sessão informada.
  ///
  /// A operação também verifica o diretório legado para permitir excluir
  /// sessões criadas por versões antigas, sem tocar em outras sessões.
  Future<void> deleteSession(String sessionId) async {
    if (sessionId.trim().isEmpty ||
        sessionId.contains('/') ||
        sessionId.contains('\\')) {
      throw ArgumentError.value(
        sessionId,
        'sessionId',
        'identificador inválido',
      );
    }

    for (final sessions in await _knownSessionDirectories()) {
      final directory = Directory('${sessions.path}/$sessionId');
      if (await directory.exists()) {
        await directory.delete(recursive: true);
      }
    }
  }

  Future<void> saveSession(SphereCaptureSession session) async {
    final directory = await sessionDirectory(session.id);
    final persistence = CapturePersistenceIsolate();
    final data = {
      'id': session.id,
      'createdAt': session.createdAt.toUtc().toIso8601String(),
      'horizontalFov': session.horizontalFov,
      'verticalFov': session.verticalFov,
      'sensorOrientation': session.sensorOrientation,
      'cameraId': session.cameraId,
      'capturePlanId': session.capturePlanId,
      'cameraCalibration': session.cameraCalibration?.toJson(),
      'frames': [
        for (final frame in session.frames)
          {
            'path': frame.path,
            'capturedAt': frame.capturedAt.toUtc().toIso8601String(),
            'targetId': frame.targetId,
            'cameraId': frame.cameraId,
            'imageWidth': frame.imageWidth,
            'imageHeight': frame.imageHeight,
            'sensorTimestamp': frame.sensorTimestamp,
            'sensorTimestampSource': frame.sensorTimestampSource,
            'effectiveDistortionCorrectionMode':
                frame.effectiveDistortionCorrectionMode,
            'orientationTimestampNanos': frame.orientationTimestampNanos,
            'orientationDeltaNanos': frame.orientationDeltaNanos,
            'orientationSyncMethod': frame.orientationSyncMethod,
            'orientationSyncReliable': frame.orientationSyncReliable,
            'orientation': frame.orientation == null
                ? null
                : {
                    'w': frame.orientation!.w,
                    'x': frame.orientation!.x,
                    'y': frame.orientation!.y,
                    'z': frame.orientation!.z,
                    'timestampNanos': frame.orientation!.timestampNanos,
                  },
          },
      ],
    };

    final metadata = SessionMetadata(
      sessionId: session.id,
      createdAtMs: session.createdAt.millisecondsSinceEpoch,
      cameraId: session.cameraId,
      frames: [
        for (var i = 0; i < session.frames.length; i++)
          FramePoseMetadata.fromQuaternion(
            id:
                session.frames[i].targetId ??
                'frame_${(i + 1).toString().padLeft(3, '0')}',
            filePath: session.frames[i].path,
            quaternion: session.frames[i].orientation == null
                ? Quaternion.identity()
                : QuaternionMath.fromXYZW(
                    session.frames[i].orientation!.x,
                    session.frames[i].orientation!.y,
                    session.frames[i].orientation!.z,
                    session.frames[i].orientation!.w,
                  ),
            fov: FrameFovData(
              horizontalDeg: session.horizontalFov ?? 70.0,
              verticalDeg: session.verticalFov ?? 55.0,
            ),
            timestampMs: session.frames[i].capturedAt.millisecondsSinceEpoch,
          ),
      ],
    );

    await persistence.writeRawJson(
      targetPath: '${directory.path}/session.json',
      payload: data,
    );
    await persistence.writeSessionMetadata(
      sessionDirectoryPath: directory.path,
      metadata: metadata,
    );
  }

  Future<SessionMetadata?> loadSessionMetadata(String sessionId) async {
    final directory = await sessionDirectory(sessionId);
    return CapturePersistenceIsolate().readSessionMetadata(directory.path);
  }

  Future<void> saveCalibrationReport(
    String sessionId,
    SphereCameraCalibration calibration,
  ) async {
    final directory = await sessionDirectory(sessionId);
    final report = File('${directory.path}/camera_calibration_report.json');
    await report.writeAsString(
      const JsonEncoder.withIndent('  ').convert(calibration.toJson()),
      flush: true,
    );
  }

  /// Remove os panoramas gerados anteriormente antes de regerar um novo
  /// panorama a partir das mesmas fotos da sessão.
  Future<void> deleteGeneratedPanoramas(String sessionId) async {
    final directory = await sessionDirectory(sessionId);
    const generatedFiles = [
      'panorama.jpg',
      'panorama_blend.jpg',
      'panorama_max.jpg',
      'panorama_reference_sem_pdi.jpg',
      'panorama_reference_pdi.jpg',
      'panorama_ai.jpg',
      'panorama_ai_report.json',
    ];
    for (final name in generatedFiles) {
      final file = File('${directory.path}/$name');
      if (await file.exists()) await file.delete();
    }
    final postProcessing = Directory('${directory.path}/post_processing');
    if (await postProcessing.exists()) {
      await postProcessing.delete(recursive: true);
    }
  }

  Future<SphereCaptureSession?> loadSession(String sessionId) async {
    final directory = await sessionDirectory(sessionId);
    final manifest = File('${directory.path}/session.json');
    if (!await manifest.exists()) return null;

    final decoded = jsonDecode(await manifest.readAsString());
    if (decoded is! Map) return null;
    final rawFrames = decoded['frames'];
    if (rawFrames is! List) return null;

    final frames = <SphereCapturedFrame>[];
    for (final raw in rawFrames) {
      if (raw is! Map ||
          raw['path'] is! String ||
          raw['capturedAt'] is! String) {
        continue;
      }
      final rawOrientation = raw['orientation'];
      final orientation =
          rawOrientation is Map &&
              rawOrientation['w'] is num &&
              rawOrientation['x'] is num &&
              rawOrientation['y'] is num &&
              rawOrientation['z'] is num &&
              rawOrientation['timestampNanos'] is num
          ? SphereOrientation(
              w: (rawOrientation['w'] as num).toDouble(),
              x: (rawOrientation['x'] as num).toDouble(),
              y: (rawOrientation['y'] as num).toDouble(),
              z: (rawOrientation['z'] as num).toDouble(),
              timestampNanos: (rawOrientation['timestampNanos'] as num).toInt(),
            )
          : null;
      frames.add(
        SphereCapturedFrame(
          path: raw['path'] as String,
          capturedAt: DateTime.parse(raw['capturedAt'] as String),
          targetId: raw['targetId'] as String?,
          orientation: orientation,
          cameraId: raw['cameraId'] as String?,
          imageWidth: (raw['imageWidth'] as num?)?.toInt(),
          imageHeight: (raw['imageHeight'] as num?)?.toInt(),
          sensorTimestamp: (raw['sensorTimestamp'] as num?)?.toInt(),
          sensorTimestampSource: (raw['sensorTimestampSource'] as num?)
              ?.toInt(),
          effectiveDistortionCorrectionMode:
              (raw['effectiveDistortionCorrectionMode'] as num?)?.toInt(),
          orientationTimestampNanos: (raw['orientationTimestampNanos'] as num?)
              ?.toInt(),
          orientationDeltaNanos: (raw['orientationDeltaNanos'] as num?)
              ?.toInt(),
          orientationSyncMethod: raw['orientationSyncMethod'] as String?,
          orientationSyncReliable: raw['orientationSyncReliable'] as bool?,
        ),
      );
    }

    return SphereCaptureSession(
      id: decoded['id'] as String? ?? sessionId,
      frames: frames,
      createdAt:
          DateTime.tryParse(decoded['createdAt'] as String? ?? '') ??
          DateTime.now(),
      horizontalFov: (decoded['horizontalFov'] as num?)?.toDouble(),
      verticalFov: (decoded['verticalFov'] as num?)?.toDouble(),
      sensorOrientation: (decoded['sensorOrientation'] as num?)?.toInt(),
      cameraId: decoded['cameraId'] as String?,
      capturePlanId: decoded['capturePlanId'] as String?,
      cameraCalibration: decoded['cameraCalibration'] is Map
          ? SphereCameraCalibration.fromJson(
              Map<String, dynamic>.from(decoded['cameraCalibration'] as Map),
            )
          : null,
    );
  }

  Future<List<SphereStoredSession>> listSessions() async {
    final result = <SphereStoredSession>[];
    final seenIds = <String>{};

    for (final sessions in await _knownSessionDirectories()) {
      final entries = await sessions.list().toList();
      for (final entry in entries.whereType<Directory>()) {
        final pathSegments = entry.uri.pathSegments
            .where((segment) => segment.isNotEmpty)
            .toList(growable: false);
        final id = pathSegments.isEmpty ? entry.path : pathSegments.last;
        if (seenIds.contains(id)) continue;

        final files = await entry.list().toList();
        const generatedJpegNames = {
          'panorama.jpg',
          'panorama_blend.jpg',
          'panorama_max.jpg',
          'panorama_ai.jpg',
        };
        final panorama = File('${entry.path}/panorama.jpg');
        final enhancedPanorama = File('${entry.path}/panorama_ai.jpg');
        final frames =
            files
                .whereType<File>()
                .where((file) => file.path.toLowerCase().endsWith('.jpg'))
                .where(
                  (file) => !generatedJpegNames.contains(
                    file.uri.pathSegments.last.toLowerCase(),
                  ),
                )
                .map((file) => file.path)
                .toList()
              ..sort();

        final hasPanorama = await panorama.exists();
        if (frames.isEmpty && !hasPanorama) continue;
        seenIds.add(id);

        final modifiedAt = await _latestModification(files, entry);
        final createdAt = await _readCreatedAt(entry);
        final capturePlanId = await _readCapturePlanId(entry);
        result.add(
          SphereStoredSession(
            id: id,
            framePaths: List.unmodifiable(frames),
            modifiedAt: modifiedAt,
            createdAt: createdAt,
            panoramaPath: hasPanorama ? panorama.path : null,
            enhancedPanoramaPath: await enhancedPanorama.exists()
                ? enhancedPanorama.path
                : null,
            capturePlanId: capturePlanId,
          ),
        );
      }
    }

    result.sort((a, b) => b.modifiedAt.compareTo(a.modifiedAt));
    return List.unmodifiable(result);
  }

  /// Calcula o detalhamento de armazenamento (panorama, frames, relatórios e
  /// arquivos individuais) para uma sessão específica.
  Future<SphereSessionStorageInfo?> getSessionStorageInfo(
    String sessionId,
  ) async {
    if (sessionId.trim().isEmpty ||
        sessionId.contains('/') ||
        sessionId.contains('\\')) {
      throw ArgumentError.value(
        sessionId,
        'sessionId',
        'identificador inválido',
      );
    }
    for (final sessions in await _knownSessionDirectories()) {
      final directory = Directory('${sessions.path}/$sessionId');
      if (await directory.exists()) {
        return _inspectSessionDirectory(sessionId, directory);
      }
    }
    return null;
  }

  /// Lista o detalhamento de uso de disco de todas as sessões persistidas,
  /// ordenadas da maior para a menor (ou por data de modificação).
  Future<List<SphereSessionStorageInfo>> listSessionStorageInfo({
    bool sortBySizeDescending = true,
  }) async {
    final result = <SphereSessionStorageInfo>[];
    final seenIds = <String>{};

    for (final sessions in await _knownSessionDirectories()) {
      final entries = await sessions.list().toList();
      for (final entry in entries.whereType<Directory>()) {
        final pathSegments = entry.uri.pathSegments
            .where((segment) => segment.isNotEmpty)
            .toList(growable: false);
        final id = pathSegments.isEmpty ? entry.path : pathSegments.last;
        if (seenIds.contains(id)) continue;

        final info = await _inspectSessionDirectory(id, entry);
        if (info == null) continue;
        seenIds.add(id);
        result.add(info);
      }
    }

    if (sortBySizeDescending) {
      result.sort((a, b) {
        final bySize = b.totalBytes.compareTo(a.totalBytes);
        return bySize != 0 ? bySize : b.modifiedAt.compareTo(a.modifiedAt);
      });
    } else {
      result.sort((a, b) => b.modifiedAt.compareTo(a.modifiedAt));
    }
    return List.unmodifiable(result);
  }

  /// Remove os frames crus (`frame_*.jpg`) e relatórios/máscaras diagnósticas
  /// de uma sessão, preservando o `panorama.jpg` final (e `session.json` /
  /// `session_metadata.json` para metadados de data/modo). Retorna o total de
  /// bytes liberados.
  ///
  /// Por segurança, não remove frames se o `panorama.jpg` ainda não existir.
  Future<int> deleteRawFrames(String sessionId) async {
    if (sessionId.trim().isEmpty ||
        sessionId.contains('/') ||
        sessionId.contains('\\')) {
      throw ArgumentError.value(
        sessionId,
        'sessionId',
        'identificador inválido',
      );
    }

    var freedBytes = 0;
    for (final sessions in await _knownSessionDirectories()) {
      final directory = Directory('${sessions.path}/$sessionId');
      if (!await directory.exists()) continue;
      final panorama = File('${directory.path}/panorama.jpg');
      if (!await panorama.exists()) continue;

      final entities = await directory.list().toList();
      for (final entity in entities) {
        final name = entity.uri.pathSegments
            .where((segment) => segment.isNotEmpty)
            .last
            .toLowerCase();
        if (name == 'panorama.jpg' ||
            name == 'session.json' ||
            name == 'session_metadata.json') {
          continue;
        }

        if (entity is File) {
          final size = await entity.length();
          await entity.delete();
          freedBytes += size;
        } else if (entity is Directory) {
          freedBytes += await _directorySize(entity);
          await entity.delete(recursive: true);
        }
      }
    }
    return freedBytes;
  }

  Future<SphereSessionStorageInfo?> _inspectSessionDirectory(
    String sessionId,
    Directory directory,
  ) async {
    final entities = await directory.list().toList();
    if (entities.isEmpty) return null;

    var panoramaBytes = 0;
    var framesBytes = 0;
    var reportsBytes = 0;
    var otherBytes = 0;
    var frameCount = 0;
    var reportCount = 0;
    String? panoramaPath;
    String? firstFramePath;
    final items = <SphereStorageFileItem>[];

    const generatedAuxiliaryNames = {
      'panorama_blend.jpg',
      'panorama_max.jpg',
      'panorama_reference_sem_pdi.jpg',
      'panorama_reference_pdi.jpg',
      'panorama_ai.jpg',
    };

    for (final entity in entities) {
      final segments = entity.uri.pathSegments
          .where((segment) => segment.isNotEmpty)
          .toList(growable: false);
      final name = segments.isEmpty ? entity.path : segments.last;
      final lower = name.toLowerCase();

      if (entity is Directory) {
        final dirBytes = await _directorySize(entity);
        otherBytes += dirBytes;
        items.add(
          SphereStorageFileItem(
            name: '$name/',
            path: entity.path,
            bytes: dirBytes,
            category: SphereStorageFileCategory.other,
          ),
        );
        continue;
      }
      if (entity is! File) continue;

      final size = await entity.length();
      if (lower == 'panorama.jpg') {
        panoramaPath = entity.path;
        panoramaBytes += size;
        items.add(
          SphereStorageFileItem(
            name: name,
            path: entity.path,
            bytes: size,
            category: SphereStorageFileCategory.panorama,
          ),
        );
      } else if (lower.endsWith('.jpg') &&
          !generatedAuxiliaryNames.contains(lower)) {
        frameCount++;
        framesBytes += size;
        if (firstFramePath == null || entity.path.compareTo(firstFramePath) < 0) {
          firstFramePath = entity.path;
        }
        items.add(
          SphereStorageFileItem(
            name: name,
            path: entity.path,
            bytes: size,
            category: SphereStorageFileCategory.frame,
          ),
        );
      } else if (lower.endsWith('.json')) {
        reportCount++;
        reportsBytes += size;
        items.add(
          SphereStorageFileItem(
            name: name,
            path: entity.path,
            bytes: size,
            category: SphereStorageFileCategory.report,
          ),
        );
      } else {
        otherBytes += size;
        items.add(
          SphereStorageFileItem(
            name: name,
            path: entity.path,
            bytes: size,
            category: SphereStorageFileCategory.other,
          ),
        );
      }
    }

    if (panoramaPath == null && frameCount == 0) return null;

    items.sort((a, b) {
      final byCategory = a.category.index.compareTo(b.category.index);
      return byCategory != 0 ? byCategory : b.bytes.compareTo(a.bytes);
    });

    final modifiedAt = await _latestModification(entities, directory);
    final createdAt = await _readCreatedAt(directory);
    final capturePlanId = await _readCapturePlanId(directory);

    return SphereSessionStorageInfo(
      sessionId: sessionId,
      directoryPath: directory.path,
      modifiedAt: modifiedAt,
      createdAt: createdAt,
      panoramaPath: panoramaPath,
      thumbnailPath: panoramaPath ?? firstFramePath,
      capturePlanId: capturePlanId,
      panoramaBytes: panoramaBytes,
      framesBytes: framesBytes,
      reportsBytes: reportsBytes,
      otherBytes: otherBytes,
      frameCount: frameCount,
      reportCount: reportCount,
      files: List.unmodifiable(items),
    );
  }

  Future<int> _directorySize(Directory directory) async {
    var total = 0;
    await for (final entity in directory.list(recursive: true)) {
      if (entity is File) {
        total += await entity.length();
      }
    }
    return total;
  }

  Future<List<Directory>> _knownSessionDirectories() async {
    final documents = await sessionsDirectory();
    final temporary =
        await (temporaryDirectoryProvider?.call() ?? getTemporaryDirectory());
    final legacy = Directory('${temporary.path}/sphere_360/sessions');
    final directories = <Directory>[documents];
    if (await legacy.exists() && legacy.path != documents.path) {
      directories.add(legacy);
    }
    return directories;
  }

  Future<DateTime?> _readCreatedAt(Directory directory) async {
    final manifest = File('${directory.path}/session.json');
    if (!await manifest.exists()) return null;
    try {
      final data = jsonDecode(await manifest.readAsString());
      final value = data is Map ? data['createdAt'] : null;
      return value is String ? DateTime.tryParse(value) : null;
    } catch (_) {
      // JPEGs antigos continuam recuperáveis mesmo se o manifesto estiver
      // ausente ou corrompido.
      return null;
    }
  }

  Future<String?> _readCapturePlanId(Directory directory) async {
    final manifest = File('${directory.path}/session.json');
    if (!await manifest.exists()) return null;
    try {
      final data = jsonDecode(await manifest.readAsString());
      final value = data is Map ? data['capturePlanId'] : null;
      return value is String && value.isNotEmpty ? value : null;
    } catch (_) {
      return null;
    }
  }

  Future<DateTime> _latestModification(
    List<FileSystemEntity> files,
    Directory fallback,
  ) async {
    var latest = await fallback.stat();
    for (final file in files) {
      final stat = await file.stat();
      if (stat.modified.isAfter(latest.modified)) latest = stat;
    }
    return latest.modified;
  }
}
