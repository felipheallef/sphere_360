import 'dart:async';
import 'dart:io';

import 'package:flutter/foundation.dart';

import '../../../core/isolates/capture_persistence_isolate.dart';
import '../../camera/backends/camera2_backend.dart';
import '../../camera/backends/flutter_camera_backend.dart';
import '../../camera/backends/sphere_camera_backend.dart';
import '../../camera/models/camera_optics.dart';
import '../../camera/models/sphere_camera_option.dart';
import '../../logging/sphere_logger.dart';
import '../../orientation/sphere_orientation.dart';
import '../../orientation/sphere_orientation_history.dart';
import '../coverage/sphere_capture_coverage_report.dart';
import '../guidance/sphere_capture_guide.dart';
import '../models/sphere_capture_session.dart';
import '../models/sphere_photo_capture_config.dart';
import '../validation/sphere_capture_visual_validation.dart';
import 'sphere_panorama_service.dart';
import 'sphere_session_store.dart';

/// Coordena validação visual, relatórios de cobertura, persistência da sessão
/// e geração do panorama ao concluir uma captura.
class SphereCaptureFinalizer {
  const SphereCaptureFinalizer({
    this.store = const SphereSessionStore(),
    this.photoConfig = const SpherePhotoCaptureConfig.accessible(),
  });

  final SphereSessionStore store;
  final SpherePhotoCaptureConfig photoConfig;

  SphereCameraBackend createCameraBackend({
    required SphereCameraBackendKind defaultBackend,
    SphereCameraOption? option,
    String? camera2CameraId,
  }) {
    final backendKind = option?.backend ?? defaultBackend;
    final cameraId = option?.id ?? camera2CameraId;
    return switch (backendKind) {
      SphereCameraBackendKind.cameraX => FlutterCameraBackend(
        preferredCameraId: cameraId,
      ),
      SphereCameraBackendKind.camera2 => Camera2Backend(
        cameraId: cameraId ?? '',
      ),
    };
  }

  Future<void> deleteFrameFile(String path) async {
    final file = File(path);
    if (await file.exists()) await file.delete();
  }

  SphereCaptureSession buildSession({
    required String sessionId,
    required List<SphereCapturedFrame> frames,
    required DateTime createdAt,
    required double? horizontalFov,
    required double? verticalFov,
    required CameraOptics? optics,
    required String? cameraId,
    required String capturePlanId,
  }) {
    return SphereCaptureSession(
      id: sessionId,
      frames: frames,
      createdAt: createdAt,
      horizontalFov: horizontalFov,
      verticalFov: verticalFov,
      sensorOrientation: optics?.sensorOrientationDeg,
      cameraId: cameraId,
      capturePlanId: capturePlanId,
      cameraCalibration: optics?.toCalibration(
        jpegWidth: frames.first.imageWidth,
        jpegHeight: frames.first.imageHeight,
        effectiveDistortionCorrectionMode:
            frames.first.effectiveDistortionCorrectionMode,
      ),
    );
  }

  Future<SphereCapturedFrame> saveCapturedPicture({
    required String sessionId,
    required int frameNumber,
    required SphereCameraBackend backend,
    required SphereCameraPhoto picture,
    required DateTime capturedAt,
    required SphereCaptureTarget? target,
    required SphereOrientationSelection? syncSelection,
    required SphereOrientation? fallbackPose,
  }) async {
    final capturedPose = syncSelection?.orientation ?? fallbackPose;
    if (kDebugMode) {
      SphereLogger.debug(
        'método=${syncSelection?.method ?? 'none'} '
        'confiável=${syncSelection?.reliable ?? false} '
        'deltaNs=${syncSelection?.deltaNanos ?? 'n/a'} '
        'cameraTs=${picture.sensorTimestamp ?? 'n/a'} '
        'source=${picture.sensorTimestampSource ?? 'n/a'}',
        tag: 'Sync',
      );
    }

    final sessionDirectory = await store.sessionDirectory(sessionId);
    final imagePath =
        '${sessionDirectory.path}/frame_$frameNumber.${photoConfig.fileExtension}';
    final persisted = await CapturePersistenceIsolate().persistFrame(
      FramePersistRequest(
        sourcePath: picture.path,
        destinationPath: imagePath,
        jpegQuality: photoConfig.jpegQuality,
        maxLongEdge: photoConfig.maxLongEdge,
        reencode: photoConfig.reencode,
        maxFileSizeBytes: photoConfig.maxFileSizeBytes,
        minAdaptiveJpegQuality: photoConfig.minAdaptiveJpegQuality,
        deleteSource: true,
      ),
    );
    final savedImage = File(persisted.destinationPath);
    final resolvedDims = persisted.width != null && persisted.height != null
        ? (persisted.width!, persisted.height!)
        : _readJpegDimensions(savedImage);

    if (frameNumber == 1 && kDebugMode && resolvedDims != null) {
      final sizeKb = (persisted.byteLength / 1024).round();
      SphereLogger.debug(
        'JPEG armazenado: ${resolvedDims.$1}x${resolvedDims.$2} ($sizeKb KB)',
        tag: 'Capture',
      );
    }

    return SphereCapturedFrame(
      path: savedImage.path,
      capturedAt: capturedAt,
      targetId: target?.id,
      orientation: capturedPose,
      cameraId: backend.cameraId,
      imageWidth: resolvedDims?.$1 ?? picture.width,
      imageHeight: resolvedDims?.$2 ?? picture.height,
      sensorTimestamp: picture.sensorTimestamp,
      sensorTimestampSource: picture.sensorTimestampSource,
      effectiveDistortionCorrectionMode:
          picture.effectiveDistortionCorrectionMode,
      orientationTimestampNanos: syncSelection?.orientationTimestampNanos,
      orientationDeltaNanos: syncSelection?.deltaNanos,
      orientationSyncMethod: syncSelection?.method ?? 'trigger_fallback',
      orientationSyncReliable: syncSelection?.reliable ?? false,
    );
  }

  Future<SphereVisualValidationReport?> validateVisualOverlap({
    required String sessionId,
    required List<SphereCapturedFrame> frames,
    required double horizontalFov,
    required double verticalFov,
  }) async {
    if (frames.length < 2) return null;
    final directory = await store.sessionDirectoryPath(sessionId);
    try {
      final report = await SphereCaptureVisualValidationService().validate(
        sessionDirectory: directory,
        frameId: 'frame_${frames.length}',
        horizontalFov: horizontalFov,
        verticalFov: verticalFov,
        frames: [
          for (var index = 0; index < frames.length; index++)
            {
              'frameId': 'frame_${index + 1}',
              'path': frames[index].path,
              'orientation': frames[index].orientation == null
                  ? null
                  : {
                      'w': frames[index].orientation!.w,
                      'x': frames[index].orientation!.x,
                      'y': frames[index].orientation!.y,
                      'z': frames[index].orientation!.z,
                    },
            },
        ],
      );
      if (kDebugMode) {
        SphereLogger.debug(
          '${report.frameId}: ${report.status.name} '
          '(${report.pairs.length} pares, ${report.elapsedMilliseconds} ms)',
          tag: 'VisualValidation',
        );
      }
      return report;
    } catch (error, stackTrace) {
      SphereLogger.error(
        'Validação visual inconclusiva',
        error: error,
        stackTrace: stackTrace,
        tag: 'VisualValidation',
      );
      return null;
    }
  }

  SphereCaptureCoverageReport? calculateCoverage({
    required SphereCaptureGuide? guide,
    required List<SphereCapturedFrame> frames,
    required double? horizontalFov,
    required double? verticalFov,
    int sampleCount = 512,
  }) {
    if (guide == null || horizontalFov == null || verticalFov == null) {
      return null;
    }
    try {
      return SphereCaptureCoverageReport.calculate(
        guide: guide,
        frames: List<SphereCapturedFrame>.of(frames),
        horizontalFov: horizontalFov,
        verticalFov: verticalFov,
        sampleCount: sampleCount,
      );
    } catch (error) {
      SphereLogger.warning(
        'Atualização de cobertura indisponível: $error',
        tag: 'Coverage',
      );
      return null;
    }
  }

  Future<void> saveAndGeneratePanorama({
    required SphereCaptureSession session,
    required ValueChanged<String> onStatusChanged,
  }) async {
    onStatusChanged('Salvando a sessão…');
    await store.saveSession(session);
    onStatusChanged('Gerando o panorama…');

    final calibration = session.cameraCalibration;
    if (calibration != null) {
      await store.saveCalibrationReport(session.id, calibration);
      if (kDebugMode) {
        SphereLogger.debug(
          'Relatório salvo; status=${calibration.status} '
          'intrinsics=${calibration.intrinsicCalibration.length} '
          'distortion=${calibration.distortion?.length ?? 0} '
          'correction=${calibration.distortionCorrectionMode}',
          tag: 'Calibration',
        );
      }
    }

    await _generatePanorama(session.id, onStatusChanged: onStatusChanged);
  }

  Future<void> _generatePanorama(
    String sessionId, {
    required ValueChanged<String> onStatusChanged,
  }) async {
    StreamSubscription<Map<String, dynamic>>? progressSubscription;
    try {
      final directory = await store.sessionDirectoryPath(sessionId);
      final panoramaService = SpherePanoramaService();
      progressSubscription = panoramaService.progressEvents.listen((event) {
        final stage = event['stage'] as String? ?? 'Processando';
        final fraction = (event['progress'] as num?)?.toDouble();
        final percent = fraction == null
            ? ''
            : ' ${(fraction * 100).round()}%';
        onStatusChanged('$stage$percent');
      });
      final result = await panoramaService.generate(
        sessionDirectory: directory,
        strategy: 'KOTLIN_REFERENCE_PDI',
        poseRefinement: 'VISUAL_REFINEMENT',
      );
      SphereLogger.info(
        'Gerada: ${result.path} (${result.width}x${result.height}, '
        '${result.coveragePercent.toStringAsFixed(2)}% projetado)',
        tag: 'Panorama',
      );
      for (final warning in result.warnings) {
        SphereLogger.warning(warning, tag: 'Panorama');
      }
    } catch (error, stackTrace) {
      // A sessão já foi salva; falha no processamento não impede o retorno
      // à galeria nem apaga os JPEGs originais.
      SphereLogger.error(
        'Geração indisponível',
        error: error,
        stackTrace: stackTrace,
        tag: 'Panorama',
      );
    } finally {
      await progressSubscription?.cancel();
    }
  }

  /// Lê dimensões (width, height) diretamente do marcador SOF do cabeçalho JPEG
  /// sem depender de pacotes externos.
  (int, int)? _readJpegDimensions(File file) {
    try {
      final bytes = file.readAsBytesSync();
      if (bytes.length < 4 || bytes[0] != 0xFF || bytes[1] != 0xD8) return null;
      var offset = 2;
      while (offset + 9 < bytes.length) {
        if (bytes[offset] != 0xFF) return null;
        while (offset < bytes.length && bytes[offset] == 0xFF) {
          offset++;
        }
        if (offset >= bytes.length) return null;
        final marker = bytes[offset++];
        if (marker == 0xD9 || marker == 0xDA) break;
        if (offset + 1 >= bytes.length) break;
        final segLen = (bytes[offset] << 8) | bytes[offset + 1];
        if (segLen < 2 || offset + segLen > bytes.length) break;
        final isSof =
            (marker >= 0xC0 && marker <= 0xC3) ||
            (marker >= 0xC5 && marker <= 0xC7) ||
            (marker >= 0xC9 && marker <= 0xCB) ||
            (marker >= 0xCD && marker <= 0xCF);
        if (isSof && offset + 7 < bytes.length) {
          final h = (bytes[offset + 3] << 8) | bytes[offset + 4];
          final w = (bytes[offset + 5] << 8) | bytes[offset + 6];
          if (w > 0 && h > 0) return (w, h);
        }
        offset += segLen;
      }
    } catch (_) {
      return null;
    }
    return null;
  }

  void logDebugCoverageReport({
    required SphereCaptureGuide? guide,
    required CameraOptics? optics,
    required List<SphereCapturedFrame> frames,
    required double? horizontalFov,
    required double? verticalFov,
  }) {
    if (!kDebugMode || guide == null || frames.isEmpty) return;
    if (optics == null) {
      SphereLogger.warning(
        'Relatório indisponível: óptica não carregada.',
        tag: 'Coverage',
      );
      return;
    }
    if (horizontalFov == null || verticalFov == null) {
      SphereLogger.warning(
        'Relatório indisponível: FOV não informado.',
        tag: 'Coverage',
      );
      return;
    }
    try {
      final report = SphereCaptureCoverageReport.calculate(
        guide: guide,
        frames: frames,
        horizontalFov: horizontalFov,
        verticalFov: verticalFov,
      );
      SphereLogger.info(
        'Fotos: ${report.capturedPhotoCount}/${report.plannedPhotoCount} | '
        'FOV: ${report.horizontalFov.toStringAsFixed(2)}° x '
        '${report.verticalFov.toStringAsFixed(2)}° | '
        'Planejada: ${report.plannedCoveragePercent.toStringAsFixed(2)}% | '
        'Estimada: ${report.coveragePercent.toStringAsFixed(2)}% | '
        'Sobreposição: ${report.overlapPercent.toStringAsFixed(2)}% | '
        'Descoberta: ${report.uncoveredPercent.toStringAsFixed(2)}% | '
        'Componentes: ${report.connectedComponents} | '
        'Isoladas: ${report.isolatedPhotos}',
        tag: 'Coverage',
      );
    } catch (error, stackTrace) {
      SphereLogger.error(
        'Erro ao gerar relatório de cobertura',
        error: error,
        stackTrace: stackTrace,
        tag: 'Coverage',
      );
    }
  }
}
