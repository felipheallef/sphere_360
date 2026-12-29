import 'dart:async';

import 'package:flutter/services.dart';

import '../../logging/sphere_logger.dart';
import '../alignment/sphere_pose_alignment_service.dart';
import '../models/sphere_panorama_result.dart';

/// Solicita a geração local da panorâmica sem expor detalhes nativos à UI.
class SpherePanoramaService {
  SpherePanoramaService({
    MethodChannel? channel,
    this.useDartAlignment = const bool.fromEnvironment('SPHERE_DART_ALIGNMENT'),
    this.alignmentService = const SpherePoseAlignmentService(),
  }) : _channel = channel ?? const MethodChannel('sphere_360');

  final MethodChannel _channel;

  /// Prototype switch: runs `VISUAL_REFINEMENT` in Dart on both platforms
  /// instead of the Android-only native refiner. Off by default; enable it
  /// with `--dart-define=SPHERE_DART_ALIGNMENT=true`.
  final bool useDartAlignment;
  final SpherePoseAlignmentService alignmentService;
  final EventChannel _progressChannel = const EventChannel(
    'sphere_360/progress',
  );

  /// iOS processing progress. Android keeps its existing method-channel flow.
  Stream<Map<String, dynamic>> get progressEvents => _progressChannel
      .receiveBroadcastStream()
      .map((event) => Map<String, dynamic>.from(event as Map));

  Future<SpherePanoramaResult> generate({
    required String sessionDirectory,
    String strategy = 'KOTLIN_REFERENCE_PDI',
    String poseRefinement = 'VISUAL_REFINEMENT',
  }) async {
    List<List<double>?>? alignedOrientations;
    var nativeRefinement = poseRefinement;
    if (useDartAlignment && poseRefinement == 'VISUAL_REFINEMENT') {
      nativeRefinement = 'DISABLED';
      final alignment = await alignmentService.align(sessionDirectory);
      alignedOrientations = alignment.orientations;
      SphereLogger.info('${alignment.report}', tag: 'Alignment');
    }
    final response = await _channel.invokeMapMethod<String, dynamic>(
      'generatePanorama',
      {
        'sessionDirectory': sessionDirectory,
        'strategy': strategy,
        'poseRefinement': nativeRefinement,
        'alignedOrientations': ?alignedOrientations,
      },
    );
    if (response == null) {
      throw StateError('O plugin não retornou o resultado da panorâmica.');
    }
    return SpherePanoramaResult.fromMap(response);
  }
}
