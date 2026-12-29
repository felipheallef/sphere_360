import 'dart:async';
import 'dart:isolate';

import '../models/sphere_panorama_result.dart';
import '../stitching/sphere_panorama_stitcher.dart';

/// Gera a panorâmica de uma sessão em um isolate, sem bloquear a UI.
class SpherePanoramaService {
  static final _progress = StreamController<Map<String, dynamic>>.broadcast();

  /// Cada geração ocupa centenas de MB: uma por vez, em ordem de chegada.
  static Future<void> _previous = Future.value();

  /// Progresso (`stage` e `progress`, de 0 a 1) das gerações em andamento,
  /// iniciadas por qualquer instância.
  Stream<Map<String, dynamic>> get progressEvents => _progress.stream;

  /// Use `poseRefinement: 'DISABLED'` para confiar apenas nos sensores.
  Future<SpherePanoramaResult> generate({
    required String sessionDirectory,
    String strategy = 'MULTIBAND_4K',
    String poseRefinement = 'VISUAL_REFINEMENT',
  }) {
    final result = _previous.then(
      (_) => _run(sessionDirectory, strategy, poseRefinement),
    );
    _previous = result.then((_) {}, onError: (_) {});
    return result;
  }

  static Future<SpherePanoramaResult> _run(
    String sessionDirectory,
    String strategy,
    String poseRefinement,
  ) async {
    final port = ReceivePort();
    port.listen((message) {
      final (stage, progress) = message as (String, double);
      _progress.add({'stage': stage, 'progress': progress});
    });
    try {
      return await _stitch(
        sessionDirectory,
        strategy,
        poseRefinement,
        port.sendPort,
      );
    } finally {
      port.close();
    }
  }

  // Separate so that the closure captures nothing but sendable values.
  static Future<SpherePanoramaResult> _stitch(
    String sessionDirectory,
    String strategy,
    String poseRefinement,
    SendPort progress,
  ) => Isolate.run(
    () => const SpherePanoramaStitcher().stitch(
      sessionDirectory: sessionDirectory,
      strategy: strategy,
      poseRefinement: poseRefinement,
      onProgress: (stage, value) => progress.send((stage, value)),
    ),
  );
}
