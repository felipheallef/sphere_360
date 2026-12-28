import 'dart:async';
import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';
import 'dart:ui' as ui;

import 'package:flutter/foundation.dart';
import 'package:flutter/material.dart';

import '../../models/sphere_capture_session.dart';
import '../../../logging/sphere_logger.dart';
import '../../../orientation/sphere_orientation.dart';

/// Panorama parcial compartilhado por todas as fotografias capturadas.
///
/// O atlas é equiretangular e a seleção em regiões de sobreposição é
/// determinística: a primeira fotografia integrada mantém seus pixels.
class SphereIncrementalAtlas {
  SphereIncrementalAtlas({this.width = 2048, this.height = 1024})
    : _rgb = Uint8List(width * height * 3),
      _coverage = Uint8List(width * height),
      _sources = Uint16List(width * height);

  final int width;
  final int height;
  Uint8List _rgb;
  Uint8List _coverage;
  Uint16List _sources;
  int integratedPhotographs = 0;
  int failedPhotographs = 0;

  double get coveragePercent =>
      _coverage.where((value) => value != 0).length * 100 / _coverage.length;

  Uint8List get coverageMask => Uint8List.fromList(_coverage);

  Future<ui.Image> integrate({
    required ui.Image image,
    required SphereOrientation orientation,
    required double horizontalFov,
    required double verticalFov,
    required int sourceId,
  }) async {
    final data = await image.toByteData(format: ui.ImageByteFormat.rawRgba);
    if (data == null) {
      throw StateError('Não foi possível ler o JPEG decodificado.');
    }

    final result = await compute<Map<String, Object?>, Map<String, Object?>>(
      _integrateAtlas,
      <String, Object?>{
        'rgb': _rgb,
        'coverage': _coverage,
        'sources': _sources,
        'source': data.buffer.asUint8List(),
        'sourceWidth': image.width,
        'sourceHeight': image.height,
        'width': width,
        'height': height,
        'horizontalFov': horizontalFov,
        'verticalFov': verticalFov,
        'w': orientation.w,
        'x': orientation.x,
        'y': orientation.y,
        'z': orientation.z,
        'sourceId': sourceId,
      },
    );

    _rgb = result['rgb']! as Uint8List;
    _coverage = result['coverage']! as Uint8List;
    _sources = result['sources']! as Uint16List;
    integratedPhotographs++;
    return _decodeRgb(_rgb, width, height);
  }

  Future<ui.Image> rebuild({
    required Iterable<SphereCapturedFrame> frames,
    required double horizontalFov,
    required double verticalFov,
  }) async {
    for (final frame in frames) {
      final orientation = frame.orientation;
      if (orientation == null) continue;
      try {
        final bytes = await _readFileBytes(frame.path);
        final image = await _decode(bytes);
        await integrate(
          image: image,
          orientation: orientation,
          horizontalFov: horizontalFov,
          verticalFov: verticalFov,
          sourceId: integratedPhotographs + 1,
        );
        image.dispose();
      } catch (_) {
        failedPhotographs++;
      }
    }
    return _decodeRgb(_rgb, width, height);
  }
}

class SphereIncrementalPreview extends StatefulWidget {
  const SphereIncrementalPreview({
    super.key,
    required this.frames,
    required this.orientation,
    required this.horizontalFov,
    required this.verticalFov,
    this.onMetrics,
  });

  final List<SphereCapturedFrame> frames;
  final SphereOrientation? orientation;
  final double horizontalFov;
  final double verticalFov;
  final ValueChanged<SphereIncrementalPreviewMetrics>? onMetrics;

  @override
  State<SphereIncrementalPreview> createState() =>
      _SphereIncrementalPreviewState();
}

class SphereIncrementalPreviewMetrics {
  const SphereIncrementalPreviewMetrics({
    required this.coveragePercent,
    required this.integratedPhotographs,
    required this.failedPhotographs,
  });

  final double coveragePercent;
  final int integratedPhotographs;
  final int failedPhotographs;
}

class _SphereIncrementalPreviewState extends State<SphereIncrementalPreview> {
  final SphereIncrementalAtlas _atlas = SphereIncrementalAtlas();
  final Set<String> _integratedFramePaths = <String>{};
  ui.Image? _atlasImage;
  ui.Image? _pendingPhotoImage;
  SphereOrientation? _pendingPhotoOrientation;
  String? _pendingPhotoPath;
  ui.FragmentShader? _shader;
  Future<void>? _integration;
  String? _lastFrameKey;

  @override
  void didUpdateWidget(covariant SphereIncrementalPreview oldWidget) {
    super.didUpdateWidget(oldWidget);
    final key = widget.frames.map((frame) => frame.path).join('|');
    if (key != _lastFrameKey) {
      _lastFrameKey = key;
      unawaited(_loadLatestPhoto());
      _queueNewFrames();
    }
  }

  @override
  void initState() {
    super.initState();
    _lastFrameKey = widget.frames.map((frame) => frame.path).join('|');
    unawaited(_loadLatestPhoto());
    _queueNewFrames();
    _loadShader();
  }

  Future<void> _loadShader() async {
    try {
      final program = await ui.FragmentProgram.fromAsset(
        'packages/sphere_360/shaders/sphere_panorama.frag',
      );
      if (!mounted) return;
      _shader?.dispose();
      setState(() => _shader = program.fragmentShader());
    } catch (error) {
      SphereLogger.warning(
        'Shader indisponível: $error',
        tag: 'IncrementalPreview',
      );
    }
  }

  Future<void> _queueNewFrames() async {
    final running = _integration;
    if (running != null) {
      await running;
    }
    final pending = widget.frames
        .where((frame) => !_integratedFramePaths.contains(frame.path))
        .toList(growable: false);
    if (pending.isEmpty) return;
    _integration = _integratePending(pending);
    await _integration;
    _integration = null;
  }

  Future<void> _integratePending(List<SphereCapturedFrame> frames) async {
    for (final frame in frames) {
      final orientation = frame.orientation;
      if (orientation == null) continue;
      try {
        final bytes = await _readFileBytes(frame.path);
        final image = await _decode(bytes);
        final atlasImage = await _atlas.integrate(
          image: image,
          orientation: orientation,
          horizontalFov: widget.horizontalFov,
          verticalFov: widget.verticalFov,
          sourceId: _atlas.integratedPhotographs + 1,
        );
        image.dispose();
        if (!mounted) {
          atlasImage.dispose();
          return;
        }
        _atlasImage?.dispose();
        _atlasImage = atlasImage;
        _integratedFramePaths.add(frame.path);
        if (_pendingPhotoPath == frame.path) {
          _pendingPhotoImage?.dispose();
          _pendingPhotoImage = null;
          _pendingPhotoOrientation = null;
          _pendingPhotoPath = null;
        }
      } catch (error, stackTrace) {
        _atlas.failedPhotographs++;
        SphereLogger.error(
          'Falha ao integrar frame',
          error: error,
          stackTrace: stackTrace,
          tag: 'IncrementalPreview',
        );
      }
    }
    if (mounted) {
      setState(() {});
    }
    widget.onMetrics?.call(
      SphereIncrementalPreviewMetrics(
        coveragePercent: _atlas.coveragePercent,
        integratedPhotographs: _atlas.integratedPhotographs,
        failedPhotographs: _atlas.failedPhotographs,
      ),
    );
  }

  Future<void> _loadLatestPhoto() async {
    if (widget.frames.isEmpty) return;
    final frame = widget.frames.last;
    if (frame.path == _pendingPhotoPath ||
        _integratedFramePaths.contains(frame.path)) {
      return;
    }

    try {
      final bytes = await _readFileBytes(frame.path);
      final image = await _decode(bytes);
      if (!mounted ||
          widget.frames.last.path != frame.path ||
          _integratedFramePaths.contains(frame.path)) {
        image.dispose();
        return;
      }
      _pendingPhotoImage?.dispose();
      _pendingPhotoImage = image;
      _pendingPhotoOrientation = frame.orientation;
      _pendingPhotoPath = frame.path;
      setState(() {});
    } catch (error) {
      SphereLogger.warning(
        'Prévia imediata falhou: $error',
        tag: 'IncrementalPreview',
      );
    }
  }

  @override
  void dispose() {
    _atlasImage?.dispose();
    _pendingPhotoImage?.dispose();
    _shader?.dispose();
    _shader = null;
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return CustomPaint(
      painter: _SphereIncrementalPainter(
        // Keep rendering the last completed atlas while the next capture is
        // integrated. Its view still follows the live camera orientation.
        atlas: _atlasImage,
        pendingPhoto: _pendingPhotoImage,
        pendingPhotoOrientation: _pendingPhotoOrientation,
        orientation: widget.orientation,
        horizontalFov: widget.horizontalFov,
        verticalFov: widget.verticalFov,
        shader: _shader,
      ),
      size: Size.infinite,
    );
  }
}

class _SphereIncrementalPainter extends CustomPainter {
  const _SphereIncrementalPainter({
    required this.atlas,
    required this.pendingPhoto,
    required this.pendingPhotoOrientation,
    required this.orientation,
    required this.horizontalFov,
    required this.verticalFov,
    required this.shader,
  });

  final ui.Image? atlas;
  final ui.Image? pendingPhoto;
  final SphereOrientation? pendingPhotoOrientation;
  final SphereOrientation? orientation;
  final double horizontalFov;
  final double verticalFov;
  final ui.FragmentShader? shader;

  @override
  void paint(Canvas canvas, Size size) {
    final image = atlas;
    final pose = orientation;
    if (pose == null || size.isEmpty) return;

    final photo = pendingPhoto;
    final photoPose = pendingPhotoOrientation;
    final showPendingPhoto =
        photo != null &&
        photoPose != null &&
        _isNearCapturePose(pose, photoPose, horizontalFov, verticalFov);

    if (image != null) {
      _paintAtlas(canvas, size, image, pose);
    }

    // Immediately replace the black view with the new photograph while its
    // equirectangular projection is being integrated in the background.
    if (showPendingPhoto) {
      final fitted = applyBoxFit(
        BoxFit.cover,
        Size(photo.width.toDouble(), photo.height.toDouble()),
        size,
      );
      final source = Alignment.center.inscribe(
        fitted.source,
        Offset.zero & Size(photo.width.toDouble(), photo.height.toDouble()),
      );
      final destination = Alignment.center.inscribe(
        fitted.destination,
        Offset.zero & size,
      );
      canvas.drawImageRect(
        photo,
        source,
        destination,
        Paint()..filterQuality = FilterQuality.medium,
      );
      return;
    }
  }

  void _paintAtlas(
    Canvas canvas,
    Size size,
    ui.Image image,
    SphereOrientation pose,
  ) {
    // A textura equiretangular é amostrada pelo shader; yaw/pitch/roll
    // mudam somente o ponto de vista, nunca a posição dos frames no atlas.
    final activeShader = shader;
    if (activeShader == null) {
      return;
    }
    activeShader
      ..setImageSampler(0, image)
      ..setFloat(0, pose.w)
      ..setFloat(1, pose.x)
      ..setFloat(2, pose.y)
      ..setFloat(3, pose.z)
      ..setFloat(4, math.tan(horizontalFov * math.pi / 360))
      ..setFloat(5, math.tan(verticalFov * math.pi / 360))
      ..setFloat(6, size.width / size.height)
      ..setFloat(7, size.width)
      ..setFloat(8, size.height);
    canvas.drawRect(Offset.zero & size, Paint()..shader = activeShader);
  }

  bool _isNearCapturePose(
    SphereOrientation current,
    SphereOrientation captured,
    double horizontalFov,
    double verticalFov,
  ) {
    final currentNorm = math.sqrt(
      current.w * current.w +
          current.x * current.x +
          current.y * current.y +
          current.z * current.z,
    );
    final capturedNorm = math.sqrt(
      captured.w * captured.w +
          captured.x * captured.x +
          captured.y * captured.y +
          captured.z * captured.z,
    );
    if (currentNorm == 0 || capturedNorm == 0) return false;
    final dot =
        ((current.w * captured.w +
                    current.x * captured.x +
                    current.y * captured.y +
                    current.z * captured.z) /
                (currentNorm * capturedNorm))
            .abs()
            .clamp(0.0, 1.0);
    final angle = 2 * math.acos(dot);
    final tanH = math.tan(horizontalFov * math.pi / 360);
    final tanV = math.tan(verticalFov * math.pi / 360);
    final halfDiagonal = math.atan(math.sqrt(tanH * tanH + tanV * tanV));
    return angle <= halfDiagonal;
  }

  @override
  bool shouldRepaint(covariant _SphereIncrementalPainter oldDelegate) =>
      oldDelegate.atlas != atlas ||
      oldDelegate.pendingPhoto != pendingPhoto ||
      oldDelegate.pendingPhotoOrientation != pendingPhotoOrientation ||
      oldDelegate.orientation != orientation ||
      oldDelegate.shader != shader ||
      oldDelegate.horizontalFov != horizontalFov ||
      oldDelegate.verticalFov != verticalFov;
}

Future<Uint8List> _readFileBytes(String path) async {
  final file = File(path);
  return file.readAsBytes();
}

Future<ui.Image> _decode(Uint8List bytes, {int targetWidth = 768}) async {
  final codec = await ui.instantiateImageCodec(bytes, targetWidth: targetWidth);
  final frame = await codec.getNextFrame();
  codec.dispose();
  return frame.image;
}

Future<ui.Image> _decodeRgb(Uint8List rgb, int width, int height) async {
  final rgba = Uint8List(width * height * 4);
  for (var index = 0; index < width * height; index++) {
    rgba[index * 4] = rgb[index * 3];
    rgba[index * 4 + 1] = rgb[index * 3 + 1];
    rgba[index * 4 + 2] = rgb[index * 3 + 2];
    rgba[index * 4 + 3] = 255;
  }
  final completer = Completer<ui.Image>();
  ui.decodeImageFromPixels(
    rgba,
    width,
    height,
    ui.PixelFormat.rgba8888,
    completer.complete,
  );
  return completer.future;
}

Map<String, Object?> _integrateAtlas(Map<String, Object?> input) {
  final rgb = Uint8List.fromList(input['rgb']! as Uint8List);
  final coverage = Uint8List.fromList(input['coverage']! as Uint8List);
  final sources = Uint16List.fromList(input['sources']! as Uint16List);
  final source = input['source']! as Uint8List;
  final sourceWidth = input['sourceWidth']! as int;
  final sourceHeight = input['sourceHeight']! as int;
  final width = input['width']! as int;
  final height = input['height']! as int;
  final tanH = math.tan((input['horizontalFov']! as double) * math.pi / 360);
  final tanV = math.tan((input['verticalFov']! as double) * math.pi / 360);
  final qConj = _Quaternion(
    input['w']! as double,
    input['x']! as double,
    input['y']! as double,
    input['z']! as double,
  ).normalized().conjugate();
  final sourceId = input['sourceId']! as int;

  // Matriz 3x3 do quaternion conjugado (mundo -> câmera) pré-computada uma vez.
  final qw = qConj.w;
  final qx = qConj.x;
  final qy = qConj.y;
  final qz = qConj.z;
  final r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
  final r01 = 2.0 * (qx * qy - qw * qz);
  final r02 = 2.0 * (qx * qz + qw * qy);
  final r10 = 2.0 * (qx * qy + qw * qz);
  final r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
  final r12 = 2.0 * (qy * qz - qw * qx);
  final r20 = 2.0 * (qx * qz - qw * qy);
  final r21 = 2.0 * (qy * qz + qw * qx);
  final r22 = 1.0 - 2.0 * (qx * qx + qy * qy);

  // Pré-computa sin/cos de azimute para evitar 2M chamadas trigonométricas.
  final sinHeading = Float64List(width);
  final cosHeading = Float64List(width);
  for (var x = 0; x < width; x++) {
    final heading = 2.0 * math.pi * (x + 0.5) / width - math.pi;
    sinHeading[x] = math.sin(heading);
    cosHeading[x] = math.cos(heading);
  }

  final maxSrcX = sourceWidth - 1;
  final maxSrcY = sourceHeight - 1;
  final invTanH = 0.5 / tanH;
  final invTanV = 0.5 / tanV;

  for (var y = 0; y < height; y++) {
    final elevation = math.pi / 2.0 - math.pi * (y + 0.5) / height;
    final cosElevation = math.cos(elevation);
    final sinElevation = math.sin(elevation);
    final rowOffset = y * width;
    for (var x = 0; x < width; x++) {
      final atlasIndex = rowOffset + x;
      if (coverage[atlasIndex] != 0) continue;

      final gx = cosElevation * sinHeading[x];
      final gy = cosElevation * cosHeading[x];
      final gz = sinElevation;

      final lz = r20 * gx + r21 * gy + r22 * gz;
      if (lz >= -1e-6) continue;
      final invDepth = -1.0 / lz;
      final lx = (r00 * gx + r01 * gy + r02 * gz) * invDepth;
      if (lx.abs() > tanH) continue;
      final ly = (r10 * gx + r11 * gy + r12 * gz) * invDepth;
      if (ly.abs() > tanV) continue;

      // Amostragem bilinear para eliminar serrilhado e ruído de aliasing.
      final sx = ((lx * invTanH + 0.5) * maxSrcX).clamp(0.0, maxSrcX.toDouble());
      final sy = ((-ly * invTanV + 0.5) * maxSrcY).clamp(0.0, maxSrcY.toDouble());
      final x0 = sx.toInt();
      final y0 = sy.toInt();
      final x1 = x0 < maxSrcX ? x0 + 1 : maxSrcX;
      final y1 = y0 < maxSrcY ? y0 + 1 : maxSrcY;
      final fx = sx - x0;
      final fy = sy - y0;
      final w00 = (1.0 - fx) * (1.0 - fy);
      final w10 = fx * (1.0 - fy);
      final w01 = (1.0 - fx) * fy;
      final w11 = fx * fy;

      final i00 = (y0 * sourceWidth + x0) * 4;
      final i10 = (y0 * sourceWidth + x1) * 4;
      final i01 = (y1 * sourceWidth + x0) * 4;
      final i11 = (y1 * sourceWidth + x1) * 4;

      final rgbIndex = atlasIndex * 3;
      rgb[rgbIndex] = (source[i00] * w00 +
              source[i10] * w10 +
              source[i01] * w01 +
              source[i11] * w11 +
              0.5)
          .toInt();
      rgb[rgbIndex + 1] = (source[i00 + 1] * w00 +
              source[i10 + 1] * w10 +
              source[i01 + 1] * w01 +
              source[i11 + 1] * w11 +
              0.5)
          .toInt();
      rgb[rgbIndex + 2] = (source[i00 + 2] * w00 +
              source[i10 + 2] * w10 +
              source[i01 + 2] * w01 +
              source[i11 + 2] * w11 +
              0.5)
          .toInt();
      coverage[atlasIndex] = 255;
      sources[atlasIndex] = sourceId;
    }
  }
  return {'rgb': rgb, 'coverage': coverage, 'sources': sources};
}

class _Quaternion {
  const _Quaternion(this.w, this.x, this.y, this.z);
  final double w;
  final double x;
  final double y;
  final double z;

  _Quaternion normalized() {
    final norm = math.sqrt(w * w + x * x + y * y + z * z);
    return _Quaternion(w / norm, x / norm, y / norm, z / norm);
  }

  _Quaternion conjugate() => _Quaternion(w, -x, -y, -z);
}
