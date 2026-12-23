import 'dart:io';
import 'dart:isolate';
import 'dart:math' as math;
import 'dart:typed_data';

import 'package:image/image.dart' as img;
import 'package:vector_math/vector_math_64.dart';

import '../../features/capture/models/session_metadata.dart';
import '../math/quaternion_math.dart';

typedef OpenCvLocalStitchRunner =
    Future<bool> Function(List<String> framePaths, String outputPath);

class EquirectangularStitchRequest {
  const EquirectangularStitchRequest({
    required this.frames,
    required this.outputPath,
    this.width = 2048,
    this.height = 1024,
    this.jpegQuality = 92,
  });

  final List<FramePoseMetadata> frames;
  final String outputPath;
  final int width;
  final int height;
  final int jpegQuality;
}

class EquirectangularStitchOutcome {
  const EquirectangularStitchOutcome({
    required this.outputPath,
    required this.width,
    required this.height,
    required this.coverageFraction,
    required this.usedFrameCount,
    required this.engine,
  });

  final String outputPath;
  final int width;
  final int height;
  final double coverageFraction;
  final int usedFrameCount;
  final String engine;
}

class RectilinearViewportSpec {
  const RectilinearViewportSpec({
    required this.id,
    required this.yawRad,
    required this.pitchRad,
    this.fovDeg = 90.0,
    this.width = 1024,
    this.height = 1024,
  });

  final String id;
  final double yawRad;
  final double pitchRad;
  final double fovDeg;
  final int width;
  final int height;

  static List<RectilinearViewportSpec> standardCubemapFaces({
    int faceSize = 1024,
  }) {
    return [
      RectilinearViewportSpec(
        id: 'front',
        yawRad: 0.0,
        pitchRad: 0.0,
        fovDeg: 90.0,
        width: faceSize,
        height: faceSize,
      ),
      RectilinearViewportSpec(
        id: 'right',
        yawRad: math.pi / 2.0,
        pitchRad: 0.0,
        fovDeg: 90.0,
        width: faceSize,
        height: faceSize,
      ),
      RectilinearViewportSpec(
        id: 'back',
        yawRad: math.pi,
        pitchRad: 0.0,
        fovDeg: 90.0,
        width: faceSize,
        height: faceSize,
      ),
      RectilinearViewportSpec(
        id: 'left',
        yawRad: -math.pi / 2.0,
        pitchRad: 0.0,
        fovDeg: 90.0,
        width: faceSize,
        height: faceSize,
      ),
      RectilinearViewportSpec(
        id: 'zenith',
        yawRad: 0.0,
        pitchRad: math.pi / 2.0,
        fovDeg: 90.0,
        width: faceSize,
        height: faceSize,
      ),
      RectilinearViewportSpec(
        id: 'nadir',
        yawRad: 0.0,
        pitchRad: -math.pi / 2.0,
        fovDeg: 90.0,
        width: faceSize,
        height: faceSize,
      ),
    ];
  }
}

class ProcessingIsolate {
  const ProcessingIsolate();

  Future<EquirectangularStitchOutcome> stitchEquirectangular(
    EquirectangularStitchRequest request, {
    OpenCvLocalStitchRunner? openCvRunner,
  }) async {
    if (openCvRunner != null) {
      final framePaths = [for (final frame in request.frames) frame.filePath];
      final succeeded = await Isolate.run(
        () => openCvRunner(framePaths, request.outputPath),
      );
      if (succeeded) {
        await Isolate.run(
          () => _normalizePanoramaSizeSync(
            request.outputPath,
            request.width,
            request.height,
            request.jpegQuality,
          ),
        );
        return EquirectangularStitchOutcome(
          outputPath: request.outputPath,
          width: request.width,
          height: request.height,
          coverageFraction: 1.0,
          usedFrameCount: framePaths.length,
          engine: 'opencv_dart',
        );
      }
    }

    final frameMaps = [for (final frame in request.frames) frame.toJson()];
    return Isolate.run(
      () => _stitchSphericalProjectorSync(
        frameMaps: frameMaps,
        outputPath: request.outputPath,
        width: request.width,
        height: request.height,
        jpegQuality: request.jpegQuality,
      ),
    );
  }

  Future<Uint8List> extractRectilinearViewport({
    required Uint8List equirectangularJpegBytes,
    required RectilinearViewportSpec spec,
    int jpegQuality = 94,
  }) {
    return Isolate.run(
      () => _extractRectilinearSync(
        equirectangularJpegBytes: equirectangularJpegBytes,
        yawRad: spec.yawRad,
        pitchRad: spec.pitchRad,
        fovDeg: spec.fovDeg,
        outWidth: spec.width,
        outHeight: spec.height,
        jpegQuality: jpegQuality,
      ),
    );
  }

  Future<Uint8List> blendRectilinearBack({
    required Uint8List equirectangularJpegBytes,
    required Uint8List editedViewportJpegBytes,
    required RectilinearViewportSpec spec,
    double featherFraction = 0.12,
    int jpegQuality = 94,
  }) {
    return Isolate.run(
      () => _blendRectilinearBackSync(
        equirectangularJpegBytes: equirectangularJpegBytes,
        editedViewportJpegBytes: editedViewportJpegBytes,
        yawRad: spec.yawRad,
        pitchRad: spec.pitchRad,
        fovDeg: spec.fovDeg,
        featherFraction: featherFraction,
        jpegQuality: jpegQuality,
      ),
    );
  }

  static void _normalizePanoramaSizeSync(
    String path,
    int width,
    int height,
    int jpegQuality,
  ) {
    final file = File(path);
    if (!file.existsSync()) {
      return;
    }
    final decoded = img.decodeImage(file.readAsBytesSync());
    if (decoded == null) {
      return;
    }
    if (decoded.width == width && decoded.height == height) {
      return;
    }
    final resized = img.copyResize(
      decoded,
      width: width,
      height: height,
      interpolation: img.Interpolation.linear,
    );
    final temp = File('$path.tmp');
    temp.writeAsBytesSync(
      img.encodeJpg(resized, quality: jpegQuality.clamp(50, 100)),
      flush: true,
    );
    temp.renameSync(path);
  }

  static EquirectangularStitchOutcome _stitchSphericalProjectorSync({
    required List<Map<String, dynamic>> frameMaps,
    required String outputPath,
    required int width,
    required int height,
    required int jpegQuality,
  }) {
    final frames = [
      for (final map in frameMaps) FramePoseMetadata.fromJson(map),
    ];

    final loaded = <_LoadedFrame>[];
    for (final frame in frames) {
      final file = File(frame.filePath);
      if (!file.existsSync()) {
        continue;
      }
      final decoded = img.decodeImage(file.readAsBytesSync());
      if (decoded == null) {
        continue;
      }
      final oriented = img.bakeOrientation(decoded);
      final qInv = QuaternionMath.normalize(
        frame.quaternion.toQuaternion(),
      ).conjugated();
      final tanH = math.tan(
        (frame.fov.horizontalDeg.clamp(10.0, 175.0) * 0.5) *
            QuaternionMath.degToRad,
      );
      final tanV = math.tan(
        (frame.fov.verticalDeg.clamp(10.0, 175.0) * 0.5) *
            QuaternionMath.degToRad,
      );
      loaded.add(
        _LoadedFrame(
          image: oriented,
          qInv: qInv,
          tanH: tanH,
          tanV: tanV,
        ),
      );
    }

    final output = img.Image(width: width, height: height, numChannels: 3);
    var coveredPixels = 0;

    for (var y = 0; y < height; y++) {
      final phi = math.pi / 2.0 - ((y + 0.5) / height) * math.pi;
      final cosPhi = math.cos(phi);
      final sinPhi = math.sin(phi);

      for (var x = 0; x < width; x++) {
        final theta = ((x + 0.5) / width) * 2.0 * math.pi - math.pi;
        final worldRay = Vector3(
          cosPhi * math.sin(theta),
          cosPhi * math.cos(theta),
          sinPhi,
        );

        var accumR = 0.0;
        var accumG = 0.0;
        var accumB = 0.0;
        var totalWeight = 0.0;

        for (final entry in loaded) {
          final local = entry.qInv.rotate(worldRay.clone());
          if (local.z >= -1e-6) {
            continue;
          }
          final nx = local.x / -local.z;
          final ny = local.y / -local.z;
          if (nx.abs() > entry.tanH || ny.abs() > entry.tanV) {
            continue;
          }

          final fx = (nx / entry.tanH + 1.0) * 0.5;
          final fy = (-ny / entry.tanV + 1.0) * 0.5;
          final edgeX = (1.0 - (2.0 * fx - 1.0).abs()).clamp(0.0, 1.0);
          final edgeY = (1.0 - (2.0 * fy - 1.0).abs()).clamp(0.0, 1.0);
          final weight = math.pow(edgeX * edgeY, 1.5).toDouble() + 1e-4;

          final px = fx * (entry.image.width - 1);
          final py = fy * (entry.image.height - 1);
          final sampled = _sampleBilinear(entry.image, px, py);

          accumR += sampled.$1 * weight;
          accumG += sampled.$2 * weight;
          accumB += sampled.$3 * weight;
          totalWeight += weight;
        }

        if (totalWeight > 0.0) {
          coveredPixels++;
          output.setPixelRgb(
            x,
            y,
            (accumR / totalWeight).round().clamp(0, 255),
            (accumG / totalWeight).round().clamp(0, 255),
            (accumB / totalWeight).round().clamp(0, 255),
          );
        } else {
          output.setPixelRgb(x, y, 0, 0, 0);
        }
      }
    }

    final file = File(outputPath);
    file.parent.createSync(recursive: true);
    final temp = File('$outputPath.tmp');
    temp.writeAsBytesSync(
      img.encodeJpg(output, quality: jpegQuality.clamp(50, 100)),
      flush: true,
    );
    temp.renameSync(file.path);

    return EquirectangularStitchOutcome(
      outputPath: file.path,
      width: width,
      height: height,
      coverageFraction: coveredPixels / (width * height),
      usedFrameCount: loaded.length,
      engine: 'dart_spherical_projector',
    );
  }

  static Uint8List _extractRectilinearSync({
    required Uint8List equirectangularJpegBytes,
    required double yawRad,
    required double pitchRad,
    required double fovDeg,
    required int outWidth,
    required int outHeight,
    required int jpegQuality,
  }) {
    final source = img.decodeImage(equirectangularJpegBytes);
    if (source == null) {
      throw const FormatException('Failed to decode equirectangular image.');
    }

    final basis = _ViewportBasis.fromYawPitch(yawRad: yawRad, pitchRad: pitchRad);
    final halfFovRad = (fovDeg.clamp(10.0, 150.0) * 0.5) * QuaternionMath.degToRad;
    final tanHalfH = math.tan(halfFovRad);
    final tanHalfV = tanHalfH * (outHeight / outWidth);

    final out = img.Image(width: outWidth, height: outHeight, numChannels: 3);
    for (var y = 0; y < outHeight; y++) {
      final ny = (1.0 - 2.0 * (y + 0.5) / outHeight) * tanHalfV;
      for (var x = 0; x < outWidth; x++) {
        final nx = (2.0 * (x + 0.5) / outWidth - 1.0) * tanHalfH;
        final worldRay = (basis.forward + basis.right * nx + basis.up * ny)
            .normalized();
        final spherical = QuaternionMath.unitVectorToSpherical(worldRay);
        final eq = QuaternionMath.sphericalToEquirectangular(
          thetaRad: spherical.thetaRad,
          phiRad: spherical.phiRad,
          width: source.width,
          height: source.height,
        );
        final sample = _sampleBilinearPeriodicX(source, eq.u - 0.5, eq.v - 0.5);
        out.setPixelRgb(
          x,
          y,
          sample.$1.round().clamp(0, 255),
          sample.$2.round().clamp(0, 255),
          sample.$3.round().clamp(0, 255),
        );
      }
    }

    return Uint8List.fromList(
      img.encodeJpg(out, quality: jpegQuality.clamp(50, 100)),
    );
  }

  static Uint8List _blendRectilinearBackSync({
    required Uint8List equirectangularJpegBytes,
    required Uint8List editedViewportJpegBytes,
    required double yawRad,
    required double pitchRad,
    required double fovDeg,
    required double featherFraction,
    required int jpegQuality,
  }) {
    final base = img.decodeImage(equirectangularJpegBytes);
    final patch = img.decodeImage(editedViewportJpegBytes);
    if (base == null || patch == null) {
      throw const FormatException('Failed to decode images for blend-back.');
    }

    final basis = _ViewportBasis.fromYawPitch(yawRad: yawRad, pitchRad: pitchRad);
    final halfFovRad = (fovDeg.clamp(10.0, 150.0) * 0.5) * QuaternionMath.degToRad;
    final tanHalfH = math.tan(halfFovRad);
    final tanHalfV = tanHalfH * (patch.height / patch.width);
    final feather = featherFraction.clamp(0.01, 0.45);

    final out = base.clone();
    final width = out.width;
    final height = out.height;

    for (var y = 0; y < height; y++) {
      final phi = math.pi / 2.0 - ((y + 0.5) / height) * math.pi;
      final cosPhi = math.cos(phi);
      final sinPhi = math.sin(phi);

      for (var x = 0; x < width; x++) {
        final theta = ((x + 0.5) / width) * 2.0 * math.pi - math.pi;
        final worldRay = Vector3(
          cosPhi * math.sin(theta),
          cosPhi * math.cos(theta),
          sinPhi,
        );

        final depth = worldRay.dot(basis.forward);
        if (depth <= 1e-6) {
          continue;
        }
        final nx = worldRay.dot(basis.right) / depth;
        final ny = worldRay.dot(basis.up) / depth;
        if (nx.abs() > tanHalfH || ny.abs() > tanHalfV) {
          continue;
        }

        final uNorm = (nx / tanHalfH + 1.0) * 0.5;
        final vNorm = (1.0 - ny / tanHalfV) * 0.5;
        final marginX = math.min(uNorm, 1.0 - uNorm);
        final marginY = math.min(vNorm, 1.0 - vNorm);
        final minMargin = math.min(marginX, marginY);
        final alpha = minMargin >= feather
            ? 1.0
            : 0.5 - 0.5 * math.cos((minMargin / feather) * math.pi);

        final px = uNorm * (patch.width - 1);
        final py = vNorm * (patch.height - 1);
        final edited = _sampleBilinear(patch, px, py);
        final orig = out.getPixel(x, y);

        final r = orig.r * (1.0 - alpha) + edited.$1 * alpha;
        final g = orig.g * (1.0 - alpha) + edited.$2 * alpha;
        final b = orig.b * (1.0 - alpha) + edited.$3 * alpha;
        out.setPixelRgb(
          x,
          y,
          r.round().clamp(0, 255),
          g.round().clamp(0, 255),
          b.round().clamp(0, 255),
        );
      }
    }

    return Uint8List.fromList(
      img.encodeJpg(out, quality: jpegQuality.clamp(50, 100)),
    );
  }

  static (double, double, double) _sampleBilinear(
    img.Image image,
    double x,
    double y,
  ) {
    final cx = x.clamp(0.0, (image.width - 1).toDouble());
    final cy = y.clamp(0.0, (image.height - 1).toDouble());
    final x0 = cx.floor();
    final y0 = cy.floor();
    final x1 = math.min(x0 + 1, image.width - 1);
    final y1 = math.min(y0 + 1, image.height - 1);
    final dx = cx - x0;
    final dy = cy - y0;

    final p00 = image.getPixel(x0, y0);
    final p10 = image.getPixel(x1, y0);
    final p01 = image.getPixel(x0, y1);
    final p11 = image.getPixel(x1, y1);

    final r =
        p00.r * (1 - dx) * (1 - dy) +
        p10.r * dx * (1 - dy) +
        p01.r * (1 - dx) * dy +
        p11.r * dx * dy;
    final g =
        p00.g * (1 - dx) * (1 - dy) +
        p10.g * dx * (1 - dy) +
        p01.g * (1 - dx) * dy +
        p11.g * dx * dy;
    final b =
        p00.b * (1 - dx) * (1 - dy) +
        p10.b * dx * (1 - dy) +
        p01.b * (1 - dx) * dy +
        p11.b * dx * dy;
    return (r, g, b);
  }

  static (double, double, double) _sampleBilinearPeriodicX(
    img.Image image,
    double x,
    double y,
  ) {
    final w = image.width;
    final h = image.height;
    var wx = x % w;
    if (wx < 0.0) {
      wx += w;
    }
    final cy = y.clamp(0.0, (h - 1).toDouble());
    final x0 = wx.floor() % w;
    final x1 = (x0 + 1) % w;
    final y0 = cy.floor();
    final y1 = math.min(y0 + 1, h - 1);
    final dx = wx - wx.floor();
    final dy = cy - y0;

    final p00 = image.getPixel(x0, y0);
    final p10 = image.getPixel(x1, y0);
    final p01 = image.getPixel(x0, y1);
    final p11 = image.getPixel(x1, y1);

    final r =
        p00.r * (1 - dx) * (1 - dy) +
        p10.r * dx * (1 - dy) +
        p01.r * (1 - dx) * dy +
        p11.r * dx * dy;
    final g =
        p00.g * (1 - dx) * (1 - dy) +
        p10.g * dx * (1 - dy) +
        p01.g * (1 - dx) * dy +
        p11.g * dx * dy;
    final b =
        p00.b * (1 - dx) * (1 - dy) +
        p10.b * dx * (1 - dy) +
        p01.b * (1 - dx) * dy +
        p11.b * dx * dy;
    return (r, g, b);
  }
}

class _LoadedFrame {
  const _LoadedFrame({
    required this.image,
    required this.qInv,
    required this.tanH,
    required this.tanV,
  });

  final img.Image image;
  final Quaternion qInv;
  final double tanH;
  final double tanV;
}

class _ViewportBasis {
  const _ViewportBasis({
    required this.forward,
    required this.right,
    required this.up,
  });

  factory _ViewportBasis.fromYawPitch({
    required double yawRad,
    required double pitchRad,
  }) {
    final forward = QuaternionMath.sphericalToUnitVector(
      thetaRad: yawRad,
      phiRad: pitchRad,
    ).normalized();

    final worldUp = Vector3(0.0, 0.0, 1.0);
    Vector3 right;
    if (forward.dot(worldUp).abs() > 0.999) {
      right = Vector3(math.cos(yawRad), -math.sin(yawRad), 0.0).normalized();
    } else {
      right = forward.cross(worldUp).normalized();
    }
    final up = right.cross(forward).normalized();

    return _ViewportBasis(forward: forward, right: right, up: up);
  }

  final Vector3 forward;
  final Vector3 right;
  final Vector3 up;
}
