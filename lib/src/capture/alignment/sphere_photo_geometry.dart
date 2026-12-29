import 'dart:io';
import 'dart:math' as math;
import 'dart:typed_data';

import '../../camera/models/sphere_camera_calibration.dart';
import '../../camera/models/sphere_camera_intrinsics.dart';

/// Stored JPEG size and EXIF orientation (1-8), read without decoding pixels.
class SphereJpegHeader {
  const SphereJpegHeader({
    required this.width,
    required this.height,
    required this.orientation,
  });

  final int width;
  final int height;
  final int orientation;

  int get uprightWidth => orientation >= 5 ? height : width;
  int get uprightHeight => orientation >= 5 ? width : height;

  static SphereJpegHeader read(File file) {
    final input = file.openSync();
    try {
      if (_uint16(input.readSync(2)) != 0xffd8) {
        throw const FormatException('not a JPEG');
      }
      var orientation = 1;
      while (true) {
        var marker = input.readByteSync();
        if (marker != 0xff) throw const FormatException('invalid JPEG marker');
        while (marker == 0xff) {
          marker = input.readByteSync();
        }
        if (marker == -1 || marker == 0xda || marker == 0xd9) {
          throw const FormatException('JPEG without frame header');
        }
        final length = _uint16(input.readSync(2)) - 2;
        final isFrameHeader =
            marker >= 0xc0 &&
            marker <= 0xcf &&
            marker != 0xc4 &&
            marker != 0xc8 &&
            marker != 0xcc;
        if (isFrameHeader) {
          final frame = ByteData.sublistView(input.readSync(length));
          return SphereJpegHeader(
            width: frame.getUint16(3),
            height: frame.getUint16(1),
            orientation: orientation,
          );
        }
        if (marker == 0xe1) {
          orientation = _exifOrientation(input.readSync(length)) ?? orientation;
        } else {
          input.setPositionSync(input.positionSync() + length);
        }
      }
    } on RangeError {
      throw const FormatException('truncated JPEG');
    } finally {
      input.closeSync();
    }
  }

  static int _uint16(Uint8List bytes) =>
      ByteData.sublistView(bytes).getUint16(0);

  static int? _exifOrientation(Uint8List segment) {
    const tiff = 6; // after "Exif\0\0"
    if (segment.length < tiff + 8 ||
        String.fromCharCodes(segment, 0, 4) != 'Exif') {
      return null;
    }
    final data = ByteData.sublistView(segment);
    final endian = segment[tiff] == 0x49 ? Endian.little : Endian.big;
    final directory = tiff + data.getUint32(tiff + 4, endian);
    if (directory + 2 > segment.length) return null;
    final entries = data.getUint16(directory, endian);
    for (var i = 0; i < entries; i++) {
      final entry = directory + 2 + i * 12;
      if (entry + 12 > segment.length) return null;
      if (data.getUint16(entry, endian) == 0x0112) {
        final value = data.getUint16(entry + 8, endian);
        return value >= 1 && value <= 8 ? value : null;
      }
    }
    return null;
  }
}

/// Port of the native compositors' `intrinsics()`: calibration values are moved
/// from the sensor array to the upright photo, or derived from the session FOV.
SphereCameraIntrinsics uprightIntrinsics({
  required SphereJpegHeader header,
  required double horizontalFov,
  required double verticalFov,
  SphereCameraCalibration? calibration,
}) {
  final width = header.uprightWidth;
  final height = header.uprightHeight;
  final raw = calibration?.intrinsicCalibration ?? const <double>[];
  if (raw.length < 4) {
    double focal(int size, double fov) =>
        size / (2 * math.tan(fov * math.pi / 360));
    return SphereCameraIntrinsics(
      fx: focal(width, horizontalFov),
      fy: focal(height, verticalFov),
      cx: (width - 1) / 2,
      cy: (height - 1) / 2,
    );
  }

  var refWidth = (calibration!.jpegWidth ?? 0).toDouble();
  var refHeight = (calibration.jpegHeight ?? 0).toDouble();
  final array = calibration.activeArray;
  if ((refWidth <= 0 || refHeight <= 0) && array != null && array.length >= 4) {
    refWidth = (array[2] - array[0]).toDouble();
    refHeight = (array[3] - array[1]).toDouble();
  }
  if (refWidth <= 0 || refHeight <= 0) {
    refWidth = width.toDouble();
    refHeight = height.toDouble();
  }

  var [fx, fy, cx, cy, ...] = raw;
  if (width < height && refWidth > refHeight) {
    (fx, fy) = (fy, fx);
    (cx, cy) = header.orientation == 8
        ? (cy, refWidth - 1 - cx)
        : (refHeight - 1 - cy, cx);
    (refWidth, refHeight) = (refHeight, refWidth);
  }

  // The photo may be a center crop of the reference area (16:9 from 4:3).
  final aspect = width / height;
  if (refWidth / refHeight > aspect) {
    final cropped = refHeight * aspect;
    cx -= (refWidth - cropped) / 2;
    refWidth = cropped;
  } else {
    final cropped = refWidth / aspect;
    cy -= (refHeight - cropped) / 2;
    refHeight = cropped;
  }
  final sx = width / refWidth;
  final sy = height / refHeight;
  return SphereCameraIntrinsics(
    fx: fx * sx,
    fy: fy * sy,
    cx: cx * sx,
    cy: cy * sy,
  );
}
