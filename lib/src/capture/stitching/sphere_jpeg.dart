import 'dart:convert';
import 'dart:typed_data';

/// EXIF orientation and color profile of a JPEG, read without decoding pixels.
class SphereJpegMetadata {
  const SphereJpegMetadata._(this.orientation, this.colorProfile);

  /// EXIF orientation, 1 to 8.
  final int orientation;

  /// Complete APP2 `ICC_PROFILE` segments, markers included; often empty.
  final Uint8List colorProfile;

  static SphereJpegMetadata read(Uint8List jpeg) {
    var orientation = 1;
    final profile = BytesBuilder();
    final data = ByteData.sublistView(jpeg);
    var offset = 2;
    while (offset + 4 <= jpeg.length && jpeg[offset] == 0xff) {
      final marker = jpeg[offset + 1];
      if (marker == 0xff) {
        offset++; // Fill byte.
        continue;
      }
      if (marker == 0xda || marker == 0xd9) break;
      final end = offset + 2 + data.getUint16(offset + 2);
      if (end > jpeg.length) break;
      final payload = Uint8List.sublistView(jpeg, offset + 4, end);
      if (marker == 0xe1 && _startsWith(payload, 'Exif\u0000')) {
        orientation = _exifOrientation(payload) ?? orientation;
      } else if (marker == 0xe2 && _startsWith(payload, 'ICC_PROFILE\u0000')) {
        profile.add(Uint8List.sublistView(jpeg, offset, end));
      }
      offset = end;
    }
    return SphereJpegMetadata._(orientation, profile.takeBytes());
  }

  static bool _startsWith(Uint8List bytes, String text) {
    if (bytes.length < text.length) return false;
    for (var i = 0; i < text.length; i++) {
      if (bytes[i] != text.codeUnitAt(i)) return false;
    }
    return true;
  }

  static int? _exifOrientation(Uint8List segment) {
    const tiff = 6; // After "Exif\0\0".
    if (segment.length < tiff + 8) return null;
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

/// Adds the GPano metadata that makes viewers open the image as a 360° photo,
/// and the photos' color profile, since the pixels are still in that space.
Uint8List addPanoramaMetadata(
  Uint8List jpeg, {
  required int width,
  required int height,
  required Uint8List colorProfile,
}) {
  final xmp = utf8.encode(
    'http://ns.adobe.com/xap/1.0/\u0000'
    '<x:xmpmeta xmlns:x="adobe:ns:meta/">'
    '<rdf:RDF xmlns:rdf="http://www.w3.org/1999/02/22-rdf-syntax-ns#">'
    '<rdf:Description rdf:about="" '
    'xmlns:GPano="http://ns.google.com/photos/1.0/panorama/" '
    'GPano:UsePanoramaViewer="True" '
    'GPano:ProjectionType="equirectangular" '
    'GPano:FullPanoWidthPixels="$width" '
    'GPano:FullPanoHeightPixels="$height" '
    'GPano:CroppedAreaImageWidthPixels="$width" '
    'GPano:CroppedAreaImageHeightPixels="$height" '
    'GPano:CroppedAreaLeftPixels="0" '
    'GPano:CroppedAreaTopPixels="0" />'
    '</rdf:RDF></x:xmpmeta>',
  );
  final length = xmp.length + 2;
  // A JFIF header, when present, has to stay right after the start marker.
  final hasJfif = jpeg[2] == 0xff && jpeg[3] == 0xe0;
  final start = hasJfif ? 4 + ((jpeg[4] << 8) | jpeg[5]) : 2;
  return (BytesBuilder(copy: false)
        ..add(Uint8List.sublistView(jpeg, 0, start))
        ..add([0xff, 0xe1, length >> 8, length & 0xff])
        ..add(xmp)
        ..add(colorProfile)
        ..add(Uint8List.sublistView(jpeg, start)))
      .takeBytes();
}
