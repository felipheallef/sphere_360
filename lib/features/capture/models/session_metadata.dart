import 'package:vector_math/vector_math_64.dart';

import '../../../core/math/quaternion_math.dart';

class FrameQuaternionData {
  const FrameQuaternionData({
    required this.x,
    required this.y,
    required this.z,
    required this.w,
  });

  factory FrameQuaternionData.fromQuaternion(Quaternion q) {
    final n = QuaternionMath.normalize(q);
    return FrameQuaternionData(x: n.x, y: n.y, z: n.z, w: n.w);
  }

  factory FrameQuaternionData.fromJson(Map<String, dynamic> json) {
    return FrameQuaternionData(
      x: (json['x'] as num).toDouble(),
      y: (json['y'] as num).toDouble(),
      z: (json['z'] as num).toDouble(),
      w: (json['w'] as num).toDouble(),
    );
  }

  final double x;
  final double y;
  final double z;
  final double w;

  Quaternion toQuaternion() => QuaternionMath.fromXYZW(x, y, z, w);

  Map<String, dynamic> toJson() => {
    'x': x,
    'y': y,
    'z': z,
    'w': w,
  };
}

class FrameFovData {
  const FrameFovData({
    required this.horizontalDeg,
    required this.verticalDeg,
  });

  factory FrameFovData.fromJson(Object? raw) {
    if (raw is Map) {
      final h = (raw['horizontalDeg'] as num?)?.toDouble() ?? 70.0;
      final v = (raw['verticalDeg'] as num?)?.toDouble() ?? 55.0;
      return FrameFovData(horizontalDeg: h, verticalDeg: v);
    }
    if (raw is num) {
      final value = raw.toDouble();
      return FrameFovData(horizontalDeg: value, verticalDeg: value);
    }
    return const FrameFovData(horizontalDeg: 70.0, verticalDeg: 55.0);
  }

  final double horizontalDeg;
  final double verticalDeg;

  Map<String, dynamic> toJson() => {
    'horizontalDeg': horizontalDeg,
    'verticalDeg': verticalDeg,
  };
}

class FramePoseMetadata {
  const FramePoseMetadata({
    required this.id,
    required this.filePath,
    required this.yawRad,
    required this.pitchRad,
    required this.rollRad,
    required this.quaternion,
    required this.fov,
    required this.timestampMs,
  });

  factory FramePoseMetadata.fromQuaternion({
    required String id,
    required String filePath,
    required Quaternion quaternion,
    required FrameFovData fov,
    required int timestampMs,
  }) {
    final normalized = QuaternionMath.normalize(quaternion);
    final euler = QuaternionMath.toEulerRad(normalized);
    return FramePoseMetadata(
      id: id,
      filePath: filePath,
      yawRad: euler.yawRad,
      pitchRad: euler.pitchRad,
      rollRad: euler.rollRad,
      quaternion: FrameQuaternionData.fromQuaternion(normalized),
      fov: fov,
      timestampMs: timestampMs,
    );
  }

  factory FramePoseMetadata.fromJson(Map<String, dynamic> json) {
    return FramePoseMetadata(
      id: json['id'] as String,
      filePath: json['filePath'] as String,
      yawRad: (json['yawRad'] as num).toDouble(),
      pitchRad: (json['pitchRad'] as num).toDouble(),
      rollRad: (json['rollRad'] as num).toDouble(),
      quaternion: FrameQuaternionData.fromJson(
        Map<String, dynamic>.from(json['quaternion'] as Map),
      ),
      fov: FrameFovData.fromJson(json['fov']),
      timestampMs: (json['timestampMs'] as num).toInt(),
    );
  }

  final String id;
  final String filePath;
  final double yawRad;
  final double pitchRad;
  final double rollRad;
  final FrameQuaternionData quaternion;
  final FrameFovData fov;
  final int timestampMs;

  Map<String, dynamic> toJson() => {
    'id': id,
    'filePath': filePath,
    'yawRad': yawRad,
    'pitchRad': pitchRad,
    'rollRad': rollRad,
    'quaternion': quaternion.toJson(),
    'fov': fov.toJson(),
    'timestampMs': timestampMs,
  };
}

class SessionMetadata {
  const SessionMetadata({
    required this.sessionId,
    required this.createdAtMs,
    required this.frames,
    this.cameraId,
    this.lensLabel,
    this.targetWidth = 2048,
    this.targetHeight = 1024,
    this.exposureLocked = false,
    this.focusLocked = false,
  });

  static const String fileName = 'session_metadata.json';

  factory SessionMetadata.fromJson(Map<String, dynamic> json) {
    final rawFrames = json['frames'] as List? ?? const [];
    return SessionMetadata(
      sessionId: json['sessionId'] as String,
      createdAtMs: (json['createdAtMs'] as num).toInt(),
      cameraId: json['cameraId'] as String?,
      lensLabel: json['lensLabel'] as String?,
      targetWidth: (json['targetWidth'] as num?)?.toInt() ?? 2048,
      targetHeight: (json['targetHeight'] as num?)?.toInt() ?? 1024,
      exposureLocked: json['exposureLocked'] as bool? ?? false,
      focusLocked: json['focusLocked'] as bool? ?? false,
      frames: [
        for (final entry in rawFrames)
          if (entry is Map)
            FramePoseMetadata.fromJson(Map<String, dynamic>.from(entry)),
      ],
    );
  }

  final String sessionId;
  final int createdAtMs;
  final String? cameraId;
  final String? lensLabel;
  final int targetWidth;
  final int targetHeight;
  final bool exposureLocked;
  final bool focusLocked;
  final List<FramePoseMetadata> frames;

  SessionMetadata copyWith({
    String? cameraId,
    String? lensLabel,
    int? targetWidth,
    int? targetHeight,
    bool? exposureLocked,
    bool? focusLocked,
    List<FramePoseMetadata>? frames,
  }) {
    return SessionMetadata(
      sessionId: sessionId,
      createdAtMs: createdAtMs,
      cameraId: cameraId ?? this.cameraId,
      lensLabel: lensLabel ?? this.lensLabel,
      targetWidth: targetWidth ?? this.targetWidth,
      targetHeight: targetHeight ?? this.targetHeight,
      exposureLocked: exposureLocked ?? this.exposureLocked,
      focusLocked: focusLocked ?? this.focusLocked,
      frames: frames ?? this.frames,
    );
  }

  Map<String, dynamic> toJson() => {
    'sessionId': sessionId,
    'createdAtMs': createdAtMs,
    'cameraId': cameraId,
    'lensLabel': lensLabel,
    'targetWidth': targetWidth,
    'targetHeight': targetHeight,
    'exposureLocked': exposureLocked,
    'focusLocked': focusLocked,
    'frames': [for (final frame in frames) frame.toJson()],
  };
}
