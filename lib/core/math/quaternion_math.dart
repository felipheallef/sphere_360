import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

class EulerAnglesRad {
  const EulerAnglesRad({
    required this.yawRad,
    required this.pitchRad,
    required this.rollRad,
  });

  final double yawRad;
  final double pitchRad;
  final double rollRad;
}

class SphericalCoordinates {
  const SphericalCoordinates({
    required this.thetaRad,
    required this.phiRad,
  });

  final double thetaRad;
  final double phiRad;

  double get thetaDeg => thetaRad * 180.0 / math.pi;
  double get phiDeg => phiRad * 180.0 / math.pi;
}

class EquirectangularPoint {
  const EquirectangularPoint({
    required this.u,
    required this.v,
  });

  final double u;
  final double v;
}

class QuaternionMath {
  const QuaternionMath._();

  static const double radToDeg = 180.0 / math.pi;
  static const double degToRad = math.pi / 180.0;

  static Quaternion normalize(Quaternion q) {
    final len = q.length;
    if (!len.isFinite || len < 1e-12) {
      return Quaternion.identity();
    }
    return Quaternion(q.x / len, q.y / len, q.z / len, q.w / len);
  }

  static Quaternion fromXYZW(double x, double y, double z, double w) {
    return normalize(Quaternion(x, y, z, w));
  }

  static Quaternion fromRotationMatrix(Matrix3 rotation) {
    return normalize(Quaternion.fromRotation(rotation));
  }

  static Quaternion fromEulerRad({
    required double yawRad,
    required double pitchRad,
    required double rollRad,
  }) {
    final cy = math.cos(yawRad * 0.5);
    final sy = math.sin(yawRad * 0.5);
    final cp = math.cos(pitchRad * 0.5);
    final sp = math.sin(pitchRad * 0.5);
    final cr = math.cos(rollRad * 0.5);
    final sr = math.sin(rollRad * 0.5);

    final w = cr * cp * cy + sr * sp * sy;
    final x = sr * cp * cy - cr * sp * sy;
    final y = cr * sp * cy + sr * cp * sy;
    final z = cr * cp * sy - sr * sp * cy;
    return normalize(Quaternion(x, y, z, w));
  }

  static EulerAnglesRad toEulerRad(Quaternion quaternion) {
    final q = normalize(quaternion);
    final sinrCosp = 2.0 * (q.w * q.x + q.y * q.z);
    final cosrCosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    final rollRad = math.atan2(sinrCosp, cosrCosp);

    final sinp = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0);
    final pitchRad = math.asin(sinp);

    final sinyCosp = 2.0 * (q.w * q.z + q.x * q.y);
    final cosyCosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    final yawRad = math.atan2(sinyCosp, cosyCosp);

    return EulerAnglesRad(
      yawRad: yawRad,
      pitchRad: pitchRad,
      rollRad: rollRad,
    );
  }

  static Vector3 rotateVector(Quaternion orientation, Vector3 vector) {
    final q = normalize(orientation);
    return q.rotate(vector.clone());
  }

  static Vector3 cameraForwardVector(Quaternion orientation) {
    final v = rotateVector(orientation, Vector3(0.0, 0.0, -1.0));
    final len = v.length;
    if (!len.isFinite || len < 1e-12) {
      return Vector3(0.0, 0.0, -1.0);
    }
    return v / len;
  }

  static Vector3 cameraUpVector(Quaternion orientation) {
    final v = rotateVector(orientation, Vector3(0.0, 1.0, 0.0));
    final len = v.length;
    return (!len.isFinite || len < 1e-12) ? Vector3(0.0, 1.0, 0.0) : v / len;
  }

  static Vector3 cameraRightVector(Quaternion orientation) {
    final v = rotateVector(orientation, Vector3(1.0, 0.0, 0.0));
    final len = v.length;
    return (!len.isFinite || len < 1e-12) ? Vector3(1.0, 0.0, 0.0) : v / len;
  }

  static Vector3 worldToCamera(Quaternion orientation, Vector3 worldVector) {
    final qInv = normalize(orientation).conjugated();
    return qInv.rotate(worldVector.clone());
  }

  static Vector3 sphericalToUnitVector({
    required double thetaRad,
    required double phiRad,
  }) {
    final cosPhi = math.cos(phiRad);
    return Vector3(
      cosPhi * math.sin(thetaRad),
      cosPhi * math.cos(thetaRad),
      math.sin(phiRad),
    );
  }

  static SphericalCoordinates unitVectorToSpherical(Vector3 vector) {
    final len = vector.length;
    if (!len.isFinite || len < 1e-12) {
      return const SphericalCoordinates(thetaRad: 0.0, phiRad: 0.0);
    }
    final nx = vector.x / len;
    final ny = vector.y / len;
    final nz = (vector.z / len).clamp(-1.0, 1.0);
    return SphericalCoordinates(
      thetaRad: math.atan2(nx, ny),
      phiRad: math.asin(nz),
    );
  }

  static double angularSeparationRad(Vector3 vCam, Vector3 vTarget) {
    final lenCam = vCam.length;
    final lenTarget = vTarget.length;
    if (lenCam < 1e-12 || lenTarget < 1e-12) {
      return math.pi;
    }
    final dot = (vCam.dot(vTarget) / (lenCam * lenTarget)).clamp(-1.0, 1.0);
    return math.acos(dot);
  }

  static double angularSeparationDeg(Vector3 vCam, Vector3 vTarget) {
    return angularSeparationRad(vCam, vTarget) * radToDeg;
  }

  static double quaternionAngularDistanceRad(Quaternion a, Quaternion b) {
    final na = normalize(a);
    final nb = normalize(b);
    final dot = (na.x * nb.x + na.y * nb.y + na.z * nb.z + na.w * nb.w)
        .abs()
        .clamp(0.0, 1.0);
    return 2.0 * math.acos(dot);
  }

  static double angularVelocityRadPerSec(
    Quaternion previous,
    Quaternion current,
    double deltaSeconds,
  ) {
    if (!deltaSeconds.isFinite || deltaSeconds <= 0.0) {
      return double.infinity;
    }
    return quaternionAngularDistanceRad(previous, current) / deltaSeconds;
  }

  static double wrapPi(double angleRad) {
    var wrapped = (angleRad + math.pi) % (2.0 * math.pi);
    if (wrapped < 0.0) {
      wrapped += 2.0 * math.pi;
    }
    return wrapped - math.pi;
  }

  static EquirectangularPoint sphericalToEquirectangular({
    required double thetaRad,
    required double phiRad,
    required int width,
    required int height,
  }) {
    final theta = wrapPi(thetaRad);
    final phi = phiRad.clamp(-math.pi / 2.0, math.pi / 2.0);
    final u = ((theta + math.pi) / (2.0 * math.pi)) * width;
    final v = ((math.pi / 2.0 - phi) / math.pi) * height;
    return EquirectangularPoint(u: u, v: v);
  }

  static SphericalCoordinates equirectangularToSpherical({
    required double u,
    required double v,
    required int width,
    required int height,
  }) {
    final thetaRad = (u / width) * 2.0 * math.pi - math.pi;
    final phiRad = (math.pi / 2.0 - (v / height) * math.pi)
        .clamp(-math.pi / 2.0, math.pi / 2.0);
    return SphericalCoordinates(thetaRad: thetaRad, phiRad: phiRad);
  }
}
