import 'dart:math' as math;

class SphereVector {
  const SphereVector(this.x, this.y, this.z);

  final double x;
  final double y;
  final double z;

  double dot(SphereVector other) => x * other.x + y * other.y + z * other.z;

  SphereVector normalized() {
    final length = math.sqrt(dot(this));
    return SphereVector(x / length, y / length, z / length);
  }

  /// Angle in radians.
  double angleTo(SphereVector other) =>
      math.acos(normalized().dot(other.normalized()).clamp(-1.0, 1.0));
}

/// Unit quaternion mapping camera vectors to world vectors.
///
/// Same convention as `session.json` and the C++ core: wxyz order, optical axis
/// on -Z, world Z up.
class SphereRotation {
  const SphereRotation(this.w, this.x, this.y, this.z);

  static const identity = SphereRotation(1, 0, 0, 0);

  factory SphereRotation.axisAngle(SphereVector axis, double radians) {
    final unit = axis.normalized();
    final s = math.sin(radians / 2);
    return SphereRotation(
      math.cos(radians / 2),
      unit.x * s,
      unit.y * s,
      unit.z * s,
    );
  }

  final double w;
  final double x;
  final double y;
  final double z;

  SphereRotation get conjugate => SphereRotation(w, -x, -y, -z);

  SphereRotation normalized() {
    final n = math.sqrt(w * w + x * x + y * y + z * z);
    return SphereRotation(w / n, x / n, y / n, z / n);
  }

  SphereRotation operator *(SphereRotation o) => SphereRotation(
    w * o.w - x * o.x - y * o.y - z * o.z,
    w * o.x + x * o.w + y * o.z - z * o.y,
    w * o.y - x * o.z + y * o.w + z * o.x,
    w * o.z + x * o.y - y * o.x + z * o.w,
  ).normalized();

  SphereVector rotate(SphereVector v) {
    final tx = 2 * (y * v.z - z * v.y);
    final ty = 2 * (z * v.x - x * v.z);
    final tz = 2 * (x * v.y - y * v.x);
    return SphereVector(
      v.x + w * tx + y * tz - z * ty,
      v.y + w * ty + z * tx - x * tz,
      v.z + w * tz + x * ty - y * tx,
    );
  }

  /// Angle in radians between two rotations; q and -q are the same rotation.
  double angleTo(SphereRotation o) {
    final d = conjugate * o;
    final sine = math.sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    return 2 * math.atan2(sine, d.w.abs());
  }

  SphereRotation slerp(SphereRotation other, double t) {
    var target = other;
    var dot = w * other.w + x * other.x + y * other.y + z * other.z;
    if (dot < 0) {
      target = SphereRotation(-other.w, -other.x, -other.y, -other.z);
      dot = -dot;
    }
    var a = 1 - t;
    var b = t;
    if (dot <= .9995) {
      final theta = math.acos(dot);
      a = math.sin((1 - t) * theta) / math.sin(theta);
      b = math.sin(t * theta) / math.sin(theta);
    }
    return SphereRotation(
      w * a + target.w * b,
      x * a + target.x * b,
      y * a + target.y * b,
      z * a + target.z * b,
    ).normalized();
  }
}
