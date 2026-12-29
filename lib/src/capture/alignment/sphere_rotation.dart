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
}

/// Unit quaternion mapping camera vectors to world vectors.
///
/// Same convention as `session.json` and the native compositors: wxyz order,
/// optical axis on -Z, and the conjugate projects world directions.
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

/// Least-squares rotation R such that `R.rotate(from[i]) ≈ to[i]` (Horn 1987).
///
/// This intentionally differs from `SpherePoseRefiner.wahba` on Android in two
/// ways: that version builds the matrix with the opposite sign, so it returns
/// the inverse rotation, and its 24 power iterations do not converge for the
/// narrow bundles of bearings seen by a single photo.
SphereRotation solveRotation(List<SphereVector> from, List<SphereVector> to) {
  assert(from.length == to.length && from.isNotEmpty);
  var xx = .0, xy = .0, xz = .0;
  var yx = .0, yy = .0, yz = .0;
  var zx = .0, zy = .0, zz = .0;
  for (var i = 0; i < from.length; i++) {
    final a = from[i];
    final b = to[i];
    xx += a.x * b.x;
    xy += a.x * b.y;
    xz += a.x * b.z;
    yx += a.y * b.x;
    yy += a.y * b.y;
    yz += a.y * b.z;
    zx += a.z * b.x;
    zy += a.z * b.y;
    zz += a.z * b.z;
  }
  return _dominantEigenvector([
    [xx + yy + zz, yz - zy, zx - xz, xy - yx],
    [yz - zy, xx - yy - zz, xy + yx, zx + xz],
    [zx - xz, xy + yx, -xx + yy - zz, yz + zy],
    [xy - yx, zx + xz, yz + zy, -xx - yy + zz],
  ]);
}

/// Jacobi eigenvalue iteration on a symmetric 4x4 matrix (modified in place).
SphereRotation _dominantEigenvector(List<List<double>> m) {
  final v = [
    for (var r = 0; r < 4; r++) [for (var c = 0; c < 4; c++) r == c ? 1.0 : .0],
  ];
  for (var sweep = 0; sweep < 20; sweep++) {
    var offDiagonal = .0;
    var diagonal = .0;
    for (var p = 0; p < 4; p++) {
      diagonal += m[p][p] * m[p][p];
      for (var q = p + 1; q < 4; q++) {
        offDiagonal += m[p][q] * m[p][q];
      }
    }
    if (offDiagonal <= 1e-28 * diagonal) break;
    for (var p = 0; p < 3; p++) {
      for (var q = p + 1; q < 4; q++) {
        if (m[p][q] == 0) continue;
        final theta = (m[q][q] - m[p][p]) / (2 * m[p][q]);
        final t =
            (theta < 0 ? -1 : 1) / (theta.abs() + math.sqrt(theta * theta + 1));
        final c = 1 / math.sqrt(t * t + 1);
        final s = t * c;
        for (var k = 0; k < 4; k++) {
          final kp = m[k][p];
          final kq = m[k][q];
          m[k][p] = c * kp - s * kq;
          m[k][q] = s * kp + c * kq;
        }
        for (var k = 0; k < 4; k++) {
          final pk = m[p][k];
          final qk = m[q][k];
          m[p][k] = c * pk - s * qk;
          m[q][k] = s * pk + c * qk;
          final vp = v[k][p];
          final vq = v[k][q];
          v[k][p] = c * vp - s * vq;
          v[k][q] = s * vp + c * vq;
        }
      }
    }
  }
  var best = 0;
  for (var i = 1; i < 4; i++) {
    if (m[i][i] > m[best][best]) best = i;
  }
  return SphereRotation(
    v[0][best],
    v[1][best],
    v[2][best],
    v[3][best],
  ).normalized();
}
