import 'dart:math' as math;

import 'package:flutter_test/flutter_test.dart';
import 'package:sphere_360/sphere_360.dart';
import 'package:vector_math/vector_math_64.dart';

void main() {
  group('QuaternionMath', () {
    test('normalizes arbitrary quaternions to unit length', () {
      final q = QuaternionMath.fromXYZW(1.0, 2.0, 3.0, 4.0);
      expect(q.length, closeTo(1.0, 1e-9));
    });

    test('maps spherical coordinates to 2:1 equirectangular 2048x1024 accurately', () {
      final center = QuaternionMath.sphericalToEquirectangular(
        thetaRad: 0.0,
        phiRad: 0.0,
        width: 2048,
        height: 1024,
      );
      expect(center.u, closeTo(1024.0, 1e-6));
      expect(center.v, closeTo(512.0, 1e-6));

      final zenithLeft = QuaternionMath.sphericalToEquirectangular(
        thetaRad: -math.pi,
        phiRad: math.pi / 2.0,
        width: 2048,
        height: 1024,
      );
      expect(zenithLeft.u, closeTo(0.0, 1e-6));
      expect(zenithLeft.v, closeTo(0.0, 1e-6));

      final nadirCenter = QuaternionMath.sphericalToEquirectangular(
        thetaRad: 0.0,
        phiRad: -math.pi / 2.0,
        width: 2048,
        height: 1024,
      );
      expect(nadirCenter.u, closeTo(1024.0, 1e-6));
      expect(nadirCenter.v, closeTo(1024.0, 1e-6));

      final roundTrip = QuaternionMath.equirectangularToSpherical(
        u: 1536.0,
        v: 256.0,
        width: 2048,
        height: 1024,
      );
      expect(roundTrip.thetaRad, closeTo(math.pi / 2.0, 1e-6));
      expect(roundTrip.phiRad, closeTo(math.pi / 4.0, 1e-6));
    });

    test('computes angular separation cleanly at zenith and nadir without gimbal lock', () {
      final zenith = QuaternionMath.sphericalToUnitVector(
        thetaRad: 0.0,
        phiRad: math.pi / 2.0,
      );
      final nearZenith = QuaternionMath.sphericalToUnitVector(
        thetaRad: 1.9,
        phiRad: (88.0 * math.pi) / 180.0,
      );
      final alphaDeg = QuaternionMath.angularSeparationDeg(nearZenith, zenith);
      expect(alphaDeg, closeTo(2.0, 1e-4));

      final nadir = QuaternionMath.sphericalToUnitVector(
        thetaRad: 0.0,
        phiRad: -math.pi / 2.0,
      );
      expect(
        QuaternionMath.angularSeparationDeg(zenith, nadir),
        closeTo(180.0, 1e-6),
      );
    });
  });

  group('SphericalGrid', () {
    test('generates latitude rings at 0, +45, -45, +90, and -90 degrees', () {
      final grid = SphericalGrid.standardRings(
        equatorCount: 8,
        midRingCount: 6,
      );

      expect(grid.totalCount, 22);
      expect(grid.nodes.where((n) => n.latitudeDeg == 0.0), hasLength(8));
      expect(grid.nodes.where((n) => n.latitudeDeg == 45.0), hasLength(6));
      expect(grid.nodes.where((n) => n.latitudeDeg == -45.0), hasLength(6));
      expect(grid.nodes.where((n) => n.latitudeDeg == 90.0), hasLength(1));
      expect(grid.nodes.where((n) => n.latitudeDeg == -90.0), hasLength(1));

      for (final node in grid.nodes) {
        expect(node.unitVector.length, closeTo(1.0, 1e-9));
      }
    });

    test('finds nearest uncaptured node using 3D unit vector dot product', () {
      final grid = SphericalGrid.standardRings();
      final matchZenith = grid.nearestUncaptured(Vector3(0.0, 0.0, 1.0));
      expect(matchZenith, isNotNull);
      expect(matchZenith!.node.id, 'pole_zenith');
      expect(matchZenith.alphaDeg, closeTo(0.0, 1e-6));

      grid.markCaptured('pole_zenith');
      final nextMatch = grid.nearestUncaptured(Vector3(0.0, 0.0, 1.0));
      expect(nextMatch, isNotNull);
      expect(nextMatch!.node.latitudeDeg, 45.0);
      expect(nextMatch.alphaDeg, closeTo(45.0, 1e-4));
    });
  });
}
