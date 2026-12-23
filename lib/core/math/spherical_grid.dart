import 'dart:math' as math;

import 'package:vector_math/vector_math_64.dart';

import 'quaternion_math.dart';

class SphericalGridNode {
  SphericalGridNode({
    required this.id,
    required this.thetaRad,
    required this.phiRad,
    required this.latitudeDeg,
    required this.ringIndex,
  }) : unitVector = QuaternionMath.sphericalToUnitVector(
         thetaRad: thetaRad,
         phiRad: phiRad,
       );

  final String id;
  final double thetaRad;
  final double phiRad;
  final double latitudeDeg;
  final int ringIndex;
  final Vector3 unitVector;
}

class SphericalNodeMatch {
  const SphericalNodeMatch({
    required this.node,
    required this.alphaRad,
  });

  final SphericalGridNode node;
  final double alphaRad;

  double get alphaDeg => alphaRad * QuaternionMath.radToDeg;
}

class SphericalGrid {
  SphericalGrid._(this.nodes);

  factory SphericalGrid.standardRings({
    double initialAzimuthRad = 0.0,
    int equatorCount = 8,
    int midRingCount = 6,
  }) {
    if (equatorCount < 3 || midRingCount < 3) {
      throw ArgumentError('Ring counts must be at least 3.');
    }

    final nodes = <SphericalGridNode>[];

    void addRing({
      required String prefix,
      required double latitudeDeg,
      required int count,
      required int ringIndex,
      double phaseOffsetFraction = 0.0,
    }) {
      final phiRad = latitudeDeg * QuaternionMath.degToRad;
      final stepRad = (2.0 * math.pi) / count;
      for (var i = 0; i < count; i++) {
        final thetaRad = QuaternionMath.wrapPi(
          initialAzimuthRad + (i + phaseOffsetFraction) * stepRad,
        );
        nodes.add(
          SphericalGridNode(
            id: '${prefix}_$i',
            thetaRad: thetaRad,
            phiRad: phiRad,
            latitudeDeg: latitudeDeg,
            ringIndex: ringIndex,
          ),
        );
      }
    }

    addRing(
      prefix: 'ring_0',
      latitudeDeg: 0.0,
      count: equatorCount,
      ringIndex: 0,
    );
    addRing(
      prefix: 'ring_p45',
      latitudeDeg: 45.0,
      count: midRingCount,
      ringIndex: 1,
      phaseOffsetFraction: 0.5,
    );
    addRing(
      prefix: 'ring_n45',
      latitudeDeg: -45.0,
      count: midRingCount,
      ringIndex: 2,
      phaseOffsetFraction: 0.5,
    );

    nodes.add(
      SphericalGridNode(
        id: 'pole_zenith',
        thetaRad: QuaternionMath.wrapPi(initialAzimuthRad),
        phiRad: math.pi / 2.0,
        latitudeDeg: 90.0,
        ringIndex: 3,
      ),
    );
    nodes.add(
      SphericalGridNode(
        id: 'pole_nadir',
        thetaRad: QuaternionMath.wrapPi(initialAzimuthRad),
        phiRad: -math.pi / 2.0,
        latitudeDeg: -90.0,
        ringIndex: 4,
      ),
    );

    return SphericalGrid._(List<SphericalGridNode>.unmodifiable(nodes));
  }

  factory SphericalGrid.fromNodes(Iterable<SphericalGridNode> nodes) {
    final list = List<SphericalGridNode>.unmodifiable(nodes);
    final seen = <String>{};
    for (final node in list) {
      if (!seen.add(node.id)) {
        throw ArgumentError('Duplicate node id: ${node.id}');
      }
    }
    return SphericalGrid._(list);
  }

  final List<SphericalGridNode> nodes;
  final Set<String> _capturedIds = <String>{};

  int get totalCount => nodes.length;
  int get capturedCount => _capturedIds.length;
  bool get isComplete => capturedCount == totalCount && totalCount > 0;
  double get progress => totalCount == 0 ? 0.0 : capturedCount / totalCount;

  bool isCaptured(String nodeId) => _capturedIds.contains(nodeId);

  bool markCaptured(String nodeId) {
    if (!nodes.any((node) => node.id == nodeId)) {
      return false;
    }
    return _capturedIds.add(nodeId);
  }

  bool unmarkCaptured(String nodeId) => _capturedIds.remove(nodeId);

  void reset() => _capturedIds.clear();

  SphericalNodeMatch? nearestUncaptured(Vector3 cameraForward) {
    SphericalNodeMatch? best;
    for (final node in nodes) {
      if (_capturedIds.contains(node.id)) {
        continue;
      }
      final alpha = QuaternionMath.angularSeparationRad(
        cameraForward,
        node.unitVector,
      );
      if (best == null || alpha < best.alphaRad) {
        best = SphericalNodeMatch(node: node, alphaRad: alpha);
      }
    }
    return best;
  }

  SphericalNodeMatch? matchNode(String nodeId, Vector3 cameraForward) {
    for (final node in nodes) {
      if (node.id == nodeId) {
        return SphericalNodeMatch(
          node: node,
          alphaRad: QuaternionMath.angularSeparationRad(
            cameraForward,
            node.unitVector,
          ),
        );
      }
    }
    return null;
  }
}
