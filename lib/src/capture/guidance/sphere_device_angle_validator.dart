import 'dart:math' as math;

import '../../orientation/sphere_orientation.dart';
import 'sphere_capture_guide.dart';

const _radToDeg = 180.0 / math.pi;

/// Resultado imutável da validação de inclinação lateral (roll) do dispositivo
/// comparada ao ângulo de referência da primeira fotografia capturada.
class SphereDeviceAngleValidation {
  const SphereDeviceAngleValidation({
    required this.currentRollDegrees,
    required this.referenceRollDegrees,
    required this.deviationDegrees,
    required this.maxAllowedDeviationDegrees,
    required this.isValid,
    this.isExemptAtPole = false,
    this.hasInitialReference = false,
  });

  /// Inclinação lateral atual do aparelho em graus (+ = inclinado à direita,
  /// - = inclinado à esquerda) em relação à gravidade.
  final double currentRollDegrees;

  /// Ângulo lateral de referência (0° antes da 1ª foto; roll real da 1ª foto
  /// após a captura inicial).
  final double referenceRollDegrees;

  /// Diferença assinada ([-180, 180]) entre [currentRollDegrees] e
  /// [referenceRollDegrees].
  final double deviationDegrees;

  /// Margem de erro segura (em graus) que não introduz distorção significativa
  /// na costura equiretangular.
  final double maxAllowedDeviationDegrees;

  /// Indica se a inclinação atual está dentro da margem aceitável.
  final bool isValid;

  /// `true` quando o aparelho aponta próximo ao zênite ou nadir (|elevação| >=
  /// limiar polar), onde o roll em relação à gravidade é geometricamente
  /// singular e portanto isento da checagem.
  final bool isExemptAtPole;

  /// `true` quando a comparação já usa o ângulo real capturado na Foto #1.
  final bool hasInitialReference;

  double get absoluteDeviationDegrees => deviationDegrees.abs();

  /// Instrução acessível e direta para corrigir o ângulo quando fora da margem.
  String? get guidanceMessage {
    if (isValid || isExemptAtPole) return null;
    if (deviationDegrees > 0) {
      return 'Incline um pouco para a esquerda';
    }
    return 'Incline um pouco para a direita';
  }
}

/// Calcula e valida a inclinação lateral (roll) do smartphone em relação à
/// gravidade, comparando-a ao ângulo inicial da primeira foto capturada.
///
/// Permitir uma margem segura (padrão ±10°) mantém a captura acessível sem
/// comprometer a sobreposição retangular nem causar distorção severa de
/// horizonte na costura 360°.
class SphereDeviceAngleValidator {
  const SphereDeviceAngleValidator._();

  /// Acima desta elevação absoluta (zênite/nadir), a gravidade fica paralela
  /// ao eixo óptico (-Z) e o roll lateral perde definição física.
  static const double poleExemptionElevationDegrees = 75.0;

  /// Calcula o roll lateral em graus a partir do quaternion unitário (ENU).
  ///
  /// Convenção:
  /// - `0°`: aparelho perfeitamente vertical (retrato nivelado).
  /// - `> 0°`: topo do aparelho inclinado para a direita (sentido horário).
  /// - `< 0°`: topo do aparelho inclinado para a esquerda (anti-horário).
  static double? computeGravityRollDegrees(SphereOrientation orientation) {
    final norm = math.sqrt(
      orientation.w * orientation.w +
          orientation.x * orientation.x +
          orientation.y * orientation.y +
          orientation.z * orientation.z,
    );
    if (norm < 1e-8) return null;

    final w = orientation.w / norm;
    final x = orientation.x / norm;
    final y = orientation.y / norm;
    final z = orientation.z / norm;

    // Elevação da câmera (-Z local) no mundo ENU (+Z = cima).
    final dz = (-1.0 + 2.0 * (x * x + y * y)).clamp(-1.0, 1.0).toDouble();
    final elevationDeg = math.asin(dz) * _radToDeg;
    if (elevationDeg.abs() >= poleExemptionElevationDegrees) {
      return null;
    }

    // Projeta o vetor vertical do mundo (0, 0, 1) no referencial da câmera via q⁻¹.
    final ux = 2.0 * (x * z - w * y);
    final uy = 2.0 * (y * z + w * x);
    if (ux * ux + uy * uy < 1e-8) return null;

    return math.atan2(-ux, uy) * _radToDeg;
  }

  /// Valida a inclinação atual em relação ao [referenceRollDegrees] (capturado
  /// na primeira foto) dentro de [maxDeviationDegrees].
  ///
  /// Antes da primeira foto (`referenceRollDegrees == null`), valida em relação
  /// à vertical nominal (`0°`) usando [initialMaxDeviationDegrees] para evitar
  /// travar uma referência inicial excessivamente torta.
  static SphereDeviceAngleValidation validate({
    required SphereOrientation orientation,
    double? referenceRollDegrees,
    SphereCaptureTarget? target,
    double maxDeviationDegrees = 10.0,
    double initialMaxDeviationDegrees = 15.0,
  }) {
    final effectiveReference = referenceRollDegrees ?? 0.0;
    final allowed = referenceRollDegrees != null
        ? maxDeviationDegrees
        : initialMaxDeviationDegrees;

    final targetAtPole =
        target != null &&
        target.elevation.abs() >= poleExemptionElevationDegrees;
    final currentRoll = computeGravityRollDegrees(orientation);

    if (targetAtPole || currentRoll == null) {
      return SphereDeviceAngleValidation(
        currentRollDegrees: currentRoll ?? effectiveReference,
        referenceRollDegrees: effectiveReference,
        deviationDegrees: 0.0,
        maxAllowedDeviationDegrees: allowed,
        isValid: true,
        isExemptAtPole: true,
        hasInitialReference: referenceRollDegrees != null,
      );
    }

    final deviation = _shortestSignedDeltaDegrees(
      currentRoll,
      effectiveReference,
    );
    return SphereDeviceAngleValidation(
      currentRollDegrees: currentRoll,
      referenceRollDegrees: effectiveReference,
      deviationDegrees: deviation,
      maxAllowedDeviationDegrees: allowed,
      isValid: deviation.abs() <= allowed,
      isExemptAtPole: false,
      hasInitialReference: referenceRollDegrees != null,
    );
  }

  static double _shortestSignedDeltaDegrees(double current, double reference) {
    return ((current - reference + 540.0) % 360.0) - 180.0;
  }
}
