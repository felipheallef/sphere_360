package com.example.sphere_360

import kotlin.math.abs
import kotlin.math.ln

/**
 * Calibração conjunta robusta de vinheta radial em espaço linear
 * (Goldman, IEEE TPAMI 2010; Kim & Pollefeys, IEEE TPAMI 2008).
 *
 * Modela o decaimento radial de brilho como:
 *   V(r) = 1 + c1 * r^2 + c2 * r^4   (r ∈ [0, 1] distância normalizada ao centro)
 *
 * Em regiões de sobreposição entre dois frames já normalizados por ganho
 * global (onde o centro de uma foto sobrepõe a borda da vizinha, r_i ≠ r_j):
 *   ln(I_i / g_i) - ln(I_j / g_j) ≈ c1 * (r_i^2 - r_j^2) + c2 * (r_i^4 - r_j^4)
 *
 * Resolvido por IRLS (Huber) com regularização L2 (ridge) para que câmeras
 * cujo ISP já corrige vinheta em hardware converjam suavemente para c1≈0, c2≈0.
 */
internal object SphereVignetteCalibrator {
    data class VignetteModel(val c1: Double, val c2: Double) {
        /** Fator de ganho inverso 1 / V(r) limitado a [0.90, 1.45] para segurança. */
        fun inverseGain(rSquared: Double): Double {
            val r2 = rSquared.coerceIn(0.0, 1.0)
            val v = (1.0 + c1 * r2 + c2 * r2 * r2).coerceIn(0.68, 1.12)
            return 1.0 / v
        }

        val isNeutral: Boolean get() = abs(c1) < 1e-3 && abs(c2) < 1e-3

        companion object {
            val IDENTITY = VignetteModel(0.0, 0.0)
        }
    }

    data class Sample(
        val logRatioCorrected: Double,
        val r2First: Double,
        val r2Second: Double,
    )

    fun estimate(
        samples: List<Sample>,
        huberDelta: Double = 0.08,
        regularization: Double = 2.5,
        iterations: Int = 8,
    ): VignetteModel {
        if (samples.size < 64) return VignetteModel.IDENTITY
        if (SphereNativeCore.isAvailable) {
            val n = samples.size
            val lr = DoubleArray(n) { samples[it].logRatioCorrected }
            val r1 = DoubleArray(n) { samples[it].r2First }
            val r2 = DoubleArray(n) { samples[it].r2Second }
            val out = DoubleArray(2)
            val ok = SphereNativeCore.nativeEstimateVignette(n, lr, r1, r2, out)
            return if (ok) VignetteModel(out[0], out[1]) else VignetteModel.IDENTITY
        }
        var c1 = 0.0
        var c2 = 0.0
        repeat(iterations) {
            var a00 = regularization
            var a01 = 0.0
            var a11 = regularization * 2.0
            var b0 = 0.0
            var b1 = 0.0
            for (s in samples) {
                val d2 = s.r2First - s.r2Second
                val d4 = s.r2First * s.r2First - s.r2Second * s.r2Second
                val residual = c1 * d2 + c2 * d4 - s.logRatioCorrected
                val absR = abs(residual)
                val w = if (absR <= huberDelta) 1.0 else huberDelta / absR
                a00 += w * d2 * d2
                a01 += w * d2 * d4
                a11 += w * d4 * d4
                b0 += w * d2 * s.logRatioCorrected
                b1 += w * d4 * s.logRatioCorrected
            }
            val det = a00 * a11 - a01 * a01
            if (abs(det) < 1e-12) return VignetteModel.IDENTITY
            c1 = ((a11 * b0 - a01 * b1) / det).coerceIn(-0.32, 0.04)
            c2 = ((a00 * b1 - a01 * b0) / det).coerceIn(-0.22, 0.12)
        }
        return VignetteModel(c1, c2)
    }

    /** Calcula log(a / b) com proteção numérica. */
    fun safeLogRatio(linearA: Double, linearB: Double): Double =
        ln(linearA.coerceAtLeast(1e-4) / linearB.coerceAtLeast(1e-4))
}
