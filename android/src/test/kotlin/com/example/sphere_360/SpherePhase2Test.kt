package com.example.sphere_360

import kotlin.math.abs
import kotlin.math.ln
import kotlin.test.Test
import kotlin.test.assertTrue

internal class SpherePhase2Test {
    @Test
    fun graphCutSeamFinderAvoidsHighContrastParallaxObject() {
        val w = 24
        val h = 12
        val n = w * h
        val white = 0xfff0f0f0.toInt()
        val dark = 0xff101010.toInt()

        val pix0 = IntArray(n) { white }
        val pix1 = IntArray(n) { white }
        val score0 = FloatArray(n) { i -> 1f - (i % w) / w.toFloat() }
        val score1 = FloatArray(n) { i -> (i % w) / w.toFloat() }
        // Objeto com paralaxe forte exatamente na coluna central x = 11..13 (só em frame 0).
        for (y in 2 until h - 2) {
            for (x in 11..13) pix0[y * w + x] = dark
        }

        val proj = listOf(
            SphereReferencePanoramaGenerator.LowProjection(pix0, BooleanArray(n) { true }, score0),
            SphereReferencePanoramaGenerator.LowProjection(pix1, BooleanArray(n) { true }, score1),
        )
        val grads = listOf(FloatArray(n), FloatArray(n))
        // Inicialização ruim com emenda cortando o objeto ao meio (x = 12).
        val initial = IntArray(n) { i -> if (i % w < 12) 0 else 1 }

        val refined = SphereGraphCutSeamFinder.findSeams(proj, grads, initial, w, h, cycles = 2)

        // Na região do objeto (x = 11..13, y = 3..h-4), o Graph-Cut não deve cortar pelo meio.
        var cutsInsideObject = 0
        for (y in 3 until h - 3) {
            for (x in 11..12) {
                if (refined[y * w + x] != refined[y * w + x + 1]) cutsInsideObject++
            }
        }
        assertTrue(cutsInsideObject == 0, "Graph-Cut deveria desviar a emenda do objeto de alto contraste, cortes=$cutsInsideObject")
    }

    @Test
    fun vignetteCalibratorRecoversKnownRadialFalloffAndIgnoresOutliers() {
        val trueC1 = -0.22
        val trueC2 = -0.05
        val samples = ArrayList<SphereVignetteCalibrator.Sample>()
        for (k in 0 until 200) {
            val r2a = (k % 10) / 10.0
            val r2b = ((k + 5) % 10) / 10.0
            val vA = 1.0 + trueC1 * r2a + trueC2 * r2a * r2a
            val vB = 1.0 + trueC1 * r2b + trueC2 * r2b * r2b
            val ratio = if (k % 25 == 0) 0.8 else ln(vA / vB) // 4% outliers severos
            samples += SphereVignetteCalibrator.Sample(ratio, r2a, r2b)
        }
        val model = SphereVignetteCalibrator.estimate(samples)
        // Na borda (r^2 = 1), o ganho inverso 1/V(1) deve aproximar 1/(1 - 0.27) ≈ 1.37 (com regularização leve > 1.15).
        val edgeGain = model.inverseGain(1.0)
        assertTrue(edgeGain > 1.15 && edgeGain < 1.45, "Ganho inverso na borda deveria compensar vinheta, obtido $edgeGain (c1=${model.c1}, c2=${model.c2})")
        assertTrue(abs(model.inverseGain(0.0) - 1.0) < 1e-6)
    }
}
