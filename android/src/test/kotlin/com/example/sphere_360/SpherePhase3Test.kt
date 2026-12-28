package com.example.sphere_360

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

class SpherePhase3Test {

    private fun axisAngle(ax: Double, ay: Double, az: Double, deg: Double): SpherePoseRefiner.Quaternion {
        val n = sqrt(ax * ax + ay * ay + az * az)
        val half = Math.toRadians(deg) * 0.5
        val s = sin(half) / n
        return SpherePoseRefiner.Quaternion(cos(half), ax * s, ay * s, az * s).normalized()
    }

    @Test
    fun twoPointRansacRecoversRotationUnderHeavyOutliers() {
        val refiner = SpherePoseRefiner()
        val truth = axisAngle(0.3, -0.5, 0.8, 42.0)
        val rng = java.util.Random(42L)
        val from = ArrayList<SpherePoseRefiner.Vec>()
        val to = ArrayList<SpherePoseRefiner.Vec>()

        // 30 inliers dentro de um FOV típico de smartphone (~65°).
        repeat(30) {
            val x = (rng.nextDouble() - 0.5) * 1.1
            val y = (rng.nextDouble() - 0.5) * 1.1
            val a = SpherePoseRefiner.Vec(x, y, -1.0).normalized()
            from += a
            to += truth.rotate(a)
        }
        // 15 outliers grosseiros (33% de contaminação).
        repeat(15) {
            val a = SpherePoseRefiner.Vec(rng.nextDouble() - 0.5, rng.nextDouble() - 0.5, -1.0).normalized()
            val b = SpherePoseRefiner.Vec(rng.nextDouble() - 0.5, rng.nextDouble() - 0.5, -1.0).normalized()
            from += a
            to += b
        }

        val estimate = refiner.estimateRotationForTest(from, to, seed = 17)
        assertNotNull(estimate, "2-Point RANSAC deve recuperar a rotação mesmo com 33% de outliers")
        val (recovered, inliers) = estimate
        val errDeg = refiner.angleForTest(recovered, truth)
        assertTrue(errDeg < 0.5, "Erro angular esperado < 0.5°, obtido $errDeg°")
        assertTrue(inliers >= 28, "Esperado >= 28 inliers, obtido $inliers")
    }

    @Test
    fun jointBundleAdjustmentRecoversSharedFocalLengthErrorIn360Loop() {
        val refiner = SpherePoseRefiner()
        val n = 6
        val trueFocalScale = 1.06 // f_real é 6% maior que f_nominal reportado pelo EXIF/Camera2
        val truePoses = List(n) { i -> axisAngle(0.0, 1.0, 0.0, i * (360.0 / n)) }

        val observations = ArrayList<SpherePoseRefiner.RayObservation>()
        // Pontos 3D no horizonte compartilhados entre câmeras adjacentes (i, (i+1)%n).
        for (i in 0 until n) {
            val j = (i + 1) % n
            val midYaw = Math.toRadians((i + 0.5) * (360.0 / n))
            for (elevDeg in listOf(-14.0, -7.0, 0.0, 7.0, 14.0)) {
                for (yawOffDeg in listOf(-6.0, 0.0, 6.0)) {
                    val yaw = midYaw + Math.toRadians(yawOffDeg)
                    val elev = Math.toRadians(elevDeg)
                    val worldPt = SpherePoseRefiner.Vec(
                        -cos(elev) * sin(yaw),
                        sin(elev),
                        -cos(elev) * cos(yaw),
                    ).normalized()
                    val camTrueI = truePoses[i].conjugate().rotate(worldPt)
                    val camTrueJ = truePoses[j].conjugate().rotate(worldPt)
                    if (-camTrueI.z <= 0.2 || -camTrueJ.z <= 0.2) continue
                    // Se o algoritmo assumiu f_nom = f_real / trueFocalScale, as coordenadas
                    // normalizadas observadas (u-cx)/f_nom ficam ampliadas por trueFocalScale.
                    val obsA = SpherePoseRefiner.Vec(
                        camTrueI.x * trueFocalScale,
                        camTrueI.y * trueFocalScale,
                        camTrueI.z,
                    ).normalized()
                    val obsB = SpherePoseRefiner.Vec(
                        camTrueJ.x * trueFocalScale,
                        camTrueJ.y * trueFocalScale,
                        camTrueJ.z,
                    ).normalized()
                    observations += SpherePoseRefiner.RayObservation(i, j, obsA, obsB)
                }
            }
        }

        val (_, estimatedScale) = refiner.bundleAdjustJointForTest(truePoses, observations)
        assertTrue(
            abs(estimatedScale - trueFocalScale) < 0.015,
            "Joint BA deveria recuperar focalScale ≈ $trueFocalScale, obteve $estimatedScale",
        )
    }

    @Test
    fun straightenHorizonLevelsGlobalTiltWhilePreservingRelativeRotations() {
        val refiner = SpherePoseRefiner()
        val n = 6
        val original = List(n) { i -> axisAngle(0.0, 0.0, 1.0, i * 60.0) }
        val globalTilt = axisAngle(1.0, 0.5, 0.0, 6.0)
        val tilted = original.map { globalTilt.multiply(it) }

        val leveled = refiner.straightenHorizonForTest(original, tilted)

        // 1) Todas as rotações relativas entre câmeras devem permanecer invariantes.
        for (i in 0 until n) {
            val j = (i + 1) % n
            val relBefore = tilted[j].conjugate().multiply(tilted[i])
            val relAfter = leveled[j].conjugate().multiply(leveled[i])
            val diff = refiner.angleForTest(relBefore, relAfter)
            assertTrue(diff < 1e-4, "Rotação relativa alterada em $diff°")
        }

        // 2) O vetor gravidade médio reconstruído deve alinhar-se com +Z.
        val up = SpherePoseRefiner.Vec(0.0, 0.0, 1.0)
        var sx = 0.0; var sy = 0.0; var sz = 0.0
        for (i in 0 until n) {
            val gWorld = leveled[i].rotate(original[i].conjugate().rotate(up))
            sx += gWorld.x; sy += gWorld.y; sz += gWorld.z
        }
        val gMean = SpherePoseRefiner.Vec(sx, sy, sz).normalized()
        assertTrue(gMean.z > 0.9999, "Horizonte não nivelado: gMean=$gMean")
    }

    @Test
    fun seamFlowAlignerFallsBackSafelyWithoutNativeOpenCvAndPostProcessesFlow() {
        val w = 32
        val h = 16
        val n = w * h
        val primary = ByteArray(n) { 100 }
        val secondary = ByteArray(n) { 100 }
        val inBand = BooleanArray(n) { it % w in 10..20 }

        // Em JVM sem biblioteca nativa OpenCV, estimate() deve retornar null sem lançar exceção.
        val nativeResult = SphereSeamFlowAligner.estimate(primary, secondary, inBand, w, h)
        assertNull(nativeResult, "Em JVM sem .so nativo do OpenCV, estimate() deve fazer fallback seguro")

        // Verifica clamp de magnitude, máscara inBand e wrap horizontal 360° no pós-processamento.
        val raw = FloatArray(n * 2)
        for (p in 0 until n) {
            raw[p * 2] = 20.0f // acima do limite de 5.0f
            raw[p * 2 + 1] = 0.0f
        }
        val field = SphereSeamFlowAligner.postProcessFlow(raw, inBand, w, h, maxFlowLowPx = 5.0f)
        assertTrue(field.activePixels > 0)
        for (p in 0 until n) {
            if (!inBand[p]) {
                assertEquals(0f, field.dx[p], "Fora da seamBand o fluxo deve ser 0")
                assertEquals(0f, field.dy[p], "Fora da seamBand o fluxo deve ser 0")
            } else {
                val mag = sqrt(field.dx[p] * field.dx[p] + field.dy[p] * field.dy[p])
                assertTrue(mag <= 5.01f, "Magnitude deve respeitar clamp <= 5.0f, obteve $mag")
            }
        }

        // Verifica amostragem warped com wrap horizontal 360° (x=0 deslocado -1 -> x=w-1).
        val secPixels = IntArray(n) { 0xff000000.toInt() }
        val secValid = BooleanArray(n) { true }
        val red = 0xffff0000.toInt()
        secPixels[5 * w + (w - 1)] = red
        val sampled = SphereSeamFlowAligner.sampleWarpedSecondary(
            secondary = secPixels,
            secondaryValid = secValid,
            width = w,
            height = h,
            x = 0,
            y = 5,
            dxHigh = -1.0f,
            dyHigh = 0.0f,
            fallbackColor = 0xff00ff00.toInt(),
        )
        assertEquals(red, sampled, "sampleWarpedSecondary deve fazer wrap 360° corretamente em x=0")
    }
}
