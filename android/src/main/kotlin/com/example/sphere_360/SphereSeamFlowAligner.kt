package com.example.sphere_360

import org.opencv.android.OpenCVLoader
import org.opencv.core.CvType
import org.opencv.core.Mat
import org.opencv.video.DISOpticalFlow
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Alinhamento elástico local na faixa de emenda via DIS Optical Flow
 * (Kroeger et al., ECCV 2016: "Fast Optical Flow using Dense Inverse Search").
 *
 * Calcula um campo de deslocamento denso e suave (dx, dy) em baixa resolução
 * apenas na faixa de sobreposição da emenda (seamBand), mapeando pixels da
 * imagem secundária para a geometria da imagem primária:
 *   secondary(x + dx, y + dy) ≈ primary(x, y)
 *
 * Fora da faixa de emenda, ambas as imagens são preenchidas com a primária para
 * garantir condição de contorno nula (flow -> 0) sem degraus artificiais.
 */
internal object SphereSeamFlowAligner {

    data class FlowField(
        val width: Int,
        val height: Int,
        val dx: FloatArray,
        val dy: FloatArray,
        val activePixels: Int,
        val meanMagnitudeLowPx: Float,
    )

    /**
     * Estima o campo de fluxo elástico `(dx, dy)` em pixels da grade `lowW × lowH`.
     * Retorna `null` com segurança se OpenCV nativo não estiver disponível (ex.: JVM
     * em testes unitários) ou se não houver pixels suficientes na faixa de emenda.
     */
    fun estimate(
        primaryLuma: ByteArray,
        secondaryLuma: ByteArray,
        inBand: BooleanArray,
        width: Int,
        height: Int,
        maxFlowLowPx: Float = 5.0f,
    ): FlowField? {
        val count = width * height
        if (count <= 0 || primaryLuma.size != count || secondaryLuma.size != count || inBand.size != count) {
            return null
        }
        var bandCount = 0
        for (p in 0 until count) {
            if (inBand[p]) bandCount++
        }
        if (bandCount < 32) return null

        val opencvReady = try {
            OpenCVLoader.initLocal()
        } catch (_: Throwable) {
            false
        }
        if (!opencvReady) return null

        val matPrimary = Mat(height, width, CvType.CV_8UC1)
        val matSecondary = Mat(height, width, CvType.CV_8UC1)
        val flowMat = Mat(height, width, CvType.CV_32FC2)
        try {
            matPrimary.put(0, 0, primaryLuma)
            matSecondary.put(0, 0, secondaryLuma)
            val dis = DISOpticalFlow.create(DISOpticalFlow.PRESET_MEDIUM)
            dis.calc(matPrimary, matSecondary, flowMat)

            val raw = FloatArray(count * 2)
            flowMat.get(0, 0, raw)
            return postProcessFlow(
                rawInterleaved = raw,
                inBand = inBand,
                width = width,
                height = height,
                maxFlowLowPx = maxFlowLowPx,
            )
        } catch (_: Throwable) {
            return null
        } finally {
            matPrimary.release()
            matSecondary.release()
            flowMat.release()
        }
    }

    /**
     * Pós-processamento puro em Kotlin (testável em JVM sem biblioteca nativa):
     * restringe o fluxo à faixa de emenda, limita magnitude máxima (`maxFlowLowPx`)
     * e aplica suavização separável 3×3 com wrap horizontal 360° para garantir um
     * campo C¹ sem rasgar bordas em 4K.
     */
    internal fun postProcessFlow(
        rawInterleaved: FloatArray,
        inBand: BooleanArray,
        width: Int,
        height: Int,
        maxFlowLowPx: Float = 5.0f,
    ): FlowField {
        val count = width * height
        val dx = FloatArray(count)
        val dy = FloatArray(count)
        val maxSq = maxFlowLowPx * maxFlowLowPx
        for (p in 0 until count) {
            if (!inBand[p]) continue
            var vx = rawInterleaved[p * 2]
            var vy = rawInterleaved[p * 2 + 1]
            if (!vx.isFinite() || !vy.isFinite()) continue
            val magSq = vx * vx + vy * vy
            if (magSq > maxSq) {
                val scale = maxFlowLowPx / sqrt(magSq)
                vx *= scale
                vy *= scale
            }
            dx[p] = vx
            dy[p] = vy
        }

        // Suavização leve (2 passadas 3×3 com wrap 360° em X) para evitar
        // artefatos de cisalhamento quando reamostrado em 4K.
        val smoothDx = smoothField(dx, width, height, iterations = 2)
        val smoothDy = smoothField(dy, width, height, iterations = 2)

        var active = 0
        var sumMag = 0.0
        for (p in 0 until count) {
            if (!inBand[p]) {
                smoothDx[p] = 0f
                smoothDy[p] = 0f
            } else {
                val mag = sqrt(smoothDx[p] * smoothDx[p] + smoothDy[p] * smoothDy[p])
                if (mag > 0.05f) {
                    active++
                    sumMag += mag
                }
            }
        }
        val meanMag = if (active > 0) (sumMag / active).toFloat() else 0f
        return FlowField(
            width = width,
            height = height,
            dx = smoothDx,
            dy = smoothDy,
            activePixels = active,
            meanMagnitudeLowPx = meanMag,
        )
    }

    private fun smoothField(
        src: FloatArray,
        width: Int,
        height: Int,
        iterations: Int,
    ): FloatArray {
        var cur = src.copyOf()
        var tmp = FloatArray(src.size)
        repeat(iterations) {
            // Horizontal com wrap 360°
            for (y in 0 until height) {
                val row = y * width
                for (x in 0 until width) {
                    val xl = if (x == 0) width - 1 else x - 1
                    val xr = if (x == width - 1) 0 else x + 1
                    tmp[row + x] = 0.25f * cur[row + xl] + 0.5f * cur[row + x] + 0.25f * cur[row + xr]
                }
            }
            // Vertical com clamp nos polos
            for (y in 0 until height) {
                val row = y * width
                val up = max(0, y - 1) * width
                val dn = min(height - 1, y + 1) * width
                for (x in 0 until width) {
                    cur[row + x] = 0.25f * tmp[up + x] + 0.5f * tmp[row + x] + 0.25f * tmp[dn + x]
                }
            }
        }
        return cur
    }

    /**
     * Amostragem bilinear do buffer secundário 4K deslocado pelo campo de fluxo
     * `(dxHigh, dyHigh)` com wrap horizontal 360°. Retorna `fallbackColor` se o
     * destino deslocado cair fora da máscara válida.
     */
    internal fun sampleWarpedSecondary(
        secondary: IntArray,
        secondaryValid: BooleanArray,
        width: Int,
        height: Int,
        x: Int,
        y: Int,
        dxHigh: Float,
        dyHigh: Float,
        fallbackColor: Int,
    ): Int {
        if (abs(dxHigh) < 0.1f && abs(dyHigh) < 0.1f) return fallbackColor
        var sx = x + dxHigh
        while (sx < 0f) sx += width
        while (sx >= width) sx -= width
        val sy = (y + dyHigh).coerceIn(0f, (height - 1).toFloat())

        val x0 = sx.toInt() % width
        val x1 = (x0 + 1) % width
        val y0 = sy.toInt().coerceIn(0, height - 1)
        val y1 = min(height - 1, y0 + 1)
        val fx = sx - sx.toInt()
        val fy = sy - y0

        val p00 = y0 * width + x0
        val p10 = y0 * width + x1
        val p01 = y1 * width + x0
        val p11 = y1 * width + x1
        if (!secondaryValid[p00] || !secondaryValid[p10] || !secondaryValid[p01] || !secondaryValid[p11]) {
            return fallbackColor
        }
        val c00 = secondary[p00]
        val c10 = secondary[p10]
        val c01 = secondary[p01]
        val c11 = secondary[p11]

        val w00 = (1f - fx) * (1f - fy)
        val w10 = fx * (1f - fy)
        val w01 = (1f - fx) * fy
        val w11 = fx * fy

        val r = (((c00 shr 16) and 0xff) * w00 + ((c10 shr 16) and 0xff) * w10 +
            ((c01 shr 16) and 0xff) * w01 + ((c11 shr 16) and 0xff) * w11 + 0.5f).toInt().coerceIn(0, 255)
        val g = (((c00 shr 8) and 0xff) * w00 + ((c10 shr 8) and 0xff) * w10 +
            ((c01 shr 8) and 0xff) * w01 + ((c11 shr 8) and 0xff) * w11 + 0.5f).toInt().coerceIn(0, 255)
        val b = ((c00 and 0xff) * w00 + (c10 and 0xff) * w10 +
            (c01 and 0xff) * w01 + (c11 and 0xff) * w11 + 0.5f).toInt().coerceIn(0, 255)
        return (0xff shl 24) or (r shl 16) or (g shl 8) or b
    }
}
