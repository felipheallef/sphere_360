package com.example.sphere_360

import kotlin.math.PI
import kotlin.math.atan
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.roundToInt
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

/**
 * Reconstrução gnomônica planar do nadir (polo sul, -90°) em espaço linear.
 *
 * Em vez de pintar uma faixa cinza chapada única em sRGB, projeta a calota
 * inferior para um disco tangente ao polo sul (projeção gnomônica, onde o piso
 * e suas direções de cor voltam a ser isotrópicos), executa difusão harmônica
 * iterativa em espaço linear a partir do anel de referência do chão e
 * reprojeta de volta para a equiretangular com transição suave.
 */
internal object SphereNadirPatcher {
    data class Result(
        val applied: Boolean,
        val patchDegrees: Double,
        val fillColor: Int,
        val modifiedPixels: Int,
    )

    private val SRGB_TO_LINEAR = FloatArray(256) { i ->
        val v = i / 255.0
        (if (v <= 0.04045) v / 12.92 else Math.pow((v + 0.055) / 1.055, 2.4)).toFloat()
    }

    private const val LUT_SIZE = 4096
    private val LINEAR_TO_SRGB = IntArray(LUT_SIZE + 1) { i ->
        val v = i.toDouble() / LUT_SIZE
        val s = if (v <= 0.0031308) 12.92 * v else 1.055 * Math.pow(v, 1.0 / 2.4) - 0.055
        (s * 255.0 + 0.5).toInt().coerceIn(0, 255)
    }

    private fun linearToSrgbByte(linear: Float): Int {
        val idx = (linear.coerceIn(0f, 1f) * LUT_SIZE + 0.5f).toInt().coerceIn(0, LUT_SIZE)
        return LINEAR_TO_SRGB[idx]
    }

    fun apply(
        pixels: IntArray,
        covered: BooleanArray,
        width: Int,
        height: Int,
        patchDegrees: Double = 14.0,
        featherDegrees: Double = 4.0,
        sampleRingDegrees: Double = 6.0,
    ): Result {
        if (width <= 0 || height <= 0 || pixels.size != width * height || covered.size != pixels.size) {
            return Result(applied = false, patchDegrees = 0.0, fillColor = 0, modifiedPixels = 0)
        }
        val clampedPatch = patchDegrees.coerceIn(0.0, 45.0)
        if (clampedPatch <= 0.0) {
            return Result(applied = false, patchDegrees = 0.0, fillColor = 0, modifiedPixels = 0)
        }
        if (SphereNativeCore.isAvailable) {
            val covBytes = ByteArray(covered.size) { if (covered[it]) 1 else 0 }
            val outDeg = DoubleArray(1)
            val patched = SphereNativeCore.nativePatchNadir(pixels, covBytes, width, height, outDeg)
            if (patched > 0) {
                for (i in covered.indices) {
                    if (covBytes[i] != 0.toByte()) covered[i] = true
                }
            }
            return Result(
                applied = patched > 0,
                patchDegrees = if (patched > 0) outDeg[0] else 0.0,
                fillColor = 0,
                modifiedPixels = patched,
            )
        }
        val clampedFeather = featherDegrees.coerceIn(0.0, 15.0)
        val clampedSample = sampleRingDegrees.coerceIn(2.0, 20.0)

        val patchRows = ((clampedPatch / 180.0) * height).roundToInt().coerceIn(1, height / 2)
        val featherRows = ((clampedFeather / 180.0) * height).roundToInt().coerceIn(0, height / 4)
        val sampleRows = ((clampedSample / 180.0) * height).roundToInt().coerceIn(2, height / 4)

        val patchStartY = (height - patchRows).coerceIn(0, height - 1)
        val featherStartY = (patchStartY - featherRows).coerceIn(0, patchStartY)
        val sampleStartY = (featherStartY - sampleRows).coerceIn(0, featherStartY)

        val fillColor = sampleReferenceColor(
            pixels = pixels,
            covered = covered,
            width = width,
            startY = sampleStartY,
            endY = max(sampleStartY + 1, featherStartY),
        )

        // Disco tangente gnomônico ao polo sul (-90°) cobrindo até outerDeg.
        val outerDeg = (clampedPatch + clampedFeather + clampedSample).coerceIn(10.0, 60.0)
        val innerDeg = clampedPatch
        val outerRad = outerDeg * PI / 180.0
        val tanOuter = tan(outerRad)
        val tanInner = tan(innerDeg * PI / 180.0)
        val diskSize = 192
        val halfDisk = (diskSize - 1) * 0.5
        val dR = FloatArray(diskSize * diskSize)
        val dG = FloatArray(diskSize * diskSize)
        val dB = FloatArray(diskSize * diskSize)
        val fixed = BooleanArray(diskSize * diskSize)

        val fallbackR = SRGB_TO_LINEAR[(fillColor shr 16) and 0xff]
        val fallbackG = SRGB_TO_LINEAR[(fillColor shr 8) and 0xff]
        val fallbackB = SRGB_TO_LINEAR[fillColor and 0xff]

        // 1) Projeta o anel válido ao redor do nadir para o disco gnomônico em espaço linear.
        for (dy in 0 until diskSize) {
            val ny = (dy - halfDisk) / halfDisk
            for (dx in 0 until diskSize) {
                val nx = (dx - halfDisk) / halfDisk
                val rNorm = sqrt(nx * nx + ny * ny)
                val idx = dy * diskSize + dx
                val rTan = rNorm * tanOuter
                if (rNorm <= 1.0 && rTan >= tanInner) {
                    val colat = atan(rTan) // ângulo a partir do polo sul [0..outerRad]
                    val lat = -PI / 2.0 + colat
                    val lon = atan2(ny, nx)
                    val ex = (((PI - lon) / (2.0 * PI) * width - 0.5).roundToInt() % width + width) % width
                    val ey = ((0.5 - lat / PI) * height - 0.5).roundToInt().coerceIn(0, height - 1)
                    val ep = ey * width + ex
                    if (covered[ep]) {
                        val c = pixels[ep]
                        dR[idx] = SRGB_TO_LINEAR[(c shr 16) and 0xff]
                        dG[idx] = SRGB_TO_LINEAR[(c shr 8) and 0xff]
                        dB[idx] = SRGB_TO_LINEAR[c and 0xff]
                        fixed[idx] = true
                        continue
                    }
                }
                dR[idx] = fallbackR
                dG[idx] = fallbackG
                dB[idx] = fallbackB
                if (rNorm > 1.0) fixed[idx] = true
            }
        }

        // 2) Difusão harmônica (SOR ω = 1.65) no disco planar gnomônico em espaço linear:
        // propaga suavemente as cores reais de cada direção do chão para o centro do nadir.
        val omega = 1.65f
        repeat(48) {
            for (dy in 1 until diskSize - 1) {
                val row = dy * diskSize
                for (dx in 1 until diskSize - 1) {
                    val i = row + dx
                    if (fixed[i]) continue
                    val avgR = 0.25f * (dR[i - 1] + dR[i + 1] + dR[i - diskSize] + dR[i + diskSize])
                    val avgG = 0.25f * (dG[i - 1] + dG[i + 1] + dG[i - diskSize] + dG[i + diskSize])
                    val avgB = 0.25f * (dB[i - 1] + dB[i + 1] + dB[i - diskSize] + dB[i + diskSize])
                    dR[i] += omega * (avgR - dR[i])
                    dG[i] += omega * (avgG - dG[i])
                    dB[i] += omega * (avgB - dB[i])
                }
            }
        }

        // 3) Reprojeta do disco gnomônico para a equiretangular com feathering em espaço linear.
        var modified = 0
        val lonCos = DoubleArray(width) { cos(PI - 2.0 * PI * (it + 0.5) / width) }
        val lonSin = DoubleArray(width) { sin(PI - 2.0 * PI * (it + 0.5) / width) }

        for (y in featherStartY until height) {
            val alpha = when {
                y >= patchStartY -> 1.0f
                featherRows <= 0 -> 1.0f
                else -> {
                    val t = ((y - featherStartY).toFloat() / featherRows.toFloat()).coerceIn(0f, 1f)
                    t * t * (3f - 2f * t)
                }
            }
            if (alpha <= 0f) continue

            val lat = PI / 2.0 - PI * (y + 0.5) / height
            val colat = (PI / 2.0 + lat).coerceIn(0.0, outerRad * 0.999)
            val rNorm = (tan(colat) / tanOuter).coerceIn(0.0, 0.999)
            val poleProgress = ((y - patchStartY).toFloat() / max(1, patchRows).toFloat()).coerceIn(0f, 1f)
            // Leve vinheta linear (equivalente a ~6% perceptual) no centro do polo sul.
            val shade = 1.0f - 0.10f * poleProgress

            val rowOffset = y * width
            for (x in 0 until width) {
                val index = rowOffset + x
                val fx = (halfDisk + rNorm * lonCos[x] * halfDisk).coerceIn(0.0, (diskSize - 1.001))
                val fy = (halfDisk + rNorm * lonSin[x] * halfDisk).coerceIn(0.0, (diskSize - 1.001))
                val x0 = fx.toInt(); val y0 = fy.toInt()
                val wx = (fx - x0).toFloat(); val wy = (fy - y0).toFloat()
                val i00 = y0 * diskSize + x0; val i10 = i00 + 1
                val i01 = i00 + diskSize; val i11 = i01 + 1

                val targetR = (((dR[i00] + (dR[i10] - dR[i00]) * wx) * (1f - wy) +
                    (dR[i01] + (dR[i11] - dR[i01]) * wx) * wy) * shade).coerceIn(0f, 1f)
                val targetG = (((dG[i00] + (dG[i10] - dG[i00]) * wx) * (1f - wy) +
                    (dG[i01] + (dG[i11] - dG[i01]) * wx) * wy) * shade).coerceIn(0f, 1f)
                val targetB = (((dB[i00] + (dB[i10] - dB[i00]) * wx) * (1f - wy) +
                    (dB[i01] + (dB[i11] - dB[i01]) * wx) * wy) * shade).coerceIn(0f, 1f)

                val original = pixels[index]
                val effectiveAlpha = if (!covered[index]) 1.0f else alpha
                val blended = if (effectiveAlpha >= 0.999f) {
                    (0xff shl 24) or
                        (linearToSrgbByte(targetR) shl 16) or
                        (linearToSrgbByte(targetG) shl 8) or
                        linearToSrgbByte(targetB)
                } else {
                    val inv = 1f - effectiveAlpha
                    val origR = SRGB_TO_LINEAR[(original shr 16) and 0xff]
                    val origG = SRGB_TO_LINEAR[(original shr 8) and 0xff]
                    val origB = SRGB_TO_LINEAR[original and 0xff]
                    (0xff shl 24) or
                        (linearToSrgbByte(origR * inv + targetR * effectiveAlpha) shl 16) or
                        (linearToSrgbByte(origG * inv + targetG * effectiveAlpha) shl 8) or
                        linearToSrgbByte(origB * inv + targetB * effectiveAlpha)
                }
                if (blended != original) {
                    pixels[index] = blended
                    modified++
                }
            }
        }

        return Result(
            applied = true,
            patchDegrees = clampedPatch,
            fillColor = fillColor,
            modifiedPixels = modified,
        )
    }

    private fun sampleReferenceColor(
        pixels: IntArray,
        covered: BooleanArray,
        width: Int,
        startY: Int,
        endY: Int,
    ): Int {
        val reds = ArrayList<Int>(256)
        val greens = ArrayList<Int>(256)
        val blues = ArrayList<Int>(256)
        val stepX = max(1, width / 128)
        for (y in startY until endY) {
            val rowOffset = y * width
            for (x in 0 until width step stepX) {
                val index = rowOffset + x
                if (!covered[index]) continue
                val color = pixels[index]
                reds += (color shr 16) and 0xff
                greens += (color shr 8) and 0xff
                blues += color and 0xff
            }
        }
        if (reds.isEmpty()) {
            return (0xff shl 24) or (0x24 shl 16) or (0x28 shl 8) or 0x2c
        }
        reds.sort()
        greens.sort()
        blues.sort()
        val mid = reds.size / 2
        return (0xff shl 24) or (reds[mid] shl 16) or (greens[mid] shl 8) or blues[mid]
    }
}
