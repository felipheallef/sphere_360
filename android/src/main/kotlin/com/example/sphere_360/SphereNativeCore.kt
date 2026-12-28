package com.example.sphere_360

/**
 * Ponte JNI para o núcleo compartilhado em C++17 (`libsphere_core.so`).
 *
 * Em dispositivos Android reais (ARM64/ARMv7/x86_64), executa todos os
 * algoritmos matemáticos pesados em código nativo sem pausas de GC. Em JVM
 * (testes unitários locais), `isAvailable` é `false` e o pipeline usa
 * automaticamente a implementação equivalente em Kotlin.
 */
internal object SphereNativeCore {
    val isAvailable: Boolean = try {
        System.loadLibrary("sphere_core")
        true
    } catch (_: Throwable) {
        false
    }

    val version: String
        get() = if (isAvailable) nativeCoreVersion() else "kotlin_jvm_fallback"

    external fun nativeCoreVersion(): String

    external fun nativeGraphCutSeams(
        numFrames: Int,
        width: Int,
        height: Int,
        pixels: IntArray,
        valid: ByteArray,
        score: FloatArray,
        gradients: FloatArray,
        labels: IntArray,
        cycles: Int,
    )

    external fun nativeEstimateVignette(
        numSamples: Int,
        logRatio: DoubleArray,
        r2First: DoubleArray,
        r2Second: DoubleArray,
        outC1C2: DoubleArray,
    ): Boolean

    external fun nativeMbCreate(width: Int, height: Int, levels: Int): Long

    external fun nativeMbFeed(
        handle: Long,
        linR: FloatArray,
        linG: FloatArray,
        linB: FloatArray,
        valid: ByteArray,
        seamWeight: FloatArray,
    )

    external fun nativeMbBlend(
        handle: Long,
        outR: FloatArray,
        outG: FloatArray,
        outB: FloatArray,
    )

    external fun nativeMbDestroy(handle: Long)

    external fun nativePatchNadir(
        pixels: IntArray,
        covered: ByteArray,
        width: Int,
        height: Int,
        outDeg: DoubleArray,
    ): Int

    external fun nativeFillMicroHoles(
        pixels: IntArray,
        covered: ByteArray,
        width: Int,
        height: Int,
    ): Int

    external fun nativeRansac2PtRotation(
        numPairs: Int,
        fromXyz: DoubleArray,
        toXyz: DoubleArray,
        thresholdDeg: Double,
        minInliers: Int,
        seed: Int,
        outQuatWxyz: DoubleArray,
        outInlierMask: ByteArray?,
    ): Int

    external fun nativeBundleAdjustJoint(
        numFrames: Int,
        originalQuatsWxyz: DoubleArray,
        initialQuatsWxyz: DoubleArray,
        numObs: Int,
        obsFrom: IntArray,
        obsTo: IntArray,
        obsAXyz: DoubleArray,
        obsBXyz: DoubleArray,
        optimizeFocal: Boolean,
        applyLeveling: Boolean,
        outQuatsWxyz: DoubleArray,
        outFocalScale: DoubleArray,
    )

    external fun nativeExtractFeatures(
        gray: ByteArray,
        width: Int,
        height: Int,
        maxFeatures: Int,
        gridBuckets: Int,
        outXy: FloatArray,
        outDesc32b: ByteArray,
    ): Int

    external fun nativeMatchDescriptors(
        countA: Int,
        descA32b: ByteArray,
        countB: Int,
        descB32b: ByteArray,
        ratioTest: Float,
        maxHamming: Int,
        outIdxA: IntArray,
        outIdxB: IntArray,
    ): Int

    external fun nativeEstimateSeamFlow(
        primaryLuma: ByteArray,
        secondaryLuma: ByteArray,
        inBand: ByteArray,
        width: Int,
        height: Int,
        maxFlowPx: Float,
        outDx: FloatArray,
        outDy: FloatArray,
        outMeanMag: FloatArray,
    ): Int
}
