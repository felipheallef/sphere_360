package com.example.sphere_360

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Matrix
import android.media.ExifInterface
import org.opencv.android.OpenCVLoader
import org.opencv.android.Utils
import org.opencv.core.Core
import org.opencv.core.Mat
import org.opencv.core.MatOfDMatch
import org.opencv.core.MatOfKeyPoint
import org.opencv.features2d.AKAZE
import org.opencv.features2d.DescriptorMatcher
import org.opencv.features2d.Feature2D
import org.opencv.imgproc.Imgproc
import java.io.File
import kotlin.math.acos
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/** A/B switch for the geometric stage only. The default is deliberately safe. */
internal enum class SpherePoseRefinementMode {
    DISABLED,
    VISUAL_REFINEMENT;

    companion object {
        fun parse(value: String?): SpherePoseRefinementMode = when (
            value?.trim()?.uppercase()
        ) {
            VISUAL_REFINEMENT.name, "POSE_REFINEMENT_VISUAL" -> VISUAL_REFINEMENT
            else -> DISABLED
        }
    }
}

/**
 * Visual pose refinement isolated from the reference compositor.
 *
 * Coordinates intentionally match SphereReferencePanoramaGenerator: the JSON
 * quaternion is wxyz and maps camera vectors to world vectors; the renderer
 * uses its conjugate for world-to-camera projection and the optical axis is -Z.
 */
internal class SpherePoseRefiner(
    private val config: Config = Config(),
) {
    data class Config(
        val featureLongEdge: Int = 1024,
        val maxFeatures: Int = 1500,
        val gridBuckets: Int = 8,
        val ratioTest: Float = .80f,
        val minMatches: Int = 16,
        val minInliers: Int = 12,
        val ransacThresholdDegrees: Double = 2.0,
        // maxSensorDeviationDegrees limita o desvio relativo por par;
        // maxCorrectionDegrees limita a correção acumulada ao longo do giro 360°
        // (drift de giroscópio/magnetômetro pode acumular 15–25° em meia volta).
        val maxSensorDeviationDegrees: Double = 18.0,
        val maxCorrectionDegrees: Double = 30.0,
        val minPairCoverageSamples: Int = 10,
        val maxEdgesPerFrame: Int = 5,
        val iterations: Int = 24,
        val sensorRegularization: Double = .01,
    )

    data class Intrinsics(val fx: Double, val fy: Double, val cx: Double, val cy: Double)
    data class InputFrame(val path: File, val quaternion: Quaternion, val intrinsics: Intrinsics)
    data class FrameReport(val index: Int, val correctionDegrees: Double, val matches: Int, val inliers: Int, val accepted: Boolean)
    data class Result(
        val quaternions: List<Quaternion>,
        val pairsEvaluated: Int,
        val pairsAccepted: Int,
        val matchesTotal: Int,
        val inliersTotal: Int,
        val reprojectionBeforePx: Double?,
        val reprojectionAfterPx: Double?,
        val frameReports: List<FrameReport>,
        val elapsedMs: Long,
        val status: String,
        val fallbackReason: String?,
        val strategy: String = "AKAZE_GRID_2PT_RANSAC_JACOBI_LM_HUBER_JOINT_FOCAL_BA",
        val focalScale: Double = 1.0,
    )

    fun refine(frames: List<InputFrame>, mode: SpherePoseRefinementMode): Result {
        val start = System.nanoTime()
        val original = frames.map { it.quaternion.normalized() }
        var pairsEvaluated = 0
        var pairsAccepted = 0
        var totalMatches = 0
        var totalInliers = 0
        var beforeError = 0.0
        var afterError = 0.0
        var errorCount = 0
        var lastReports: List<FrameReport> = original.indices.map { FrameReport(it, 0.0, 0, 0, false) }
        fun fallback(reason: String, status: String = "FALLBACK") = Result(
            original,
            pairsEvaluated,
            pairsAccepted,
            totalMatches,
            totalInliers,
            if (errorCount == 0) null else beforeError / errorCount,
            if (errorCount == 0) null else afterError / errorCount,
            lastReports,
            (System.nanoTime() - start) / 1_000_000,
            status,
            reason,
        )
        if (mode == SpherePoseRefinementMode.DISABLED) return fallback("mode_disabled", "DISABLED")
        if (frames.size < 2) return fallback("fewer_than_two_frames")
        if (!OpenCVLoader.initLocal()) return fallback("opencv_native_initialization_failed")

        val candidates = overlapCandidates(frames)
        pairsEvaluated = candidates.size
        if (candidates.isEmpty()) return fallback("no_geometric_overlap_pairs")
        val akaze = AKAZE.create()
        val features = ArrayList<Features>(frames.size)
        try {
            frames.forEach { features += extract(it, akaze) }
            val matcher = DescriptorMatcher.create(DescriptorMatcher.BRUTEFORCE_HAMMING)
            val edges = ArrayList<Edge>()
            val observations = ArrayList<Observation>()
            for ((i, j) in candidates) {
                val matches = match(features[i], features[j], matcher)
                totalMatches += matches.size
                if (matches.size < config.minMatches) continue
                val estimate = estimateRotation(
                    matches.map { features[i].bearings[it.first] },
                    matches.map { features[j].bearings[it.second] },
                    i * 1009 + j,
                ) ?: continue
                val sensorRelative = original[j].conjugate().multiply(original[i])
                if (angle(estimate.rotation, sensorRelative) > Math.toRadians(config.maxSensorDeviationDegrees)) continue
                // Critério probabilístico de validação de par (Brown & Lowe, IJCV 2007):
                // n_inliers > 5.9 + 0.22 * n_matches.
                if (estimate.inliers.size < config.minInliers) continue
                if (estimate.inliers.size <= 5.9 + 0.22 * matches.size) continue
                edges += Edge(i, j, estimate.rotation, estimate.inliers.size, matches.size)
                pairsAccepted = edges.size
                totalInliers += estimate.inliers.size
                estimate.inliers.forEach { k ->
                    val a = features[i].bearings[matches[k].first]
                    val b = features[j].bearings[matches[k].second]
                    beforeError += pixelError(a, b, sensorRelative, frames[i], frames[j])
                    observations += Observation(i, j, a, b)
                    errorCount++
                }
            }
            if (edges.isEmpty()) return fallback("no_pair_passed_match_inlier_or_sensor_consistency")
            // Warm-start por grafo de rotações seguido de Bundle Adjustment conjunto
            // (rotações R_i + escala focal compartilhada f, LM + Huber, Brown & Lowe 2007)
            // e nivelamento global do horizonte pelo consenso de gravidade de todos os frames.
            val warmStart = optimize(original, edges)
            val (baPoses, focalScale) = bundleAdjustJoint(original, warmStart, observations)
            val refined = straightenHorizon(original, baPoses)
            observations.forEach { observation ->
                val relative = refined[observation.to].conjugate().multiply(refined[observation.from])
                val aScaled = scaleBearing(observation.fromBearing, focalScale)
                val bScaled = scaleBearing(observation.toBearing, focalScale)
                afterError += pixelError(
                    aScaled,
                    bScaled,
                    relative,
                    frames[observation.from],
                    frames[observation.to],
                )
            }
            val reports = refined.indices.map { index ->
                val correction = Math.toDegrees(angle(refined[index], original[index]))
                FrameReport(index, correction, edges.filter { it.from == index || it.to == index }.sumOf { it.matches }, edges.filter { it.from == index || it.to == index }.sumOf { it.weight }, correction <= config.maxCorrectionDegrees)
            }
            lastReports = reports
            if (errorCount == 0 || afterError > beforeError * .995) {
                return fallback("global_reprojection_error_did_not_improve")
            }
            if (reports.any { !it.accepted } || refined.indices.any { index ->
                    angle(refined[index], original[index]) > Math.toRadians(config.maxCorrectionDegrees)
                }) {
                return fallback("rotation_correction_exceeded_configured_limit")
            }
            return Result(
                refined, candidates.size, edges.size, totalMatches, totalInliers,
                if (errorCount == 0) null else beforeError / errorCount,
                if (errorCount == 0) null else afterError / errorCount,
                reports, (System.nanoTime() - start) / 1_000_000, "SUCCESS", null,
                focalScale = focalScale,
            )
        } catch (t: Throwable) {
            return fallback("exception:${t.javaClass.simpleName}:${t.message ?: "unknown"}")
        } finally {
            features.forEach { it.release() }
            akaze.clear()
        }
    }

    // Kept separate so tests can exercise the graph acceptance without images.
    internal fun optimizeForTest(original: List<Quaternion>, edges: List<RelativeConstraint>): List<Quaternion> =
        optimize(original, edges.map { Edge(it.from, it.to, it.rotation, it.weight) })

    internal fun bundleAdjustForTest(
        original: List<Quaternion>,
        observations: List<RayObservation>,
    ): List<Quaternion> = bundleAdjustJoint(
        original = original,
        initial = original,
        observations = observations.map { Observation(it.from, it.to, it.fromBearing, it.toBearing) },
        optimizeFocal = false,
    ).first

    internal fun bundleAdjustJointForTest(
        original: List<Quaternion>,
        observations: List<RayObservation>,
    ): Pair<List<Quaternion>, Double> = bundleAdjustJoint(
        original = original,
        initial = original,
        observations = observations.map { Observation(it.from, it.to, it.fromBearing, it.toBearing) },
        optimizeFocal = true,
    )

    internal fun straightenHorizonForTest(
        original: List<Quaternion>,
        refined: List<Quaternion>,
    ): List<Quaternion> = straightenHorizon(original, refined)

    internal fun estimateRotationForTest(from: List<Vec>, to: List<Vec>, seed: Int = 7): Pair<Quaternion, Int>? =
        estimateRotation(from, to, seed)?.let { it.rotation to it.inliers.size }

    internal fun angleForTest(a: Quaternion, b: Quaternion): Double = Math.toDegrees(angle(a, b))

    data class RelativeConstraint(val from: Int, val to: Int, val rotation: Quaternion, val weight: Int = 1)
    internal data class RayObservation(val from: Int, val to: Int, val fromBearing: Vec, val toBearing: Vec)

    private data class Features(val bearings: List<Vec>, val descriptors: Mat, val meanLuma: Double) {
        fun release() = descriptors.release()
    }
    private data class Edge(val from: Int, val to: Int, val rotation: Quaternion, val weight: Int, val matches: Int = weight)
    private data class Estimate(val rotation: Quaternion, val inliers: List<Int>)
    private data class Observation(
        val from: Int,
        val to: Int,
        val fromBearing: Vec,
        val toBearing: Vec,
        val weight: Double = 1.0,
        val isVisual: Boolean = true,
    )

    /**
     * Extração AKAZE em alta resolução (1024 px) com Spatial Grid Bucketing
     * (8×8 células) para distribuir keypoints uniformemente em toda a foto.
     */
    private fun extract(frame: InputFrame, detector: Feature2D): Features {
        val bitmap = oriented(frame.path)
        val targetW = max(2, bitmap.width * config.featureLongEdge / max(bitmap.width, bitmap.height))
        val targetH = max(2, bitmap.height * config.featureLongEdge / max(bitmap.width, bitmap.height))
        val small = Bitmap.createScaledBitmap(bitmap, targetW, targetH, true)
        val mat = Mat(); val gray = Mat(); val keypoints = MatOfKeyPoint(); val descriptors = Mat()
        try {
            Utils.bitmapToMat(small, mat)
            Imgproc.cvtColor(mat, gray, Imgproc.COLOR_RGBA2GRAY)
            detector.detectAndCompute(gray, Mat(), keypoints, descriptors)
            val allKps = keypoints.toArray()
            if (allKps.isEmpty() || descriptors.empty()) {
                return Features(emptyList(), Mat(), Core.mean(gray).`val`[0])
            }
            // Spatial Grid Bucketing: seleciona os top keypoints por célula.
            val grid = config.gridBuckets.coerceAtLeast(1)
            val perCellCap = max(4, config.maxFeatures / (grid * grid))
            val buckets = Array(grid * grid) { ArrayList<Int>(perCellCap * 2) }
            for (idx in allKps.indices) {
                val kp = allKps[idx]
                val cx = ((kp.pt.x / small.width) * grid).toInt().coerceIn(0, grid - 1)
                val cy = ((kp.pt.y / small.height) * grid).toInt().coerceIn(0, grid - 1)
                buckets[cy * grid + cx].add(idx)
            }
            val selected = ArrayList<Int>(min(allKps.size, config.maxFeatures))
            for (cell in buckets) {
                if (cell.isEmpty()) continue
                cell.sortByDescending { allKps[it].response }
                val take = min(cell.size, perCellCap)
                for (k in 0 until take) selected.add(cell[k])
            }
            if (selected.size > config.maxFeatures) {
                selected.sortByDescending { allKps[it].response }
                selected.subList(config.maxFeatures, selected.size).clear()
            }
            val filteredDesc = Mat(selected.size, descriptors.cols(), descriptors.type())
            val sx = bitmap.width.toDouble() / small.width
            val sy = bitmap.height.toDouble() / small.height
            val bearings = ArrayList<Vec>(selected.size)
            for ((outRow, srcRow) in selected.withIndex()) {
                descriptors.row(srcRow).copyTo(filteredDesc.row(outRow))
                val kp = allKps[srcRow]
                val u = kp.pt.x * sx
                val v = kp.pt.y * sy
                val x = (u - frame.intrinsics.cx) / frame.intrinsics.fx
                val y = -(v - frame.intrinsics.cy) / frame.intrinsics.fy
                // Sphere360's renderer uses the rear-camera optical axis -Z:
                // u=cx+fx*x/-z and v=cy-fy*y/-z.
                bearings += Vec(x, y, -1.0).normalized()
            }
            return Features(bearings, filteredDesc, Core.mean(gray).`val`[0])
        } finally {
            bitmap.recycle(); small.recycle(); mat.release(); gray.release(); keypoints.release(); descriptors.release()
        }
    }

    private fun match(a: Features, b: Features, matcher: DescriptorMatcher): List<Pair<Int, Int>> {
        if (a.descriptors.empty() || b.descriptors.empty()) return emptyList()
        val knn = ArrayList<MatOfDMatch>()
        try {
            matcher.knnMatch(a.descriptors, b.descriptors, knn, 2)
            return knn.mapNotNull { m -> m.toArray().takeIf { it.size >= 2 }?.let { if (it[0].distance < config.ratioTest * it[1].distance) it[0].queryIdx to it[0].trainIdx else null } }
        } finally { knn.forEach { it.release() } }
    }

    /** Coverage is measured by projected spherical samples, not center angle. */
    private fun overlapCandidates(frames: List<InputFrame>): List<Pair<Int, Int>> {
        val counts = Array(frames.size) { IntArray(frames.size) }
        for (y in 0 until 36) for (x in 0 until 72) {
            val lon = 2.0 * Math.PI * (x + .5) / 72 - Math.PI; val lat = Math.PI / 2 - Math.PI * (y + .5) / 36
            val d = Vec(cos(lat) * cos(lon), cos(lat) * sin(lon), sin(lat))
            val valid = frames.indices.filter { projects(frames[it], d) }
            for (a in valid.indices) for (b in a + 1 until valid.size) counts[valid[a]][valid[b]]++
        }
        return buildList {
            for (i in frames.indices) {
                val neighbours = frames.indices.filter { it > i && counts[i][it] >= config.minPairCoverageSamples }.sortedByDescending { counts[i][it] }.take(config.maxEdgesPerFrame)
                neighbours.forEach { add(i to it) }
            }
        }
    }

    private fun projects(frame: InputFrame, world: Vec): Boolean {
        val local = frame.quaternion.conjugate().rotate(world)
        if (-local.z <= 1e-6) return false
        val u = frame.intrinsics.cx + frame.intrinsics.fx * local.x / -local.z
        val v = frame.intrinsics.cy - frame.intrinsics.fy * local.y / -local.z
        return u in 0.0..(frame.intrinsics.cx * 2.0) && v in 0.0..(frame.intrinsics.cy * 2.0)
    }

    /**
     * 2-Point RANSAC em SO(3) usando solução fechada TRIAD (Black, 1964;
     * Kneip et al., 2012): precisa de apenas 2 correspondências não colineares
     * por hipótese, reduzindo exponencialmente a chance de contaminar uma
     * amostra com outliers, seguido de refinamento exato via Jacobi 4×4 (Horn).
     */
    private fun estimateRotation(from: List<Vec>, to: List<Vec>, seed: Int): Estimate? {
        if (from.size != to.size || from.size < 2) return null
        if (SphereNativeCore.isAvailable) {
            val n = from.size
            val fArr = DoubleArray(n * 3)
            val tArr = DoubleArray(n * 3)
            for (i in 0 until n) {
                fArr[i * 3] = from[i].x; fArr[i * 3 + 1] = from[i].y; fArr[i * 3 + 2] = from[i].z
                tArr[i * 3] = to[i].x; tArr[i * 3 + 1] = to[i].y; tArr[i * 3 + 2] = to[i].z
            }
            val outQ = DoubleArray(4)
            val mask = ByteArray(n)
            val count = SphereNativeCore.nativeRansac2PtRotation(
                n, fArr, tArr, config.ransacThresholdDegrees, config.minInliers, seed, outQ, mask
            )
            if (count < config.minInliers) return null
            val inliers = ArrayList<Int>(count)
            for (i in 0 until n) if (mask[i] != 0.toByte()) inliers.add(i)
            return Estimate(Quaternion(outQ[0], outQ[1], outQ[2], outQ[3]).normalized(), inliers)
        }
        val threshRad = Math.toRadians(config.ransacThresholdDegrees)
        val random = java.util.Random(seed.toLong())
        var best: Quaternion? = null
        var bestInliers = emptyList<Int>()
        repeat(240) {
            val i0 = random.nextInt(from.size)
            var i1 = random.nextInt(from.size - 1)
            if (i1 >= i0) i1++
            val a0 = from[i0]; val a1 = from[i1]
            val b0 = to[i0]; val b1 = to[i1]
            val dotA = a0.dot(a1).coerceIn(-1.0, 1.0)
            val dotB = b0.dot(b1).coerceIn(-1.0, 1.0)
            if (kotlin.math.abs(dotA) > 0.995 || kotlin.math.abs(dotB) > 0.995) return@repeat
            // Pré-filtro geométrico gratuito: rotações em SO(3) preservam o ângulo entre raios.
            if (kotlin.math.abs(acos(dotA) - acos(dotB)) > 2.0 * threshRad) return@repeat
            val candidate = triadRotation(a0, a1, b0, b1) ?: return@repeat
            val inliers = from.indices.filter { angularResidual(candidate.rotate(from[it]), to[it]) <= threshRad }
            if (inliers.size > bestInliers.size) {
                best = candidate
                bestInliers = inliers
            }
        }
        best ?: return null
        if (bestInliers.size < config.minInliers) return null
        return Estimate(wahba(bestInliers.map { from[it] }, bestInliers.map { to[it] }), bestInliers)
    }

    /** Solução fechada 2-pt TRIAD em SO(3) que mapeia (a0, a1) -> (b0, b1). */
    private fun triadRotation(a0: Vec, a1: Vec, b0: Vec, b1: Vec): Quaternion? {
        val e1 = a0.normalized()
        val e2Raw = e1.cross(a1)
        val e2Norm = e2Raw.norm()
        if (e2Norm < 1e-6) return null
        val e2 = Vec(e2Raw.x / e2Norm, e2Raw.y / e2Norm, e2Raw.z / e2Norm)
        val e3 = e1.cross(e2)

        val f1 = b0.normalized()
        val f2Raw = f1.cross(b1)
        val f2Norm = f2Raw.norm()
        if (f2Norm < 1e-6) return null
        val f2 = Vec(f2Raw.x / f2Norm, f2Raw.y / f2Norm, f2Raw.z / f2Norm)
        val f3 = f1.cross(f2)

        // R = F * E^T
        val r00 = f1.x * e1.x + f2.x * e2.x + f3.x * e3.x
        val r01 = f1.x * e1.y + f2.x * e2.y + f3.x * e3.y
        val r02 = f1.x * e1.z + f2.x * e2.z + f3.x * e3.z
        val r10 = f1.y * e1.x + f2.y * e2.x + f3.y * e3.x
        val r11 = f1.y * e1.y + f2.y * e2.y + f3.y * e3.y
        val r12 = f1.y * e1.z + f2.y * e2.z + f3.y * e3.z
        val r20 = f1.z * e1.x + f2.z * e2.x + f3.z * e3.x
        val r21 = f1.z * e1.y + f2.z * e2.y + f3.z * e3.y
        val r22 = f1.z * e1.z + f2.z * e2.z + f3.z * e3.z
        return rotationMatrixToQuaternion(r00, r01, r02, r10, r11, r12, r20, r21, r22)
    }

    /** Conversão exata e numericamente estável (Shepperd) de SO(3) para quatérnio Hamilton wxyz. */
    private fun rotationMatrixToQuaternion(
        r00: Double, r01: Double, r02: Double,
        r10: Double, r11: Double, r12: Double,
        r20: Double, r21: Double, r22: Double,
    ): Quaternion {
        val trace = r00 + r11 + r22
        return when {
            trace > 0.0 -> {
                val s = 2.0 * sqrt(1.0 + trace)
                Quaternion(0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s).normalized()
            }
            r00 > r11 && r00 > r22 -> {
                val s = 2.0 * sqrt(max(1e-12, 1.0 + r00 - r11 - r22))
                Quaternion((r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s).normalized()
            }
            r11 > r22 -> {
                val s = 2.0 * sqrt(max(1e-12, 1.0 + r11 - r00 - r22))
                Quaternion((r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s).normalized()
            }
            else -> {
                val s = 2.0 * sqrt(max(1e-12, 1.0 + r22 - r00 - r11))
                Quaternion((r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s).normalized()
            }
        }
    }

    /**
     * Método exato de Horn/Davenport (Jacobi 4×4 na matriz simétrica N) para a
     * rotação própria que mapeia `from` → `to`. Converge à precisão de máquina
     * para qualquer ângulo (inclusive perto de 180°) e FOV estreito.
     */
    private fun wahba(from: List<Vec>, to: List<Vec>): Quaternion {
        val s = Array(3) { DoubleArray(3) }
        from.indices.forEach { i ->
            val a = from[i]; val b = to[i]
            s[0][0] += b.x*a.x; s[0][1] += b.x*a.y; s[0][2] += b.x*a.z
            s[1][0] += b.y*a.x; s[1][1] += b.y*a.y; s[1][2] += b.y*a.z
            s[2][0] += b.z*a.x; s[2][1] += b.z*a.y; s[2][2] += b.z*a.z
        }
        val tr = s[0][0] + s[1][1] + s[2][2]
        // Com S = sum(b * a^T), o termo linear de b^T (2 w (v x a)) é 2 w v^T (a x b):
        // (a x b)_x = s[2][1] - s[1][2], (a x b)_y = s[0][2] - s[2][0], (a x b)_z = s[1][0] - s[0][1].
        val z0 = s[2][1] - s[1][2]
        val z1 = s[0][2] - s[2][0]
        val z2 = s[1][0] - s[0][1]
        val a = arrayOf(
            doubleArrayOf(tr, z0, z1, z2),
            doubleArrayOf(z0, s[0][0] - s[1][1] - s[2][2], s[0][1] + s[1][0], s[0][2] + s[2][0]),
            doubleArrayOf(z1, s[0][1] + s[1][0], -s[0][0] + s[1][1] - s[2][2], s[1][2] + s[2][1]),
            doubleArrayOf(z2, s[0][2] + s[2][0], s[1][2] + s[2][1], -s[0][0] - s[1][1] + s[2][2]),
        )
        // Autovetores acumulados em v (inicialmente identidade 4×4).
        val v = Array(4) { r -> DoubleArray(4) { c -> if (r == c) 1.0 else 0.0 } }
        repeat(24) {
            var p = 0; var q = 1
            var maxOff = kotlin.math.abs(a[0][1])
            for (i in 0 until 4) {
                for (j in i + 1 until 4) {
                    val mag = kotlin.math.abs(a[i][j])
                    if (mag > maxOff) { maxOff = mag; p = i; q = j }
                }
            }
            if (maxOff < 1e-12) return@repeat
            val app = a[p][p]; val aqq = a[q][q]; val apq = a[p][q]
            val tau = (aqq - app) / (2.0 * apq)
            val t = if (tau >= 0.0) 1.0 / (tau + sqrt(1.0 + tau * tau)) else -1.0 / (-tau + sqrt(1.0 + tau * tau))
            val c = 1.0 / sqrt(1.0 + t * t)
            val sn = t * c
            a[p][p] = app - t * apq
            a[q][q] = aqq + t * apq
            a[p][q] = 0.0; a[q][p] = 0.0
            for (k in 0 until 4) {
                if (k != p && k != q) {
                    val akp = a[k][p]; val akq = a[k][q]
                    a[k][p] = c * akp - sn * akq; a[p][k] = a[k][p]
                    a[k][q] = sn * akp + c * akq; a[q][k] = a[k][q]
                }
                val vkp = v[k][p]; val vkq = v[k][q]
                v[k][p] = c * vkp - sn * vkq
                v[k][q] = sn * vkp + c * vkq
            }
        }
        var bestCol = 0
        for (c in 1 until 4) if (a[c][c] > a[bestCol][bestCol]) bestCol = c
        return Quaternion(v[0][bestCol], v[1][bestCol], v[2][bestCol], v[3][bestCol]).normalized()
    }

    private fun optimize(original: List<Quaternion>, edges: List<Edge>): List<Quaternion> {
        if (original.isEmpty() || edges.isEmpty()) return original.map { it.normalized() }
        // Identifica componentes conectados e ancora o nó de menor índice de cada
        // componente para evitar deriva global (gauge freedom) em subgrafos desconexos.
        val parent = IntArray(original.size) { it }
        fun find(x: Int): Int {
            var r = x
            while (parent[r] != r) { parent[r] = parent[parent[r]]; r = parent[r] }
            return r
        }
        edges.forEach { e ->
            val ra = find(e.from); val rb = find(e.to)
            if (ra != rb) {
                if (ra < rb) parent[rb] = ra else parent[ra] = rb
            }
        }
        val anchors = BooleanArray(original.size)
        for (i in original.indices) anchors[find(i)] = true

        val q = original.toMutableList()
        repeat(config.iterations) {
            edges.forEach { e ->
                val targetTo = q[e.from].multiply(e.rotation.conjugate())
                val alpha = (e.weight / (e.weight + 12.0)).coerceIn(.15, .75)
                if (!anchors[e.to]) q[e.to] = Quaternion.slerp(q[e.to], targetTo, alpha)
                if (!anchors[e.from]) {
                    val targetFrom = q[e.to].multiply(e.rotation)
                    q[e.from] = Quaternion.slerp(q[e.from], targetFrom, alpha)
                }
            }
            for (i in q.indices) {
                if (anchors[i]) {
                    q[i] = original[i]
                } else {
                    q[i] = Quaternion.slerp(q[i], original[i], config.sensorRegularization)
                }
            }
        }
        return q.map { it.normalized() }
    }

    /**
     * Reprojeta um raio unitário para uma distância focal reescalada por
     * `focalScale` (f' = f * focalScale). Como x_n = (u - cx) / f, escalar f
     * por `focalScale` divide os componentes transversais (x, y) por `focalScale`.
     */
    private fun scaleBearing(v: Vec, focalScale: Double): Vec {
        if (kotlin.math.abs(focalScale - 1.0) < 1e-12) return v
        return Vec(v.x / focalScale, v.y / focalScale, v.z).normalized()
    }

    /** Derivada exata ∂d/∂s de `scaleBearing(v, exp(s))` avaliada no raio unitário atual `d`. */
    private fun dBearingDLogFocal(d: Vec): Vec {
        val dz2 = d.z * d.z
        val xy2 = d.x * d.x + d.y * d.y
        return Vec(-d.x * dz2, -d.y * dz2, d.z * xy2)
    }

    /**
     * Bundle Adjustment global conjunto em SO(3) × R_+ (Brown & Lowe, IJCV 2007;
     * Szeliski, 2006): otimiza simultaneamente as rotações R_i de todas as câmeras
     * e o fator de escala focal compartilhado f' = f * exp(s) via Levenberg-Marquardt
     * com perda robusta de Huber e solver exato de Cholesky.
     */
    private fun bundleAdjustJoint(
        original: List<Quaternion>,
        initial: List<Quaternion>,
        observations: List<Observation>,
        optimizeFocal: Boolean = true,
        maxIterations: Int = 24,
        huberDelta: Double = 0.015,
        gravityPriorWeight: Double = 0.25,
        yawPriorWeight: Double = 0.02,
        focalPriorWeight: Double = 2.0,
    ): Pair<List<Quaternion>, Double> {
        val n = original.size
        if (n < 2 || observations.isEmpty()) return initial.map { it.normalized() } to 1.0
        if (SphereNativeCore.isAvailable) {
            val origArr = DoubleArray(n * 4)
            val initArr = DoubleArray(n * 4)
            for (i in 0 until n) {
                val o = original[i].normalized()
                val p = initial[i].normalized()
                origArr[i * 4] = o.w; origArr[i * 4 + 1] = o.x; origArr[i * 4 + 2] = o.y; origArr[i * 4 + 3] = o.z
                initArr[i * 4] = p.w; initArr[i * 4 + 1] = p.x; initArr[i * 4 + 2] = p.y; initArr[i * 4 + 3] = p.z
            }
            val m = observations.size
            val fromIdx = IntArray(m) { observations[it].from }
            val toIdx = IntArray(m) { observations[it].to }
            val aArr = DoubleArray(m * 3)
            val bArr = DoubleArray(m * 3)
            for (k in 0 until m) {
                val a = observations[k].fromBearing
                val b = observations[k].toBearing
                aArr[k * 3] = a.x; aArr[k * 3 + 1] = a.y; aArr[k * 3 + 2] = a.z
                bArr[k * 3] = b.x; bArr[k * 3 + 1] = b.y; bArr[k * 3 + 2] = b.z
            }
            val outQ = DoubleArray(n * 4)
            val outF = DoubleArray(1)
            SphereNativeCore.nativeBundleAdjustJoint(
                n, origArr, initArr, m, fromIdx, toIdx, aArr, bArr,
                optimizeFocal, false, outQ, outF
            )
            val poses = List(n) { i ->
                Quaternion(outQ[i * 4], outQ[i * 4 + 1], outQ[i * 4 + 2], outQ[i * 4 + 3]).normalized()
            }
            return poses to outF[0]
        }

        val parent = IntArray(n) { it }
        fun find(x: Int): Int {
            var r = x
            while (parent[r] != r) { parent[r] = parent[parent[r]]; r = parent[r] }
            return r
        }
        val degree = IntArray(n)
        observations.forEach { obs ->
            degree[obs.from]++; degree[obs.to]++
            val ra = find(obs.from); val rb = find(obs.to)
            if (ra != rb) {
                if (ra < rb) parent[rb] = ra else parent[ra] = rb
            }
        }

        // Conecta frames sem textura (ex.: teto liso, degree == 0) ou componentes
        // desconexos usando fatores relativos fracos do IMU (ΔR_imu = R_j^T R_i).
        val allObservations = ArrayList<Observation>(observations.size + n * 2)
        allObservations.addAll(observations)
        val imuBasis = arrayOf(Vec(0.0, 0.0, -1.0), Vec(0.0, 1.0, 0.0))
        val imuBridgeWeight = 0.08
        for (i in 1 until n) {
            val ra = find(i - 1); val rb = find(i)
            if (ra != rb) {
                val rel = original[i].conjugate().multiply(original[i - 1])
                for (a in imuBasis) {
                    val b = rel.rotate(a)
                    allObservations += Observation(i - 1, i, a, b, imuBridgeWeight, isVisual = false)
                }
                degree[i - 1]++; degree[i]++
                if (ra < rb) parent[rb] = ra else parent[ra] = rb
            }
        }

        val anchors = BooleanArray(n)
        for (i in 0 until n) anchors[find(i)] = true

        val varIdx = IntArray(n) { -1 }
        var numFree = 0
        for (i in 0 until n) {
            if (!anchors[i] && degree[i] > 0) varIdx[i] = numFree++
        }
        if (numFree == 0) return initial.map { it.normalized() } to 1.0
        val focalIdx = if (optimizeFocal) numFree * 3 else -1
        val dim = numFree * 3 + if (optimizeFocal) 1 else 0

        fun huberCost(e: Double): Double =
            if (e <= huberDelta) 0.5 * e * e else huberDelta * (e - 0.5 * huberDelta)

        fun totalCost(poses: List<Quaternion>, logFocal: Double): Double {
            val fScale = exp(logFocal)
            var cost = 0.0
            for (obs in allObservations) {
                val a = if (obs.isVisual) scaleBearing(obs.fromBearing, fScale) else obs.fromBearing
                val b = if (obs.isVisual) scaleBearing(obs.toBearing, fScale) else obs.toBearing
                val u = poses[obs.from].rotate(a)
                val v = poses[obs.to].rotate(b)
                val rx = u.x - v.x; val ry = u.y - v.y; val rz = u.z - v.z
                cost += obs.weight * huberCost(sqrt(rx * rx + ry * ry + rz * rz))
            }
            if (gravityPriorWeight > 0.0 || yawPriorWeight > 0.0) {
                for (i in 0 until n) {
                    if (varIdx[i] < 0) continue
                    val p = logRotation(poses[i].multiply(original[i].conjugate()))
                    cost += 0.5 * (gravityPriorWeight * (p.x * p.x + p.y * p.y) + yawPriorWeight * p.z * p.z)
                }
            }
            if (focalIdx >= 0 && focalPriorWeight > 0.0) {
                cost += 0.5 * focalPriorWeight * logFocal * logFocal
            }
            return cost
        }

        val current = initial.map { it.normalized() }.toMutableList()
        var currentLogFocal = 0.0
        var currentCost = totalCost(current, currentLogFocal)
        var lambda = 1e-3

        val hMat = Array(dim) { DoubleArray(dim) }
        val gVec = DoubleArray(dim)

        fun addJtJ(baseR: Int, baseC: Int, a: Vec, b: Vec, w: Double) {
            val dot = a.x * b.x + a.y * b.y + a.z * b.z
            hMat[baseR][baseC] += w * (dot - b.x * a.x)
            hMat[baseR][baseC + 1] += w * (-b.x * a.y)
            hMat[baseR][baseC + 2] += w * (-b.x * a.z)
            hMat[baseR + 1][baseC] += w * (-b.y * a.x)
            hMat[baseR + 1][baseC + 1] += w * (dot - b.y * a.y)
            hMat[baseR + 1][baseC + 2] += w * (-b.y * a.z)
            hMat[baseR + 2][baseC] += w * (-b.z * a.x)
            hMat[baseR + 2][baseC + 1] += w * (-b.z * a.y)
            hMat[baseR + 2][baseC + 2] += w * (dot - b.z * a.z)
        }

        for (iter in 0 until maxIterations) {
            for (r in 0 until dim) {
                hMat[r].fill(0.0)
                gVec[r] = 0.0
            }
            val fScale = exp(currentLogFocal)

            for (obs in allObservations) {
                val vi = varIdx[obs.from]
                val vj = varIdx[obs.to]
                val useFocal = focalIdx >= 0 && obs.isVisual
                if (vi < 0 && vj < 0 && !useFocal) continue

                val a = if (useFocal) scaleBearing(obs.fromBearing, fScale) else obs.fromBearing
                val b = if (useFocal) scaleBearing(obs.toBearing, fScale) else obs.toBearing
                val u = current[obs.from].rotate(a)
                val v = current[obs.to].rotate(b)
                val rx = u.x - v.x; val ry = u.y - v.y; val rz = u.z - v.z
                val err = sqrt(rx * rx + ry * ry + rz * rz)
                val w = obs.weight * if (err <= huberDelta) 1.0 else huberDelta / err

                if (vi >= 0) {
                    val bi = vi * 3
                    addJtJ(bi, bi, u, u, w)
                    gVec[bi] += w * (ry * u.z - rz * u.y)
                    gVec[bi + 1] += w * (rz * u.x - rx * u.z)
                    gVec[bi + 2] += w * (rx * u.y - ry * u.x)
                }
                if (vj >= 0) {
                    val bj = vj * 3
                    addJtJ(bj, bj, v, v, w)
                    gVec[bj] += w * (v.y * rz - v.z * ry)
                    gVec[bj + 1] += w * (v.z * rx - v.x * rz)
                    gVec[bj + 2] += w * (v.x * ry - v.y * rx)
                }
                if (vi >= 0 && vj >= 0) {
                    val bi = vi * 3
                    val bj = vj * 3
                    addJtJ(bi, bj, u, v, -w)
                    addJtJ(bj, bi, v, u, -w)
                }
                if (useFocal) {
                    val duDs = current[obs.from].rotate(dBearingDLogFocal(a))
                    val dvDs = current[obs.to].rotate(dBearingDLogFocal(b))
                    val jf = Vec(duDs.x - dvDs.x, duDs.y - dvDs.y, duDs.z - dvDs.z)
                    hMat[focalIdx][focalIdx] += w * jf.dot(jf)
                    gVec[focalIdx] -= w * (jf.x * rx + jf.y * ry + jf.z * rz)
                    if (vi >= 0) {
                        val bi = vi * 3
                        val his = u.cross(jf)
                        hMat[bi][focalIdx] += w * his.x
                        hMat[bi + 1][focalIdx] += w * his.y
                        hMat[bi + 2][focalIdx] += w * his.z
                        hMat[focalIdx][bi] += w * his.x
                        hMat[focalIdx][bi + 1] += w * his.y
                        hMat[focalIdx][bi + 2] += w * his.z
                    }
                    if (vj >= 0) {
                        val bj = vj * 3
                        val hjs = jf.cross(v)
                        hMat[bj][focalIdx] += w * hjs.x
                        hMat[bj + 1][focalIdx] += w * hjs.y
                        hMat[bj + 2][focalIdx] += w * hjs.z
                        hMat[focalIdx][bj] += w * hjs.x
                        hMat[focalIdx][bj + 1] += w * hjs.y
                        hMat[focalIdx][bj + 2] += w * hjs.z
                    }
                }
            }

            if (gravityPriorWeight > 0.0 || yawPriorWeight > 0.0) {
                for (i in 0 until n) {
                    val vi = varIdx[i]
                    if (vi < 0) continue
                    val b = vi * 3
                    val p = logRotation(current[i].multiply(original[i].conjugate()))
                    hMat[b][b] += gravityPriorWeight
                    hMat[b + 1][b + 1] += gravityPriorWeight
                    hMat[b + 2][b + 2] += yawPriorWeight
                    gVec[b] -= gravityPriorWeight * p.x
                    gVec[b + 1] -= gravityPriorWeight * p.y
                    gVec[b + 2] -= yawPriorWeight * p.z
                }
            }
            if (focalIdx >= 0 && focalPriorWeight > 0.0) {
                hMat[focalIdx][focalIdx] += focalPriorWeight
                gVec[focalIdx] -= focalPriorWeight * currentLogFocal
            }

            var accepted = false
            var maxStep = 0.0
            for (trial in 0 until 6) {
                val damped = Array(dim) { r ->
                    DoubleArray(dim) { c ->
                        if (r == c) hMat[r][c] * (1.0 + lambda) + 1e-6 else hMat[r][c]
                    }
                }
                val step = solveCholesky(damped, gVec)
                if (step == null) {
                    lambda = min(lambda * 10.0, 1e6)
                    continue
                }
                maxStep = step.maxOfOrNull { kotlin.math.abs(it) } ?: 0.0
                val candidate = current.toMutableList()
                for (i in 0 until n) {
                    val vi = varIdx[i]
                    if (vi < 0) continue
                    val b = vi * 3
                    val delta = expRotation(step[b], step[b + 1], step[b + 2])
                    candidate[i] = delta.multiply(current[i])
                }
                val candLogFocal = if (focalIdx >= 0) {
                    (currentLogFocal + step[focalIdx]).coerceIn(-0.15, 0.15)
                } else {
                    0.0
                }
                val candCost = totalCost(candidate, candLogFocal)
                if (candCost < currentCost) {
                    for (i in 0 until n) current[i] = candidate[i]
                    currentLogFocal = candLogFocal
                    currentCost = candCost
                    lambda = max(lambda / 3.0, 1e-7)
                    accepted = true
                    break
                } else {
                    lambda = min(lambda * 5.0, 1e6)
                }
            }
            if (!accepted || maxStep < 1e-6) break
        }
        return current.map { it.normalized() } to exp(currentLogFocal)
    }

    /**
     * Nivelamento global do horizonte (*Automatic Straightening*, Brown & Lowe
     * 2007, Sec. 5): calcula o consenso do vetor gravidade de todos os frames
     * no referencial otimizado e aplica uma única rotação rígida global para
     * alinhar o eixo vertical do panorama com +Z, eliminando inclinação em onda
     * causada por ruído de pitch/roll no frame âncora.
     */
    private fun straightenHorizon(
        original: List<Quaternion>,
        poses: List<Quaternion>,
    ): List<Quaternion> {
        if (original.size != poses.size || poses.isEmpty()) return poses
        val up = Vec(0.0, 0.0, 1.0)
        var sx = 0.0
        var sy = 0.0
        var sz = 0.0
        for (i in poses.indices) {
            val gCam = original[i].conjugate().rotate(up)
            val gWorld = poses[i].rotate(gCam)
            sx += gWorld.x
            sy += gWorld.y
            sz += gWorld.z
        }
        val norm = sqrt(sx * sx + sy * sy + sz * sz)
        if (norm < 1e-6) return poses
        val gMean = Vec(sx / norm, sy / norm, sz / norm)
        val axis = gMean.cross(up)
        val sinA = axis.norm()
        val cosA = gMean.dot(up).coerceIn(-1.0, 1.0)
        val tiltRad = kotlin.math.atan2(sinA, cosA)
        if (tiltRad < 1e-6 || tiltRad > Math.toRadians(12.0)) return poses
        val ax = axis.x / sinA
        val ay = axis.y / sinA
        val az = axis.z / sinA
        val qLevel = expRotation(ax * tiltRad, ay * tiltRad, az * tiltRad)
        return poses.map { qLevel.multiply(it).normalized() }
    }

    private fun expRotation(wx: Double, wy: Double, wz: Double): Quaternion {
        val theta = sqrt(wx * wx + wy * wy + wz * wz)
        if (theta < 1e-10) return Quaternion(1.0, 0.5 * wx, 0.5 * wy, 0.5 * wz).normalized()
        val half = 0.5 * theta
        val s = sin(half) / theta
        return Quaternion(cos(half), wx * s, wy * s, wz * s).normalized()
    }

    private fun logRotation(qInput: Quaternion): Vec {
        val q = if (qInput.w < 0.0) Quaternion(-qInput.w, -qInput.x, -qInput.y, -qInput.z) else qInput
        val vNorm = sqrt(q.x * q.x + q.y * q.y + q.z * q.z)
        if (vNorm < 1e-10) return Vec(2.0 * q.x, 2.0 * q.y, 2.0 * q.z)
        val scale = 2.0 * kotlin.math.atan2(vNorm, q.w) / vNorm
        return Vec(q.x * scale, q.y * scale, q.z * scale)
    }

    /** Solver exato via decomposição de Cholesky (L L^T x = b) para matriz SPD. */
    private fun solveCholesky(a: Array<DoubleArray>, b: DoubleArray): DoubleArray? {
        val n = b.size
        val l = Array(n) { DoubleArray(n) }
        for (i in 0 until n) {
            for (j in 0..i) {
                var sum = a[i][j]
                for (k in 0 until j) sum -= l[i][k] * l[j][k]
                if (i == j) {
                    if (sum <= 1e-14 || !sum.isFinite()) return null
                    l[i][j] = sqrt(sum)
                } else {
                    l[i][j] = sum / l[j][j]
                }
            }
        }
        val y = DoubleArray(n)
        for (i in 0 until n) {
            var sum = b[i]
            for (k in 0 until i) sum -= l[i][k] * y[k]
            y[i] = sum / l[i][i]
        }
        val x = DoubleArray(n)
        for (i in n - 1 downTo 0) {
            var sum = y[i]
            for (k in i + 1 until n) sum -= l[k][i] * x[k]
            x[i] = sum / l[i][i]
        }
        return x
    }

    private fun pixelError(a: Vec, b: Vec, rotation: Quaternion, fa: InputFrame, fb: InputFrame): Double =
        Math.toDegrees(angularResidual(rotation.rotate(a), b)) * (fa.intrinsics.fx + fb.intrinsics.fx) / 2.0 * Math.PI / 180.0

    private fun angularResidual(a: Vec, b: Vec) = acos(a.normalized().dot(b.normalized()).coerceIn(-1.0, 1.0))
    private fun angle(a: Quaternion, b: Quaternion): Double {
        val dot = (a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z).let { kotlin.math.abs(it) }.coerceIn(-1.0, 1.0)
        return 2.0 * acos(dot)
    }
    private fun normalize(v: DoubleArray): DoubleArray { val n = sqrt(v.sumOf { it * it }); return v.map { it / n }.toDoubleArray() }

    internal data class Vec(val x: Double, val y: Double, val z: Double) {
        fun norm(): Double = sqrt(x * x + y * y + z * z)
        fun normalized(): Vec { val n = norm(); return Vec(x / n, y / n, z / n) }
        fun dot(o: Vec) = x * o.x + y * o.y + z * o.z
        fun cross(o: Vec) = Vec(y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x)
    }

    internal data class Quaternion(val w: Double, val x: Double, val y: Double, val z: Double) {
        fun normalized(): Quaternion { val n=sqrt(w*w+x*x+y*y+z*z); return Quaternion(w/n,x/n,y/n,z/n) }
        fun conjugate() = Quaternion(w,-x,-y,-z)
        fun multiply(o: Quaternion) = Quaternion(w*o.w-x*o.x-y*o.y-z*o.z,w*o.x+x*o.w+y*o.z-z*o.y,w*o.y-x*o.z+y*o.w+z*o.x,w*o.z+x*o.y-y*o.x+z*o.w).normalized()
        fun rotate(v: Vec): Vec { val t=Vec(2*(y*v.z-z*v.y),2*(z*v.x-x*v.z),2*(x*v.y-y*v.x)); return Vec(v.x+w*t.x+y*t.z-z*t.y,v.y+w*t.y+z*t.x-x*t.z,v.z+w*t.z+x*t.y-y*t.x) }
        companion object {
            fun slerp(a: Quaternion, b: Quaternion, t: Double): Quaternion { var q=b; var d=a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z; if(d<0){q=Quaternion(-b.w,-b.x,-b.y,-b.z);d=-d}; if(d>.9995)return Quaternion(a.w+(q.w-a.w)*t,a.x+(q.x-a.x)*t,a.y+(q.y-a.y)*t,a.z+(q.z-a.z)*t).normalized(); val th=acos(d); val s=sin(th); return Quaternion((a.w*sin((1-t)*th)+q.w*sin(t*th))/s,(a.x*sin((1-t)*th)+q.x*sin(t*th))/s,(a.y*sin((1-t)*th)+q.y*sin(t*th))/s,(a.z*sin((1-t)*th)+q.z*sin(t*th))/s) }
        }
    }

    private fun oriented(file: File): Bitmap {
        val bounds = BitmapFactory.Options().apply { inJustDecodeBounds = true }
        BitmapFactory.decodeFile(file.path, bounds)
        val longEdge = max(bounds.outWidth, bounds.outHeight)
        var sampleSize = 1
        while (longEdge / (sampleSize * 2) >= SphereReferencePanoramaGenerator.MAX_DECODE_LONG_EDGE) {
            sampleSize *= 2
        }
        val source = BitmapFactory.decodeFile(
            file.path,
            BitmapFactory.Options().apply { inSampleSize = sampleSize },
        ) ?: error("decode failed: ${file.path}")
        val exif = ExifInterface(file.path)
        val m = Matrix()
        when (exif.getAttributeInt(ExifInterface.TAG_ORIENTATION, ExifInterface.ORIENTATION_NORMAL)) {
            ExifInterface.ORIENTATION_ROTATE_90 -> m.postRotate(90f)
            ExifInterface.ORIENTATION_ROTATE_180 -> m.postRotate(180f)
            ExifInterface.ORIENTATION_ROTATE_270 -> m.postRotate(270f)
        }
        if (m.isIdentity) return source
        val out = Bitmap.createBitmap(source, 0, 0, source.width, source.height, m, true)
        if (out !== source) source.recycle()
        return out
    }
}
