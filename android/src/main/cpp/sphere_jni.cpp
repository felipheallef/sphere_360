#include <jni.h>
#include <cstdint>
#include <vector>

#include "sphere_core.h"

extern "C" {

JNIEXPORT jstring JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeCoreVersion(JNIEnv* env, jobject) {
    return env->NewStringUTF(sphere_core_version());
}

JNIEXPORT void JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeGraphCutSeams(
    JNIEnv* env, jobject,
    jint numFrames, jint width, jint height,
    jintArray pixelsArr, jbyteArray validArr, jfloatArray scoreArr, jfloatArray gradArr,
    jintArray labelsArr, jint cycles) {
    jint* pixels = env->GetIntArrayElements(pixelsArr, nullptr);
    jbyte* valid = env->GetByteArrayElements(validArr, nullptr);
    jfloat* score = env->GetFloatArrayElements(scoreArr, nullptr);
    jfloat* grad = env->GetFloatArrayElements(gradArr, nullptr);
    jint* labels = env->GetIntArrayElements(labelsArr, nullptr);

    sphere_graph_cut_seams(
        numFrames, width, height,
        reinterpret_cast<const uint32_t*>(pixels),
        reinterpret_cast<const uint8_t*>(valid),
        score, grad,
        reinterpret_cast<int32_t*>(labels),
        cycles);

    env->ReleaseIntArrayElements(pixelsArr, pixels, JNI_ABORT);
    env->ReleaseByteArrayElements(validArr, valid, JNI_ABORT);
    env->ReleaseFloatArrayElements(scoreArr, score, JNI_ABORT);
    env->ReleaseFloatArrayElements(gradArr, grad, JNI_ABORT);
    env->ReleaseIntArrayElements(labelsArr, labels, 0);
}

JNIEXPORT jboolean JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeEstimateVignette(
    JNIEnv* env, jobject,
    jint numSamples,
    jdoubleArray logRatioArr, jdoubleArray r2FirstArr, jdoubleArray r2SecondArr,
    jdoubleArray outC1C2Arr) {
    jdouble* lr = env->GetDoubleArrayElements(logRatioArr, nullptr);
    jdouble* r1 = env->GetDoubleArrayElements(r2FirstArr, nullptr);
    jdouble* r2 = env->GetDoubleArrayElements(r2SecondArr, nullptr);
    jdouble* out = env->GetDoubleArrayElements(outC1C2Arr, nullptr);

    double c1 = 0.0, c2 = 0.0;
    int32_t ok = sphere_estimate_vignette(numSamples, lr, r1, r2, &c1, &c2);
    out[0] = c1;
    out[1] = c2;

    env->ReleaseDoubleArrayElements(logRatioArr, lr, JNI_ABORT);
    env->ReleaseDoubleArrayElements(r2FirstArr, r1, JNI_ABORT);
    env->ReleaseDoubleArrayElements(r2SecondArr, r2, JNI_ABORT);
    env->ReleaseDoubleArrayElements(outC1C2Arr, out, 0);
    return ok != 0 ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jlong JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeMbCreate(
    JNIEnv*, jobject, jint width, jint height, jint levels) {
    return reinterpret_cast<jlong>(sphere_mb_create(width, height, levels));
}

JNIEXPORT void JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeMbFeed(
    JNIEnv* env, jobject, jlong handlePtr,
    jfloatArray linRArr, jfloatArray linGArr, jfloatArray linBArr,
    jbyteArray validArr, jfloatArray seamWArr) {
    auto* handle = reinterpret_cast<SphereMultiBandHandle*>(handlePtr);
    if (!handle) return;
    jfloat* r = env->GetFloatArrayElements(linRArr, nullptr);
    jfloat* g = env->GetFloatArrayElements(linGArr, nullptr);
    jfloat* b = env->GetFloatArrayElements(linBArr, nullptr);
    jbyte* v = env->GetByteArrayElements(validArr, nullptr);
    jfloat* w = env->GetFloatArrayElements(seamWArr, nullptr);

    sphere_mb_feed(handle, r, g, b, reinterpret_cast<const uint8_t*>(v), w);

    env->ReleaseFloatArrayElements(linRArr, r, JNI_ABORT);
    env->ReleaseFloatArrayElements(linGArr, g, JNI_ABORT);
    env->ReleaseFloatArrayElements(linBArr, b, JNI_ABORT);
    env->ReleaseByteArrayElements(validArr, v, JNI_ABORT);
    env->ReleaseFloatArrayElements(seamWArr, w, JNI_ABORT);
}

JNIEXPORT void JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeMbBlend(
    JNIEnv* env, jobject, jlong handlePtr,
    jfloatArray outRArr, jfloatArray outGArr, jfloatArray outBArr) {
    auto* handle = reinterpret_cast<SphereMultiBandHandle*>(handlePtr);
    if (!handle) return;
    jfloat* r = env->GetFloatArrayElements(outRArr, nullptr);
    jfloat* g = env->GetFloatArrayElements(outGArr, nullptr);
    jfloat* b = env->GetFloatArrayElements(outBArr, nullptr);

    sphere_mb_blend(handle, r, g, b);

    env->ReleaseFloatArrayElements(outRArr, r, 0);
    env->ReleaseFloatArrayElements(outGArr, g, 0);
    env->ReleaseFloatArrayElements(outBArr, b, 0);
}

JNIEXPORT void JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeMbDestroy(
    JNIEnv*, jobject, jlong handlePtr) {
    sphere_mb_destroy(reinterpret_cast<SphereMultiBandHandle*>(handlePtr));
}

JNIEXPORT jint JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativePatchNadir(
    JNIEnv* env, jobject,
    jintArray pixelsArr, jbyteArray coveredArr, jint width, jint height,
    jdoubleArray outDegArr) {
    jint* pixels = env->GetIntArrayElements(pixelsArr, nullptr);
    jbyte* cov = env->GetByteArrayElements(coveredArr, nullptr);
    jdouble* deg = env->GetDoubleArrayElements(outDegArr, nullptr);

    double patchDeg = 0.0;
    jint patched = sphere_patch_nadir(
        reinterpret_cast<uint32_t*>(pixels),
        reinterpret_cast<uint8_t*>(cov),
        width, height, &patchDeg);
    deg[0] = patchDeg;

    env->ReleaseIntArrayElements(pixelsArr, pixels, 0);
    env->ReleaseByteArrayElements(coveredArr, cov, 0);
    env->ReleaseDoubleArrayElements(outDegArr, deg, 0);
    return patched;
}

JNIEXPORT jint JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeFillMicroHoles(
    JNIEnv* env, jobject,
    jintArray pixelsArr, jbyteArray coveredArr, jint width, jint height) {
    jint* pixels = env->GetIntArrayElements(pixelsArr, nullptr);
    jbyte* cov = env->GetByteArrayElements(coveredArr, nullptr);

    jint filled = sphere_fill_micro_holes(
        reinterpret_cast<uint32_t*>(pixels),
        reinterpret_cast<uint8_t*>(cov),
        width, height);

    env->ReleaseIntArrayElements(pixelsArr, pixels, 0);
    env->ReleaseByteArrayElements(coveredArr, cov, 0);
    return filled;
}

JNIEXPORT jint JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeRansac2PtRotation(
    JNIEnv* env, jobject,
    jint numPairs, jdoubleArray fromArr, jdoubleArray toArr,
    jdouble thresholdDeg, jint minInliers, jint seed,
    jdoubleArray outQuatArr, jbyteArray outInlierMaskArr) {
    jdouble* from = env->GetDoubleArrayElements(fromArr, nullptr);
    jdouble* to = env->GetDoubleArrayElements(toArr, nullptr);
    jdouble* outQ = env->GetDoubleArrayElements(outQuatArr, nullptr);
    jbyte* mask = outInlierMaskArr ? env->GetByteArrayElements(outInlierMaskArr, nullptr) : nullptr;

    jint inliers = sphere_ransac_2pt_rotation(
        numPairs, from, to, thresholdDeg, minInliers, seed, outQ,
        reinterpret_cast<uint8_t*>(mask));

    env->ReleaseDoubleArrayElements(fromArr, from, JNI_ABORT);
    env->ReleaseDoubleArrayElements(toArr, to, JNI_ABORT);
    env->ReleaseDoubleArrayElements(outQuatArr, outQ, 0);
    if (outInlierMaskArr && mask) {
        env->ReleaseByteArrayElements(outInlierMaskArr, mask, 0);
    }
    return inliers;
}

JNIEXPORT void JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeBundleAdjustJoint(
    JNIEnv* env, jobject,
    jint numFrames, jdoubleArray origArr, jdoubleArray initArr,
    jint numObs, jintArray fromIdxArr, jintArray toIdxArr,
    jdoubleArray obsAArr, jdoubleArray obsBArr,
    jboolean optimizeFocal, jboolean applyLeveling,
    jdoubleArray outQuatsArr, jdoubleArray outFocalScaleArr) {
    jdouble* orig = env->GetDoubleArrayElements(origArr, nullptr);
    jdouble* init = env->GetDoubleArrayElements(initArr, nullptr);
    jint* fromIdx = env->GetIntArrayElements(fromIdxArr, nullptr);
    jint* toIdx = env->GetIntArrayElements(toIdxArr, nullptr);
    jdouble* obsA = env->GetDoubleArrayElements(obsAArr, nullptr);
    jdouble* obsB = env->GetDoubleArrayElements(obsBArr, nullptr);
    jdouble* outQ = env->GetDoubleArrayElements(outQuatsArr, nullptr);
    jdouble* outF = env->GetDoubleArrayElements(outFocalScaleArr, nullptr);

    double focalScale = 1.0;
    sphere_bundle_adjust_joint(
        numFrames, orig, init,
        numObs,
        reinterpret_cast<const int32_t*>(fromIdx),
        reinterpret_cast<const int32_t*>(toIdx),
        obsA, obsB,
        optimizeFocal ? 1 : 0,
        applyLeveling ? 1 : 0,
        outQ, &focalScale);
    outF[0] = focalScale;

    env->ReleaseDoubleArrayElements(origArr, orig, JNI_ABORT);
    env->ReleaseDoubleArrayElements(initArr, init, JNI_ABORT);
    env->ReleaseIntArrayElements(fromIdxArr, fromIdx, JNI_ABORT);
    env->ReleaseIntArrayElements(toIdxArr, toIdx, JNI_ABORT);
    env->ReleaseDoubleArrayElements(obsAArr, obsA, JNI_ABORT);
    env->ReleaseDoubleArrayElements(obsBArr, obsB, JNI_ABORT);
    env->ReleaseDoubleArrayElements(outQuatsArr, outQ, 0);
    env->ReleaseDoubleArrayElements(outFocalScaleArr, outF, 0);
}

JNIEXPORT jint JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeExtractFeatures(
    JNIEnv* env, jobject,
    jbyteArray grayArr, jint width, jint height,
    jint maxFeatures, jint gridBuckets,
    jfloatArray outXyArr, jbyteArray outDescArr) {
    jbyte* gray = env->GetByteArrayElements(grayArr, nullptr);
    jfloat* outXy = env->GetFloatArrayElements(outXyArr, nullptr);
    jbyte* outDesc = env->GetByteArrayElements(outDescArr, nullptr);

    jint count = sphere_extract_features(
        reinterpret_cast<const uint8_t*>(gray),
        width, height, maxFeatures, gridBuckets,
        outXy, reinterpret_cast<uint8_t*>(outDesc));

    env->ReleaseByteArrayElements(grayArr, gray, JNI_ABORT);
    env->ReleaseFloatArrayElements(outXyArr, outXy, 0);
    env->ReleaseByteArrayElements(outDescArr, outDesc, 0);
    return count;
}

JNIEXPORT jint JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeMatchDescriptors(
    JNIEnv* env, jobject,
    jint countA, jbyteArray descAArr,
    jint countB, jbyteArray descBArr,
    jfloat ratioTest, jint maxHamming,
    jintArray outIdxAArr, jintArray outIdxBArr) {
    jbyte* dA = env->GetByteArrayElements(descAArr, nullptr);
    jbyte* dB = env->GetByteArrayElements(descBArr, nullptr);
    jint* outA = env->GetIntArrayElements(outIdxAArr, nullptr);
    jint* outB = env->GetIntArrayElements(outIdxBArr, nullptr);

    jint matched = sphere_match_descriptors(
        countA, reinterpret_cast<const uint8_t*>(dA),
        countB, reinterpret_cast<const uint8_t*>(dB),
        ratioTest, maxHamming,
        reinterpret_cast<int32_t*>(outA),
        reinterpret_cast<int32_t*>(outB));

    env->ReleaseByteArrayElements(descAArr, dA, JNI_ABORT);
    env->ReleaseByteArrayElements(descBArr, dB, JNI_ABORT);
    env->ReleaseIntArrayElements(outIdxAArr, outA, 0);
    env->ReleaseIntArrayElements(outIdxBArr, outB, 0);
    return matched;
}

JNIEXPORT jint JNICALL
Java_com_example_sphere_1360_SphereNativeCore_nativeEstimateSeamFlow(
    JNIEnv* env, jobject,
    jbyteArray priArr, jbyteArray secArr, jbyteArray bandArr,
    jint width, jint height, jfloat maxFlowPx,
    jfloatArray outDxArr, jfloatArray outDyArr, jfloatArray outMeanMagArr) {
    jbyte* pri = env->GetByteArrayElements(priArr, nullptr);
    jbyte* sec = env->GetByteArrayElements(secArr, nullptr);
    jbyte* band = env->GetByteArrayElements(bandArr, nullptr);
    jfloat* dx = env->GetFloatArrayElements(outDxArr, nullptr);
    jfloat* dy = env->GetFloatArrayElements(outDyArr, nullptr);
    jfloat* meanMag = env->GetFloatArrayElements(outMeanMagArr, nullptr);

    float m = 0.0f;
    jint active = sphere_estimate_seam_flow(
        reinterpret_cast<const uint8_t*>(pri),
        reinterpret_cast<const uint8_t*>(sec),
        reinterpret_cast<const uint8_t*>(band),
        width, height, maxFlowPx, dx, dy, &m);
    meanMag[0] = m;

    env->ReleaseByteArrayElements(priArr, pri, JNI_ABORT);
    env->ReleaseByteArrayElements(secArr, sec, JNI_ABORT);
    env->ReleaseByteArrayElements(bandArr, band, JNI_ABORT);
    env->ReleaseFloatArrayElements(outDxArr, dx, 0);
    env->ReleaseFloatArrayElements(outDyArr, dy, 0);
    env->ReleaseFloatArrayElements(outMeanMagArr, meanMag, 0);
    return active;
}

}  // extern "C"
