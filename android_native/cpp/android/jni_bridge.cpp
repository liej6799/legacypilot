#include <android/asset_manager_jni.h>
#include <android/native_window_jni.h>
#include <jni.h>

#include <memory>
#include <string>

#include "pipeline.hpp"

// Ultra-thin one-time lifecycle JNI bridge.
// ZERO per-frame JNI calls: Java only requests CAMERA permission once and hands over Surface + AssetManager.

extern "C" {

JNIEXPORT jlong JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeCreate(
    JNIEnv* env, jobject /*thiz*/, jobject j_asset_mgr, jstring j_cache_dir) {
  AAssetManager* asset_mgr = AAssetManager_fromJava(env, j_asset_mgr);
  std::string cache_dir;
  if (j_cache_dir) {
    const char* chars = env->GetStringUTFChars(j_cache_dir, nullptr);
    if (chars) {
      cache_dir = chars;
      env->ReleaseStringUTFChars(j_cache_dir, chars);
    }
  }
  auto* pipe = new lp::NativePipeline(asset_mgr, std::move(cache_dir));
  return reinterpret_cast<jlong>(pipe);
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeOnSurfaceReady(
    JNIEnv* env, jobject /*thiz*/, jlong handle, jobject j_surface, jint width, jint height) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (!pipe || !j_surface) return;
  ANativeWindow* win = ANativeWindow_fromSurface(env, j_surface);
  if (win) {
    pipe->on_surface_ready(win, static_cast<int>(width), static_cast<int>(height));
    ANativeWindow_release(win);  // pipeline holds its own reference
  }
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeOnSurfaceChanged(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle, jint width, jint height) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (pipe) {
    pipe->on_surface_changed(static_cast<int>(width), static_cast<int>(height));
  }
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeOnSurfaceDestroyed(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (pipe) {
    pipe->on_surface_destroyed();
  }
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeOnTouch(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle, jint action, jfloat x, jfloat y) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (pipe) {
    pipe->on_touch(static_cast<int>(action), static_cast<float>(x), static_cast<float>(y));
  }
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeOnPandaUsbAttached(
    JNIEnv* env, jobject /*thiz*/, jlong handle, jint fd, jstring j_serial, jint vid, jint pid) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (!pipe) return;
  std::string serial;
  if (j_serial) {
    const char* chars = env->GetStringUTFChars(j_serial, nullptr);
    if (chars) {
      serial = chars;
      env->ReleaseStringUTFChars(j_serial, chars);
    }
  }
  pipe->on_panda_usb_attached(static_cast<int>(fd), std::move(serial),
                              static_cast<uint16_t>(vid), static_cast<uint16_t>(pid));
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeOnPandaUsbDetached(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (pipe) {
    pipe->on_panda_usb_detached();
  }
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeOnGpsLocation(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle,
    jdouble lat, jdouble lon, jdouble alt,
    jdouble vn, jdouble ve, jdouble vd,
    jdouble bearing_deg, jdouble acc, jdouble v_acc,
    jdouble spd_acc, jdouble brg_acc, jint flags, jlong unix_ts_ms) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (pipe) {
    pipe->on_gps_location(lat, lon, alt, vn, ve, vd, bearing_deg, acc, v_acc,
                          spd_acc, brg_acc, static_cast<uint32_t>(flags),
                          static_cast<int64_t>(unix_ts_ms));
  }
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeSetDisplayRotation(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle, jint degrees) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  if (pipe) pipe->set_display_rotation(degrees);
}

JNIEXPORT jboolean JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeRoutesUploadAllowed(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle) {
  const auto* pipe = reinterpret_cast<const lp::NativePipeline*>(handle);
  return pipe && pipe->routes_upload_allowed() ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT void JNICALL
Java_com_legacypilot_nativeapp_MainActivity_nativeDestroy(
    JNIEnv* /*env*/, jobject /*thiz*/, jlong handle) {
  auto* pipe = reinterpret_cast<lp::NativePipeline*>(handle);
  delete pipe;
}

}  // extern "C"
