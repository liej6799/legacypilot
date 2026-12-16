#include "cl_loader.hpp"

#include <dlfcn.h>

#include <array>
#include <cstdio>
#include <cstring>
#include <vector>

namespace lp {

namespace {

template <typename Fn>
bool load_sym(void* handle, const char* name, Fn& out, bool required, std::string* err_out) {
  void* sym = dlsym(handle, name);
  if (!sym && required) {
    if (err_out) *err_out = std::string("Missing required OpenCL symbol: ") + name;
    return false;
  }
  out = reinterpret_cast<Fn>(sym);
  return true;
}

}  // namespace

std::string cl_error_string(cl_int err) {
  switch (err) {
    case 0: return "CL_SUCCESS";
    case -1: return "CL_DEVICE_NOT_FOUND";
    case -2: return "CL_DEVICE_NOT_AVAILABLE";
    case -3: return "CL_COMPILER_NOT_AVAILABLE";
    case -4: return "CL_MEM_OBJECT_ALLOCATION_FAILURE";
    case -5: return "CL_OUT_OF_RESOURCES";
    case -6: return "CL_OUT_OF_HOST_MEMORY";
    case -11: return "CL_BUILD_PROGRAM_FAILURE";
    case -30: return "CL_INVALID_VALUE";
    case -34: return "CL_INVALID_CONTEXT";
    case -38: return "CL_INVALID_MEM_OBJECT";
    case -39: return "CL_INVALID_IMAGE_FORMAT_DESCRIPTOR";
    case -40: return "CL_INVALID_IMAGE_SIZE";
    case -42: return "CL_INVALID_BINARY";
    case -46: return "CL_INVALID_KERNEL_NAME";
    case -48: return "CL_INVALID_KERNEL";
    case -49: return "CL_INVALID_ARG_INDEX";
    case -50: return "CL_INVALID_ARG_VALUE";
    case -51: return "CL_INVALID_ARG_SIZE";
    case -54: return "CL_INVALID_WORK_GROUP_SIZE";
    default: return "CL_ERROR(" + std::to_string(err) + ")";
  }
}

bool ClApi::load(std::string* err_out) {
  if (loaded) return true;

#ifdef __ANDROID__
  static constexpr std::array<const char*, 8> kCandidates = {
      "libOpenCL.so",
      "/vendor/lib64/libOpenCL.so",
      "/system/vendor/lib64/libOpenCL.so",
      "/vendor/lib64/egl/libGLES_mali.so",
      "/system/vendor/lib64/egl/libGLES_mali.so",
      "/vendor/lib64/libPVROCL.so",
      "/system/lib64/libOpenCL.so",
      "libOpenCL.so.1",
  };
#else
  static constexpr std::array<const char*, 4> kCandidates = {
      "libOpenCL.so.1",
      "libOpenCL.so",
      "/usr/lib/x86_64-linux-gnu/libOpenCL.so.1",
      "/usr/lib/aarch64-linux-gnu/libOpenCL.so.1",
  };
#endif

  for (const char* path : kCandidates) {
    void* h = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (h) {
      if (dlsym(h, "clGetPlatformIDs") != nullptr) {
        dl_handle = h;
        loaded_lib_path = path;
        break;
      }
      dlclose(h);
    }
  }

  if (!dl_handle) {
    if (err_out) *err_out = "Failed to dlopen any OpenCL library (libOpenCL.so / libGLES_mali.so)";
    return false;
  }

  bool ok = true;
  ok &= load_sym(dl_handle, "clGetPlatformIDs", clGetPlatformIDs, true, err_out);
  ok &= load_sym(dl_handle, "clGetPlatformInfo", clGetPlatformInfo, true, err_out);
  ok &= load_sym(dl_handle, "clGetDeviceIDs", clGetDeviceIDs, true, err_out);
  ok &= load_sym(dl_handle, "clGetDeviceInfo", clGetDeviceInfo, true, err_out);
  ok &= load_sym(dl_handle, "clCreateContext", clCreateContext, true, err_out);
  ok &= load_sym(dl_handle, "clReleaseContext", clReleaseContext, true, err_out);
  ok &= load_sym(dl_handle, "clCreateCommandQueue", clCreateCommandQueue, false, err_out);
  ok &= load_sym(dl_handle, "clCreateCommandQueueWithProperties", clCreateCommandQueueWithProperties, false, err_out);
  ok &= load_sym(dl_handle, "clReleaseCommandQueue", clReleaseCommandQueue, true, err_out);
  ok &= load_sym(dl_handle, "clCreateBuffer", clCreateBuffer, true, err_out);
  ok &= load_sym(dl_handle, "clCreateImage", clCreateImage, true, err_out);
  ok &= load_sym(dl_handle, "clGetMemObjectInfo", clGetMemObjectInfo, true, err_out);
  ok &= load_sym(dl_handle, "clReleaseMemObject", clReleaseMemObject, true, err_out);
  ok &= load_sym(dl_handle, "clCreateProgramWithSource", clCreateProgramWithSource, true, err_out);
  ok &= load_sym(dl_handle, "clCreateProgramWithBinary", clCreateProgramWithBinary, true, err_out);
  ok &= load_sym(dl_handle, "clBuildProgram", clBuildProgram, true, err_out);
  ok &= load_sym(dl_handle, "clGetProgramInfo", clGetProgramInfo, true, err_out);
  ok &= load_sym(dl_handle, "clGetProgramBuildInfo", clGetProgramBuildInfo, true, err_out);
  ok &= load_sym(dl_handle, "clReleaseProgram", clReleaseProgram, true, err_out);
  ok &= load_sym(dl_handle, "clCreateKernel", clCreateKernel, true, err_out);
  ok &= load_sym(dl_handle, "clSetKernelArg", clSetKernelArg, true, err_out);
  ok &= load_sym(dl_handle, "clGetKernelWorkGroupInfo", clGetKernelWorkGroupInfo, true, err_out);
  ok &= load_sym(dl_handle, "clReleaseKernel", clReleaseKernel, true, err_out);
  ok &= load_sym(dl_handle, "clEnqueueNDRangeKernel", clEnqueueNDRangeKernel, true, err_out);
  ok &= load_sym(dl_handle, "clEnqueueReadBuffer", clEnqueueReadBuffer, true, err_out);
  ok &= load_sym(dl_handle, "clEnqueueWriteBuffer", clEnqueueWriteBuffer, true, err_out);
  ok &= load_sym(dl_handle, "clEnqueueCopyBuffer", clEnqueueCopyBuffer, true, err_out);
  ok &= load_sym(dl_handle, "clFlush", clFlush, true, err_out);
  ok &= load_sym(dl_handle, "clFinish", clFinish, true, err_out);
  ok &= load_sym(dl_handle, "clGetExtensionFunctionAddressForPlatform", clGetExtensionFunctionAddressForPlatform, false, err_out);

  if (!clCreateCommandQueue && !clCreateCommandQueueWithProperties) {
    if (err_out) *err_out = "Neither clCreateCommandQueue nor clCreateCommandQueueWithProperties available";
    return false;
  }

  loaded = ok;
  return ok;
}

void ClApi::resolve_extensions(cl_platform_id platform) {
  auto get_ext = [&](const char* name) -> void* {
    void* fn = nullptr;
    if (clGetExtensionFunctionAddressForPlatform && platform) {
      fn = clGetExtensionFunctionAddressForPlatform(platform, name);
    }
    if (!fn && dl_handle) {
      fn = dlsym(dl_handle, name);
    }
    return fn;
  };

  clImportMemoryARM = reinterpret_cast<decltype(clImportMemoryARM)>(get_ext("clImportMemoryARM"));
  clCreateFromEGLImageKHR = reinterpret_cast<decltype(clCreateFromEGLImageKHR)>(get_ext("clCreateFromEGLImageKHR"));
  clEnqueueAcquireEGLObjectsKHR = reinterpret_cast<decltype(clEnqueueAcquireEGLObjectsKHR)>(get_ext("clEnqueueAcquireEGLObjectsKHR"));
  clEnqueueReleaseEGLObjectsKHR = reinterpret_cast<decltype(clEnqueueReleaseEGLObjectsKHR)>(get_ext("clEnqueueReleaseEGLObjectsKHR"));
}

bool ClDeviceContext::init(bool prefer_gpu, std::string* err_out) {
  if (!api.load(err_out)) return false;

  cl_uint num_platforms = 0;
  cl_int err = api.clGetPlatformIDs(0, nullptr, &num_platforms);
  if (err != CL_SUCCESS || num_platforms == 0) {
    if (err_out) *err_out = "No OpenCL platforms found: " + cl_error_string(err);
    return false;
  }

  std::vector<cl_platform_id> platforms(num_platforms);
  api.clGetPlatformIDs(num_platforms, platforms.data(), nullptr);

  auto find_device = [&](cl_device_type dtype) -> bool {
    for (cl_platform_id p : platforms) {
      cl_uint ndev = 0;
      if (api.clGetDeviceIDs(p, dtype, 0, nullptr, &ndev) == CL_SUCCESS && ndev > 0) {
        std::vector<cl_device_id> devs(ndev);
        if (api.clGetDeviceIDs(p, dtype, ndev, devs.data(), nullptr) == CL_SUCCESS) {
          platform = p;
          device = devs[0];
          return true;
        }
      }
    }
    return false;
  };

  bool found = false;
  if (prefer_gpu) found = find_device(CL_DEVICE_TYPE_GPU);
  if (!found) found = find_device(CL_DEVICE_TYPE_DEFAULT);
  if (!found) found = find_device(CL_DEVICE_TYPE_ALL);
  if (!found) {
    if (err_out) *err_out = "No OpenCL devices found";
    return false;
  }

  auto get_str_info = [&](cl_device_info param) -> std::string {
    size_t sz = 0;
    api.clGetDeviceInfo(device, param, 0, nullptr, &sz);
    if (sz == 0) return {};
    std::string s(sz, '\0');
    api.clGetDeviceInfo(device, param, sz, s.data(), nullptr);
    while (!s.empty() && s.back() == '\0') s.pop_back();
    return s;
  };

  device_name = get_str_info(CL_DEVICE_NAME);
  driver_version = get_str_info(CL_DRIVER_VERSION);
  extensions = get_str_info(CL_DEVICE_EXTENSIONS);
  api.clGetDeviceInfo(device, CL_DEVICE_MAX_WORK_GROUP_SIZE, sizeof(max_work_group_size), &max_work_group_size, nullptr);

  api.resolve_extensions(platform);
  has_arm_import_ahb = (api.clImportMemoryARM != nullptr) &&
                       (extensions.find("cl_arm_import_memory_android_hardware_buffer") != std::string::npos ||
                        extensions.find("cl_arm_import_memory") != std::string::npos);
  has_khr_egl_image = (api.clCreateFromEGLImageKHR != nullptr) &&
                      (extensions.find("cl_khr_egl_image") != std::string::npos);

  context = api.clCreateContext(nullptr, 1, &device, nullptr, nullptr, &err);
  if (err != CL_SUCCESS || !context) {
    if (err_out) *err_out = "clCreateContext failed: " + cl_error_string(err);
    return false;
  }

  if (api.clCreateCommandQueueWithProperties) {
    const cl_queue_properties props[] = {CL_QUEUE_PROPERTIES, 0, 0};
    queue = api.clCreateCommandQueueWithProperties(context, device, props, &err);
  }
  if (!queue && api.clCreateCommandQueue) {
    queue = api.clCreateCommandQueue(context, device, 0, &err);
  }
  if (err != CL_SUCCESS || !queue) {
    if (err_out) *err_out = "clCreateCommandQueue failed: " + cl_error_string(err);
    return false;
  }

  return true;
}

void ClDeviceContext::shutdown() {
  if (queue && api.clReleaseCommandQueue) {
    api.clReleaseCommandQueue(queue);
    queue = nullptr;
  }
  if (context && api.clReleaseContext) {
    api.clReleaseContext(context);
    context = nullptr;
  }
}

}  // namespace lp
