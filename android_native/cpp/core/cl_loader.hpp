#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#if !defined(__ANDROID__) && __has_include(<CL/cl.h>)
#define CL_TARGET_OPENCL_VERSION 300
#define CL_USE_DEPRECATED_OPENCL_1_2_APIS
#include <CL/cl.h>
#else
// Self-contained Khronos OpenCL 1.2/3.0 ABI definitions for Android NDK
// (Android NDK sysroot does not ship CL/cl.h; functions are loaded via dlopen at runtime.)
extern "C" {
typedef int8_t cl_char;
typedef uint8_t cl_uchar;
typedef int16_t cl_short;
typedef uint16_t cl_ushort;
typedef int32_t cl_int;
typedef uint32_t cl_uint;
typedef int64_t cl_long;
typedef uint64_t cl_ulong;
typedef uint32_t cl_bool;
typedef cl_ulong cl_bitfield;
typedef cl_bitfield cl_device_type;
typedef cl_uint cl_platform_info;
typedef cl_uint cl_device_info;
typedef cl_bitfield cl_command_queue_properties;
typedef intptr_t cl_context_properties;
typedef cl_bitfield cl_mem_flags;
typedef cl_uint cl_mem_object_type;
typedef cl_uint cl_mem_info;
typedef cl_uint cl_channel_order;
typedef cl_uint cl_channel_type;
typedef cl_uint cl_program_info;
typedef cl_uint cl_program_build_info;
typedef cl_uint cl_kernel_work_group_info;
typedef cl_ulong cl_queue_properties;
typedef cl_bitfield cl_map_flags;

typedef struct _cl_platform_id* cl_platform_id;
typedef struct _cl_device_id* cl_device_id;
typedef struct _cl_context* cl_context;
typedef struct _cl_command_queue* cl_command_queue;
typedef struct _cl_mem* cl_mem;
typedef struct _cl_program* cl_program;
typedef struct _cl_kernel* cl_kernel;
typedef struct _cl_event* cl_event;

typedef struct _cl_image_format {
  cl_channel_order image_channel_order;
  cl_channel_type image_channel_data_type;
} cl_image_format;

typedef struct _cl_image_desc {
  cl_mem_object_type image_type;
  size_t image_width;
  size_t image_height;
  size_t image_depth;
  size_t image_array_size;
  size_t image_row_pitch;
  size_t image_slice_pitch;
  cl_uint num_mip_levels;
  cl_uint num_samples;
  union {
    cl_mem buffer;
    cl_mem mem_object;
  };
} cl_image_desc;

#define CL_SUCCESS 0
#define CL_FALSE 0
#define CL_TRUE 1

#define CL_DEVICE_TYPE_DEFAULT (1 << 0)
#define CL_DEVICE_TYPE_CPU (1 << 1)
#define CL_DEVICE_TYPE_GPU (1 << 2)
#define CL_DEVICE_TYPE_ALL 0xFFFFFFFF

#define CL_PLATFORM_NAME 0x0902
#define CL_DEVICE_NAME 0x102B
#define CL_DEVICE_VENDOR 0x102C
#define CL_DRIVER_VERSION 0x102D
#define CL_DEVICE_VERSION 0x102F
#define CL_DEVICE_EXTENSIONS 0x1030
#define CL_DEVICE_MAX_WORK_GROUP_SIZE 0x1004
#define CL_DEVICE_MAX_WORK_ITEM_SIZES 0x1005
#define CL_DEVICE_IMAGE_SUPPORT 0x1016

#define CL_QUEUE_PROPERTIES 0x1093
#define CL_MEM_READ_WRITE (1 << 0)
#define CL_MEM_WRITE_ONLY (1 << 1)
#define CL_MEM_READ_ONLY (1 << 2)
#define CL_MEM_USE_HOST_PTR (1 << 3)
#define CL_MEM_ALLOC_HOST_PTR (1 << 4)
#define CL_MEM_COPY_HOST_PTR (1 << 5)

#define CL_MEM_OBJECT_BUFFER 0x10F0
#define CL_MEM_OBJECT_IMAGE2D 0x10F1
#define CL_MEM_OBJECT_IMAGE1D_BUFFER 0x10F6

#define CL_MEM_SIZE 0x1102

#define CL_RGBA 0x10B5
#define CL_HALF_FLOAT 0x10DD
#define CL_FLOAT 0x10DE
#define CL_UNSIGNED_INT8 0x10D7
#define CL_UNORM_INT8 0x10D2

#define CL_PROGRAM_BINARY_SIZES 0x1165
#define CL_PROGRAM_BINARIES 0x1166
#define CL_PROGRAM_BUILD_LOG 0x1183

#define CL_KERNEL_WORK_GROUP_SIZE 0x11B0
#define CL_INVALID_WORK_GROUP_SIZE -54
}
#endif

// ARM zero-copy import extension constants (cl_arm_import_memory & cl_arm_import_memory_android_hardware_buffer)
#ifndef CL_IMPORT_TYPE_ARM
#define CL_IMPORT_TYPE_ARM 0x40B2
#define CL_IMPORT_TYPE_HOST_ARM 0x40B3
#define CL_IMPORT_TYPE_DMA_BUF_ARM 0x40B4
#define CL_IMPORT_TYPE_PROTECTED_ARM 0x40B5
#define CL_IMPORT_TYPE_ANDROID_HARDWARE_BUFFER_ARM 0x41E2
#endif

typedef intptr_t cl_import_properties_arm;
typedef void* CLeglImageKHR;
typedef void* CLeglDisplayKHR;
typedef intptr_t cl_egl_image_properties_khr;

namespace lp {

struct ClApi {
  bool loaded = false;
  void* dl_handle = nullptr;
  std::string loaded_lib_path;

  // Core OpenCL 1.2 / 3.0 function pointers
  cl_int (*clGetPlatformIDs)(cl_uint, cl_platform_id*, cl_uint*) = nullptr;
  cl_int (*clGetPlatformInfo)(cl_platform_id, cl_platform_info, size_t, void*, size_t*) = nullptr;
  cl_int (*clGetDeviceIDs)(cl_platform_id, cl_device_type, cl_uint, cl_device_id*, cl_uint*) = nullptr;
  cl_int (*clGetDeviceInfo)(cl_device_id, cl_device_info, size_t, void*, size_t*) = nullptr;
  cl_context (*clCreateContext)(const cl_context_properties*, cl_uint, const cl_device_id*,
                                void (*)(const char*, const void*, size_t, void*), void*, cl_int*) = nullptr;
  cl_int (*clReleaseContext)(cl_context) = nullptr;
  cl_command_queue (*clCreateCommandQueue)(cl_context, cl_device_id, cl_command_queue_properties, cl_int*) = nullptr;
  cl_command_queue (*clCreateCommandQueueWithProperties)(cl_context, cl_device_id, const cl_queue_properties*, cl_int*) = nullptr;
  cl_int (*clReleaseCommandQueue)(cl_command_queue) = nullptr;
  cl_mem (*clCreateBuffer)(cl_context, cl_mem_flags, size_t, void*, cl_int*) = nullptr;
  cl_mem (*clCreateImage)(cl_context, cl_mem_flags, const cl_image_format*, const cl_image_desc*, void*, cl_int*) = nullptr;
  cl_int (*clGetMemObjectInfo)(cl_mem, cl_mem_info, size_t, void*, size_t*) = nullptr;
  cl_int (*clReleaseMemObject)(cl_mem) = nullptr;
  cl_program (*clCreateProgramWithSource)(cl_context, cl_uint, const char**, const size_t*, cl_int*) = nullptr;
  cl_program (*clCreateProgramWithBinary)(cl_context, cl_uint, const cl_device_id*, const size_t*,
                                          const unsigned char**, cl_int*, cl_int*) = nullptr;
  cl_int (*clBuildProgram)(cl_program, cl_uint, const cl_device_id*, const char*,
                           void (*)(cl_program, void*), void*) = nullptr;
  cl_int (*clGetProgramInfo)(cl_program, cl_program_info, size_t, void*, size_t*) = nullptr;
  cl_int (*clGetProgramBuildInfo)(cl_program, cl_device_id, cl_program_build_info, size_t, void*, size_t*) = nullptr;
  cl_int (*clReleaseProgram)(cl_program) = nullptr;
  cl_kernel (*clCreateKernel)(cl_program, const char*, cl_int*) = nullptr;
  cl_int (*clSetKernelArg)(cl_kernel, cl_uint, size_t, const void*) = nullptr;
  cl_int (*clGetKernelWorkGroupInfo)(cl_kernel, cl_device_id, cl_kernel_work_group_info, size_t, void*, size_t*) = nullptr;
  cl_int (*clReleaseKernel)(cl_kernel) = nullptr;
  cl_int (*clEnqueueNDRangeKernel)(cl_command_queue, cl_kernel, cl_uint, const size_t*, const size_t*,
                                   const size_t*, cl_uint, const cl_event*, cl_event*) = nullptr;
  cl_int (*clEnqueueReadBuffer)(cl_command_queue, cl_mem, cl_bool, size_t, size_t, void*,
                                cl_uint, const cl_event*, cl_event*) = nullptr;
  cl_int (*clEnqueueWriteBuffer)(cl_command_queue, cl_mem, cl_bool, size_t, size_t, const void*,
                                 cl_uint, const cl_event*, cl_event*) = nullptr;
  cl_int (*clEnqueueCopyBuffer)(cl_command_queue, cl_mem, cl_mem, size_t, size_t, size_t,
                                cl_uint, const cl_event*, cl_event*) = nullptr;
  cl_int (*clFlush)(cl_command_queue) = nullptr;
  cl_int (*clFinish)(cl_command_queue) = nullptr;
  void* (*clGetExtensionFunctionAddressForPlatform)(cl_platform_id, const char*) = nullptr;

  // Zero-copy extensions (resolved dynamically per platform)
  cl_mem (*clImportMemoryARM)(cl_context, cl_mem_flags, const cl_import_properties_arm*,
                              void*, size_t, cl_int*) = nullptr;
  cl_mem (*clCreateFromEGLImageKHR)(cl_context, CLeglDisplayKHR, CLeglImageKHR,
                                    cl_mem_flags, const cl_egl_image_properties_khr*, cl_int*) = nullptr;
  cl_int (*clEnqueueAcquireEGLObjectsKHR)(cl_command_queue, cl_uint, const cl_mem*,
                                          cl_uint, const cl_event*, cl_event*) = nullptr;
  cl_int (*clEnqueueReleaseEGLObjectsKHR)(cl_command_queue, cl_uint, const cl_mem*,
                                          cl_uint, const cl_event*, cl_event*) = nullptr;

  bool load(std::string* err_out = nullptr);
  void resolve_extensions(cl_platform_id platform);
};

struct ClDeviceContext {
  ClApi api;
  cl_platform_id platform = nullptr;
  cl_device_id device = nullptr;
  cl_context context = nullptr;
  cl_command_queue queue = nullptr;

  std::string device_name;
  std::string driver_version;
  std::string extensions;
  size_t max_work_group_size = 256;
  bool has_arm_import_ahb = false;
  bool has_khr_egl_image = false;

  bool init(bool prefer_gpu = true, std::string* err_out = nullptr);
  void shutdown();
  ~ClDeviceContext() { shutdown(); }
};

std::string cl_error_string(cl_int err);

}  // namespace lp
