#include "thneed_runner.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>

#include "json_min.hpp"

namespace lp {

namespace {

uint64_t fnv1a64(std::string_view sv, uint64_t seed = 14695981039346656037ULL) noexcept {
  uint64_t h = seed;
  for (unsigned char c : sv) {
    h ^= static_cast<uint64_t>(c);
    h *= 1099511628211ULL;
  }
  return h;
}

uint64_t read_u64_id(const std::string& s) noexcept {
  uint64_t id = 0;
  if (s.size() >= sizeof(uint64_t)) {
    std::memcpy(&id, s.data(), sizeof(uint64_t));
  }
  return id;
}

std::string make_cache_path(const std::string& cache_dir,
                            const ClDeviceContext& cl,
                            const std::string& prg_name,
                            const std::string& src) {
  uint64_t h = fnv1a64(cl.device_name);
  h = fnv1a64(cl.driver_version, h);
  h = fnv1a64(prg_name, h);
  h = fnv1a64(src, h);
  char hex[32];
  std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(h));
  return cache_dir + "/" + prg_name + "_" + hex + ".clbin";
}

cl_program build_or_load_program(ClDeviceContext& cl,
                                 const std::string& prg_name,
                                 const std::string& src,
                                 const std::string& cache_dir,
                                 size_t& cache_hits,
                                 std::string* err_out) {
  auto& api = cl.api;
  cl_int err = CL_SUCCESS;
  std::string cache_path;

  if (!cache_dir.empty()) {
    cache_path = make_cache_path(cache_dir, cl, prg_name, src);
    std::ifstream ifs(cache_path, std::ios::binary | std::ios::ate);
    if (ifs.is_open()) {
      const auto sz = static_cast<size_t>(ifs.tellg());
      if (sz > 0) {
        std::vector<unsigned char> bin(sz);
        ifs.seekg(0);
        ifs.read(reinterpret_cast<char*>(bin.data()), static_cast<std::streamsize>(sz));
        const unsigned char* bin_ptr = bin.data();
        cl_int bin_status = CL_SUCCESS;
        cl_program prg = api.clCreateProgramWithBinary(
            cl.context, 1, &cl.device, &sz, &bin_ptr, &bin_status, &err);
        if (err == CL_SUCCESS && bin_status == CL_SUCCESS && prg != nullptr) {
          if (api.clBuildProgram(prg, 1, &cl.device, "", nullptr, nullptr) == CL_SUCCESS) {
            ++cache_hits;
            return prg;
          }
          api.clReleaseProgram(prg);
        }
      }
    }
  }

  const char* src_ptr = src.c_str();
  const size_t src_len = src.size();
  cl_program prg = api.clCreateProgramWithSource(cl.context, 1, &src_ptr, &src_len, &err);
  if (err != CL_SUCCESS || !prg) {
    if (err_out) *err_out = "clCreateProgramWithSource(" + prg_name + ") failed: " + cl_error_string(err);
    return nullptr;
  }

  err = api.clBuildProgram(prg, 1, &cl.device, "", nullptr, nullptr);
  if (err != CL_SUCCESS) {
    size_t log_sz = 0;
    api.clGetProgramBuildInfo(prg, cl.device, CL_PROGRAM_BUILD_LOG, 0, nullptr, &log_sz);
    std::string log(log_sz, '\0');
    if (log_sz > 0) {
      api.clGetProgramBuildInfo(prg, cl.device, CL_PROGRAM_BUILD_LOG, log_sz, log.data(), nullptr);
    }
    if (err_out) *err_out = "clBuildProgram(" + prg_name + ") failed (" + cl_error_string(err) + "): " + log;
    api.clReleaseProgram(prg);
    return nullptr;
  }

  // Persist compiled binary for instant subsequent launches on Android GPU
  if (!cache_path.empty()) {
    size_t bin_sz = 0;
    if (api.clGetProgramInfo(prg, CL_PROGRAM_BINARY_SIZES, sizeof(bin_sz), &bin_sz, nullptr) == CL_SUCCESS && bin_sz > 0) {
      std::vector<unsigned char> bin(bin_sz);
      unsigned char* ptr = bin.data();
      if (api.clGetProgramInfo(prg, CL_PROGRAM_BINARIES, sizeof(ptr), &ptr, nullptr) == CL_SUCCESS) {
        std::ofstream ofs(cache_path, std::ios::binary | std::ios::trunc);
        if (ofs.is_open()) {
          ofs.write(reinterpret_cast<const char*>(bin.data()), static_cast<std::streamsize>(bin_sz));
        }
      }
    }
  }

  return prg;
}

}  // namespace

bool ThneedRunner::load_from_file(ClDeviceContext& cl,
                                  const std::string& thneed_path,
                                  const std::string& cache_dir,
                                  std::string* err_out) {
  std::ifstream ifs(thneed_path, std::ios::binary | std::ios::ate);
  if (!ifs.is_open()) {
    if (err_out) *err_out = "Cannot open thneed file: " + thneed_path;
    return false;
  }
  const auto sz = static_cast<size_t>(ifs.tellg());
  std::vector<uint8_t> buf(sz);
  ifs.seekg(0);
  ifs.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(sz));
  return load_from_memory(cl, buf, cache_dir, err_out);
}

bool ThneedRunner::load_from_memory(ClDeviceContext& cl,
                                    std::span<const uint8_t> data,
                                    const std::string& cache_dir,
                                    std::string* err_out) {
  destroy();
  cl_ = &cl;
  auto& api = cl.api;

  if (data.size() < sizeof(uint32_t)) {
    if (err_out) *err_out = "Thneed buffer too small";
    return false;
  }

  uint32_t json_len = 0;
  std::memcpy(&json_len, data.data(), sizeof(uint32_t));
  if (sizeof(uint32_t) + json_len > data.size()) {
    if (err_out) *err_out = "Thneed JSON length exceeds buffer size";
    return false;
  }

  std::string json_err;
  const std::string_view json_sv(reinterpret_cast<const char*>(data.data() + sizeof(uint32_t)), json_len);
  const JsonValue jdat = JsonValue::parse(json_sv, json_err);
  if (!json_err.empty() || !jdat.is_object()) {
    if (err_out) *err_out = "Thneed JSON parse failed: " + json_err;
    return false;
  }

  if (!cache_dir.empty()) {
    std::error_code ec;
    std::filesystem::create_directories(cache_dir, ec);
  }

  std::map<uint64_t, cl_mem> real_mem;
  real_mem[0] = nullptr;

  size_t ptr = sizeof(uint32_t) + json_len;
  for (const auto& obj : jdat["objects"].as_array()) {
    const size_t sz = static_cast<size_t>(obj["size"].as_int());
    const bool needs_load = obj["needs_load"].as_bool();
    const std::string& arg_type = obj["arg_type"].as_string();
    const uint64_t obj_id = read_u64_id(obj["id"].as_string());

    cl_int err = CL_SUCCESS;
    cl_mem clbuf = nullptr;

    if (arg_type == "image2d_t" || arg_type == "image1d_t") {
      cl_image_desc desc{};
      desc.image_type = (arg_type == "image2d_t") ? CL_MEM_OBJECT_IMAGE2D : CL_MEM_OBJECT_IMAGE1D_BUFFER;
      desc.image_width = static_cast<size_t>(obj["width"].as_int());
      desc.image_height = static_cast<size_t>(obj["height"].as_int());
      const size_t row_pitch = static_cast<size_t>(obj["row_pitch"].as_int());

      cl_image_format fmt{};
      fmt.image_channel_order = CL_RGBA;
      fmt.image_channel_data_type = obj["float32"].as_bool() ? CL_FLOAT : CL_HALF_FLOAT;

      if (needs_load) {
        if (ptr + sz > data.size()) {
          if (err_out) *err_out = "Thneed weight data truncated for image2d_t";
          destroy();
          return false;
        }
        desc.image_row_pitch = row_pitch;
        clbuf = api.clCreateImage(cl.context, CL_MEM_COPY_HOST_PTR | CL_MEM_READ_WRITE,
                                  &fmt, &desc, const_cast<uint8_t*>(data.data() + ptr), &err);
        ptr += sz;
      } else {
        // OpenCL 3.0 / Mali-G610 requires image_row_pitch == 0 when host_ptr is NULL
        desc.image_row_pitch = 0;
        clbuf = api.clCreateImage(cl.context, CL_MEM_READ_WRITE, &fmt, &desc, nullptr, &err);
      }
      if (err != CL_SUCCESS || !clbuf) {
        if (err_out) {
          *err_out = "clCreateImage(" + std::to_string(desc.image_width) + "x" +
                     std::to_string(desc.image_height) + ") failed: " + cl_error_string(err);
        }
        destroy();
        return false;
      }
    } else {
      if (needs_load) {
        if (ptr + sz > data.size()) {
          if (err_out) *err_out = "Thneed weight data truncated for buffer";
          destroy();
          return false;
        }
        clbuf = api.clCreateBuffer(cl.context, CL_MEM_COPY_HOST_PTR | CL_MEM_READ_WRITE,
                                   sz, const_cast<uint8_t*>(data.data() + ptr), &err);
        ptr += sz;
      } else {
        std::vector<uint8_t> zeros(sz, 0);
        clbuf = api.clCreateBuffer(cl.context, CL_MEM_COPY_HOST_PTR | CL_MEM_READ_WRITE,
                                   sz, zeros.data(), &err);
      }
      if (err != CL_SUCCESS || !clbuf) {
        if (err_out) *err_out = "clCreateBuffer(" + std::to_string(sz) + ") failed: " + cl_error_string(err);
        destroy();
        return false;
      }
    }

    owned_mems_.push_back(clbuf);
    real_mem[obj_id] = clbuf;
  }

  // Compile portable OpenCL C source programs (with disk binary cache)
  std::map<std::string, cl_program> prg_map;
  for (const auto& [name, src_val] : jdat["programs"].as_object()) {
    cl_program prg = build_or_load_program(cl, name, src_val.as_string(), cache_dir, cache_hits_, err_out);
    if (!prg) {
      destroy();
      return false;
    }
    programs_.push_back(prg);
    prg_map[name] = prg;
  }

  // Also support legacy binary-embedded .thneed files compiled directly on the target GPU
  for (const auto& bin_obj : jdat["binaries"].as_array()) {
    const std::string& name = bin_obj["name"].as_string();
    const size_t length = static_cast<size_t>(bin_obj["length"].as_int());
    if (ptr + length > data.size()) {
      if (err_out) *err_out = "Thneed binary truncated for " + name;
      destroy();
      return false;
    }
    if (prg_map.find(name) == prg_map.end()) {
      const unsigned char* bptr = data.data() + ptr;
      cl_int bin_status = CL_SUCCESS;
      cl_int err = CL_SUCCESS;
      cl_program prg = api.clCreateProgramWithBinary(
          cl.context, 1, &cl.device, &length, &bptr, &bin_status, &err);
      if (err != CL_SUCCESS || bin_status != CL_SUCCESS || !prg) {
        if (err_out) *err_out = "clCreateProgramWithBinary(" + name + ") failed: " + cl_error_string(err);
        destroy();
        return false;
      }
      err = api.clBuildProgram(prg, 1, &cl.device, "", nullptr, nullptr);
      if (err != CL_SUCCESS) {
        api.clReleaseProgram(prg);
        if (err_out) *err_out = "clBuildProgram(binary " + name + ") failed: " + cl_error_string(err);
        destroy();
        return false;
      }
      programs_.push_back(prg);
      prg_map[name] = prg;
    }
    ptr += length;
  }

  // Register named inputs
  for (const auto& inp : jdat["inputs"].as_array()) {
    const std::string& name = inp["name"].as_string();
    const size_t sz = static_cast<size_t>(inp["size"].as_int());
    const uint64_t bid = read_u64_id(inp["buffer_id"].as_string());
    auto it = real_mem.find(bid);
    if (it == real_mem.end() || !it->second) {
      if (err_out) *err_out = "Missing cl_mem for input: " + name;
      destroy();
      return false;
    }
    input_map_[name] = it->second;
    input_sizes_[name] = sz;
  }

  // Register output
  for (const auto& outp : jdat["outputs"].as_array()) {
    const uint64_t bid = read_u64_id(outp["buffer_id"].as_string());
    output_size_ = static_cast<size_t>(outp["size"].as_int());
    auto it = real_mem.find(bid);
    if (it != real_mem.end()) {
      output_cl_ = it->second;
    }
  }
  if (!output_cl_) {
    if (err_out) *err_out = "Thneed file has no valid output buffer";
    destroy();
    return false;
  }

  // Create and bind every kernel upfront (zero per-frame allocation or arg binding!)
  for (const auto& kobj : jdat["kernels"].as_array()) {
    QueuedKernel qk{};
    qk.name = kobj["name"].as_string();
    qk.work_dim = static_cast<cl_uint>(kobj["work_dim"].as_int());
    auto pit = prg_map.find(qk.name);
    if (pit == prg_map.end()) {
      if (err_out) *err_out = "Missing OpenCL program for kernel: " + qk.name;
      destroy();
      return false;
    }

    cl_int err = CL_SUCCESS;
    qk.kernel = api.clCreateKernel(pit->second, qk.name.c_str(), &err);
    if (err != CL_SUCCESS || !qk.kernel) {
      if (err_out) *err_out = "clCreateKernel(" + qk.name + ") failed: " + cl_error_string(err);
      destroy();
      return false;
    }

    const auto& gws = kobj["global_work_size"].as_array();
    const auto& lws = kobj["local_work_size"].as_array();
    bool has_local_mem = false;
    bool all_lws_valid = (lws.size() >= qk.work_dim);
    size_t lws_prod = 1;

    for (cl_uint d = 0; d < qk.work_dim && d < 3; ++d) {
      qk.global_work_size[d] = static_cast<size_t>(gws[d].as_int());
      qk.local_work_size[d] = (d < lws.size()) ? static_cast<size_t>(lws[d].as_int()) : 0;
      if (qk.local_work_size[d] == 0 || (qk.global_work_size[d] % qk.local_work_size[d]) != 0) {
        all_lws_valid = false;
      } else {
        lws_prod *= qk.local_work_size[d];
      }
    }

    const auto& args_arr = kobj["args"].as_array();
    const auto& args_sz_arr = kobj["args_size"].as_array();
    const size_t nargs = static_cast<size_t>(kobj["num_args"].as_int());

    for (size_t j = 0; j < nargs; ++j) {
      const std::string& aval = args_arr[j].as_string();
      const size_t asz = static_cast<size_t>(args_sz_arr[j].as_int());
      if (aval.empty()) {
        has_local_mem = true;
        err = api.clSetKernelArg(qk.kernel, static_cast<cl_uint>(j), asz, nullptr);
      } else if (asz == 8) {
        const uint64_t bid = read_u64_id(aval);
        cl_mem mem = real_mem[bid];
        err = api.clSetKernelArg(qk.kernel, static_cast<cl_uint>(j), sizeof(cl_mem), &mem);
      } else {
        err = api.clSetKernelArg(qk.kernel, static_cast<cl_uint>(j), asz, aval.data());
      }
      if (err != CL_SUCCESS) {
        api.clReleaseKernel(qk.kernel);
        if (err_out) *err_out = "clSetKernelArg(" + qk.name + ", " + std::to_string(j) + ") failed: " + cl_error_string(err);
        destroy();
        return false;
      }
    }

    size_t krnl_max_wg = cl.max_work_group_size;
    api.clGetKernelWorkGroupInfo(qk.kernel, cl.device, CL_KERNEL_WORK_GROUP_SIZE,
                                 sizeof(krnl_max_wg), &krnl_max_wg, nullptr);

    // Use local_work_size when valid and within device/kernel limits (or required by local memory)
    qk.use_local_work_size = all_lws_valid && (lws_prod <= krnl_max_wg || has_local_mem);
    kernels_.push_back(std::move(qk));
  }

  api.clFinish(cl.queue);
  return true;
}

void ThneedRunner::destroy() {
  if (!cl_) return;
  auto& api = cl_->api;
  for (auto& qk : kernels_) {
    if (qk.kernel) api.clReleaseKernel(qk.kernel);
  }
  kernels_.clear();
  for (cl_program p : programs_) {
    if (p) api.clReleaseProgram(p);
  }
  programs_.clear();
  for (cl_mem m : owned_mems_) {
    if (m) api.clReleaseMemObject(m);
  }
  owned_mems_.clear();
  input_map_.clear();
  input_sizes_.clear();
  output_cl_ = nullptr;
  output_size_ = 0;
  cache_hits_ = 0;
  cl_ = nullptr;
}

cl_mem ThneedRunner::get_input_clmem(const std::string& name) const noexcept {
  auto it = input_map_.find(name);
  return (it != input_map_.end()) ? it->second : nullptr;
}

size_t ThneedRunner::get_input_size(const std::string& name) const noexcept {
  auto it = input_sizes_.find(name);
  return (it != input_sizes_.end()) ? it->second : 0;
}

bool ThneedRunner::execute(const std::unordered_map<std::string, const float*>& host_inputs,
                           std::span<float> output_host,
                           bool copy_recurrent_on_gpu,
                           size_t recurrent_src_offset_floats,
                           std::string* err_out) {
  auto& api = cl_->api;
  cl_command_queue q = cl_->queue;

  // Non-blocking writes for small scalar inputs (desire, traffic_convention, initial_state)
  // input_imgs is skipped when nullptr because ClPreprocessor already wrote it directly in GPU memory!
  for (const auto& [name, ptr] : host_inputs) {
    if (!ptr) continue;
    auto it = input_map_.find(name);
    if (it == input_map_.end()) continue;
    const size_t sz = input_sizes_[name];
    const cl_int err = api.clEnqueueWriteBuffer(q, it->second, CL_FALSE, 0, sz, ptr, 0, nullptr, nullptr);
    if (err != CL_SUCCESS) {
      if (err_out) *err_out = "clEnqueueWriteBuffer(" + name + ") failed: " + cl_error_string(err);
      return false;
    }
  }

  for (auto& qk : kernels_) {
    const size_t* lws = qk.use_local_work_size ? qk.local_work_size : nullptr;
    cl_int err = api.clEnqueueNDRangeKernel(
        q, qk.kernel, qk.work_dim, nullptr, qk.global_work_size, lws, 0, nullptr, nullptr);
    if (err == CL_INVALID_WORK_GROUP_SIZE && qk.use_local_work_size) {
      qk.use_local_work_size = false;
      err = api.clEnqueueNDRangeKernel(
          q, qk.kernel, qk.work_dim, nullptr, qk.global_work_size, nullptr, 0, nullptr, nullptr);
    }
    if (err != CL_SUCCESS) {
      if (err_out) *err_out = "clEnqueueNDRangeKernel(" + qk.name + ") failed: " + cl_error_string(err);
      return false;
    }
  }

  // Optional zero-copy GPU-to-GPU recurrent state feedback for next frame
  if (copy_recurrent_on_gpu) {
    cl_mem init_state = get_input_clmem("initial_state");
    if (init_state) {
      const size_t state_sz = get_input_size("initial_state");
      api.clEnqueueCopyBuffer(q, output_cl_, init_state,
                              recurrent_src_offset_floats * sizeof(float), 0, state_sz,
                              0, nullptr, nullptr);
    }
  }

  const size_t read_sz = std::min(output_size_, output_host.size_bytes());
  const cl_int err = api.clEnqueueReadBuffer(q, output_cl_, CL_TRUE, 0, read_sz, output_host.data(), 0, nullptr, nullptr);
  if (err != CL_SUCCESS) {
    if (err_out) *err_out = "clEnqueueReadBuffer(output) failed: " + cl_error_string(err);
    return false;
  }

  return true;
}

}  // namespace lp
