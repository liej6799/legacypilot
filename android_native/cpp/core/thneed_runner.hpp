#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#include "cl_loader.hpp"

namespace lp {

class ThneedRunner {
 public:
  ThneedRunner() = default;
  ~ThneedRunner() { destroy(); }

  ThneedRunner(const ThneedRunner&) = delete;
  ThneedRunner& operator=(const ThneedRunner&) = delete;

  bool load_from_file(ClDeviceContext& cl,
                      const std::string& thneed_path,
                      const std::string& cache_dir = {},
                      std::string* err_out = nullptr);

  bool load_from_memory(ClDeviceContext& cl,
                        std::span<const uint8_t> data,
                        const std::string& cache_dir = {},
                        std::string* err_out = nullptr);

  void destroy();

  // Named GPU input cl_mem buffers (for zero-copy writes directly into input_imgs)
  cl_mem get_input_clmem(const std::string& name) const noexcept;
  size_t get_input_size(const std::string& name) const noexcept;
  cl_mem output_clmem() const noexcept { return output_cl_; }
  size_t output_size_bytes() const noexcept { return output_size_; }

  // Enqueues non-blocking writes for any non-null scalar/host inputs (pass nullptr for
  // inputs already written on GPU like input_imgs), dispatches all compiled OpenCL kernels,
  // and reads back the float output buffer.
  bool execute(const std::unordered_map<std::string, const float*>& host_inputs,
               std::span<float> output_host,
               bool copy_recurrent_on_gpu = false,
               size_t recurrent_src_offset_floats = 0,
               std::string* err_out = nullptr);

  size_t kernel_count() const noexcept { return kernels_.size(); }
  size_t program_count() const noexcept { return programs_.size(); }
  size_t cached_program_hits() const noexcept { return cache_hits_; }

 private:
  struct QueuedKernel {
    std::string name;
    cl_kernel kernel = nullptr;
    cl_uint work_dim = 1;
    size_t global_work_size[3] = {1, 1, 1};
    size_t local_work_size[3] = {0, 0, 0};
    bool use_local_work_size = false;
  };

  ClDeviceContext* cl_ = nullptr;
  std::vector<cl_mem> owned_mems_;
  std::vector<cl_program> programs_;
  std::vector<QueuedKernel> kernels_;

  std::unordered_map<std::string, cl_mem> input_map_;
  std::unordered_map<std::string, size_t> input_sizes_;
  cl_mem output_cl_ = nullptr;
  size_t output_size_ = 0;
  size_t cache_hits_ = 0;
};

}  // namespace lp
