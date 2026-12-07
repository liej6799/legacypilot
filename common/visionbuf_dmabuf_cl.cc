#include "cereal/visionipc/visionbuf.h"

#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <linux/ioctl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/types.h>
#include <unistd.h>

namespace {

struct mtk_dma_heap_alloc {
  uint64_t len;
  uint32_t fd;
  uint32_t fd_flags;
  uint64_t heap_flags;
};
#define MTK_DMA_HEAP_IOCTL_ALLOC _IOWR('H', 0x0, struct mtk_dma_heap_alloc)

struct mtk_dma_buf_sync {
  uint64_t flags;
};
#define MTK_DMA_BUF_SYNC_READ  (1ULL << 0)
#define MTK_DMA_BUF_SYNC_WRITE (2ULL << 0)
#define MTK_DMA_BUF_SYNC_START (0ULL << 2)
#define MTK_DMA_BUF_SYNC_END   (1ULL << 2)
#define MTK_DMA_BUF_IOCTL_SYNC _IOW('b', 0, struct mtk_dma_buf_sync)

using cl_import_properties_arm = intptr_t;
using clImportMemoryARM_fn = cl_mem (*)(cl_context, cl_mem_flags, const cl_import_properties_arm *, void *, size_t, cl_int *);
constexpr intptr_t kClImportTypeArm       = 0x40B2;
constexpr intptr_t kClImportTypeDmaBufArm = 0x40B4;

int dma_heap_fd() {
  static int hfd = -2;
  if (hfd == -2) {
    hfd = open("/dev/dma_heap/mtk_mm", O_RDWR | O_CLOEXEC);
    if (hfd < 0) hfd = open("/dev/dma_heap/system", O_RDWR | O_CLOEXEC);
  }
  return hfd;
}

bool is_dmabuf_fd(int fd) {
  if (fd < 0) return false;
  struct mtk_dma_buf_sync s = {};
  s.flags = MTK_DMA_BUF_SYNC_START | MTK_DMA_BUF_SYNC_READ;
  if (ioctl(fd, MTK_DMA_BUF_IOCTL_SYNC, &s) != 0) return false;
  s.flags = MTK_DMA_BUF_SYNC_END | MTK_DMA_BUF_SYNC_READ;
  ioctl(fd, MTK_DMA_BUF_IOCTL_SYNC, &s);
  return true;
}

clImportMemoryARM_fn resolve_cl_import_arm(cl_device_id device_id) {
  cl_platform_id plat = nullptr;
  if (clGetDeviceInfo(device_id, CL_DEVICE_PLATFORM, sizeof(plat), &plat, nullptr) != CL_SUCCESS || !plat) {
    return nullptr;
  }
  return reinterpret_cast<clImportMemoryARM_fn>(
      clGetExtensionFunctionAddressForPlatform(plat, "clImportMemoryARM"));
}

std::atomic<int> offset{0};
std::atomic<bool> logged_zerocopy{false};

void *malloc_with_fd(size_t len, int *fd, bool *is_dmabuf) {
  int hfd = dma_heap_fd();
  if (hfd >= 0) {
    struct mtk_dma_heap_alloc alloc = {};
    alloc.len = len;
    alloc.fd_flags = O_RDWR | O_CLOEXEC;
    if (ioctl(hfd, MTK_DMA_HEAP_IOCTL_ALLOC, &alloc) == 0) {
      *fd = static_cast<int>(alloc.fd);
      void *addr = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, *fd, 0);
      if (addr != MAP_FAILED) {
        *is_dmabuf = true;
        return addr;
      }
      close(*fd);
    }
  }

  *is_dmabuf = false;
  char full_path[0x100];
  snprintf(full_path, sizeof(full_path) - 1, "/dev/shm/visionbuf_%d_%d", getpid(), offset++);

  *fd = open(full_path, O_RDWR | O_CREAT, 0664);
  assert(*fd >= 0);
  unlink(full_path);

  int ret = ftruncate(*fd, len);
  assert(ret == 0);
  void *addr = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, *fd, 0);
  assert(addr != MAP_FAILED);
  return addr;
}

}  // namespace

void VisionBuf::allocate(size_t length) {
  this->len = length;
  this->mmap_len = (this->len + sizeof(uint64_t) + 4095ULL) & ~4095ULL;
  bool is_dmabuf = false;
  this->addr = malloc_with_fd(this->mmap_len, &this->fd, &is_dmabuf);
  this->handle = is_dmabuf ? 1 : 0;
  this->frame_id = (uint64_t *)((uint8_t *)this->addr + this->len);
}

void VisionBuf::import() {
  assert(this->fd >= 0);
  this->addr = mmap(NULL, this->mmap_len, PROT_READ | PROT_WRITE, MAP_SHARED, this->fd, 0);
  assert(this->addr != MAP_FAILED);
  this->handle = is_dmabuf_fd(this->fd) ? 1 : 0;
  this->frame_id = (uint64_t *)((uint8_t *)this->addr + this->len);
}

void VisionBuf::init_cl(cl_device_id device_id, cl_context ctx) {
  int err = 0;
  this->copy_q = clCreateCommandQueue(ctx, device_id, 0, &err);
  assert(err == 0);

  if (this->handle >= 1 && this->fd >= 0) {
    auto clImportMemoryARM = resolve_cl_import_arm(device_id);
    if (clImportMemoryARM) {
      const cl_import_properties_arm props[3] = {kClImportTypeArm, kClImportTypeDmaBufArm, 0};
      int dmabuf_fd = this->fd;
      cl_mem mem = clImportMemoryARM(ctx, CL_MEM_READ_WRITE, props, &dmabuf_fd, this->mmap_len, &err);
      if (mem && err == CL_SUCCESS) {
        this->buf_cl = mem;
        this->handle = 2;  // Zero-copy DMA-BUF imported directly into OpenCL
        if (!logged_zerocopy.exchange(true)) {
          fprintf(stderr, "VisionBuf: zero-copy DMA-BUF -> OpenCL import enabled (clImportMemoryARM, size=%zu)\n",
                  this->mmap_len);
        }
        return;
      }
    }
  }

  this->buf_cl = clCreateBuffer(ctx, CL_MEM_READ_WRITE | CL_MEM_USE_HOST_PTR, this->len, this->addr, &err);
  assert(err == 0);
}

int VisionBuf::sync(int dir) {
  if (this->handle >= 1 && this->fd >= 0) {
    struct mtk_dma_buf_sync s = {};
    if (dir == VISIONBUF_SYNC_FROM_DEVICE) {
      s.flags = MTK_DMA_BUF_SYNC_START | MTK_DMA_BUF_SYNC_READ;
      ioctl(this->fd, MTK_DMA_BUF_IOCTL_SYNC, &s);
      s.flags = MTK_DMA_BUF_SYNC_END | MTK_DMA_BUF_SYNC_READ;
      ioctl(this->fd, MTK_DMA_BUF_IOCTL_SYNC, &s);
    } else {
      s.flags = MTK_DMA_BUF_SYNC_START | MTK_DMA_BUF_SYNC_WRITE;
      ioctl(this->fd, MTK_DMA_BUF_IOCTL_SYNC, &s);
      s.flags = MTK_DMA_BUF_SYNC_END | MTK_DMA_BUF_SYNC_WRITE;
      ioctl(this->fd, MTK_DMA_BUF_IOCTL_SYNC, &s);
    }
    return 0;
  }

  int err = 0;
  if (!this->buf_cl) return 0;

  if (dir == VISIONBUF_SYNC_FROM_DEVICE) {
    err = clEnqueueReadBuffer(this->copy_q, this->buf_cl, CL_FALSE, 0, this->len, this->addr, 0, NULL, NULL);
  } else {
    err = clEnqueueWriteBuffer(this->copy_q, this->buf_cl, CL_FALSE, 0, this->len, this->addr, 0, NULL, NULL);
  }

  if (err == 0) {
    err = clFinish(this->copy_q);
  }
  return err;
}

int VisionBuf::free() {
  int err = 0;
  if (this->buf_cl) {
    err = clReleaseMemObject(this->buf_cl);
    if (err != 0) return err;
    this->buf_cl = nullptr;
  }
  if (this->copy_q) {
    err = clReleaseCommandQueue(this->copy_q);
    if (err != 0) return err;
    this->copy_q = nullptr;
  }

  err = munmap(this->addr, this->mmap_len);
  if (err != 0) return err;

  err = close(this->fd);
  return err;
}
