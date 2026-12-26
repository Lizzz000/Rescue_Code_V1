#include "field/cuda/evidence.hpp"

#include <cuda_runtime.h>

#include "field/cuda/kernels.cuh"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace vision_field::detail {
namespace {

void check(cudaError_t status, const char * operation)
{
  if (status != cudaSuccess) {
    throw CudaEvidenceError(std::string(operation) + ": " + cudaGetErrorString(status));
  }
}

class CudaEvidence
{
public:
  CudaEvidence()
  {
    int device = 0, integrated = 0;
    check(cudaGetDevice(&device), "get field CUDA device");
    check(cudaDeviceGetAttribute(&integrated, cudaDevAttrIntegrated, device),
      "check field CUDA device memory");
    mapped_ = integrated != 0;
    check(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "create field CUDA stream");
  }

  ~CudaEvidence()
  {
    cudaStreamSynchronize(stream_);
    cudaStreamDestroy(stream_);
    cudaFree(device_);
    if (host_) {cudaFreeHost(host_);}
  }

  void segment(const cv::Mat & lab, const FieldConfig & config, cv::Mat & purple, cv::Mat & interior)
  {
    if (lab.empty()) {
      purple.release();
      interior.release();
      return;
    }
    if (lab.dims != 2 || lab.type() != CV_8UC3) {
      throw std::invalid_argument("field CUDA evidence requires a 2D CV_8UC3 Lab image");
    }
    if (config.interior_open_ksize < 1 || config.interior_open_ksize % 2 == 0) {
      throw std::invalid_argument("interior_open_ksize must be positive and odd");
    }
    const int width = lab.cols;
    const int height = lab.rows;
    const size_t area = lab.total();
    if (area > capacity_) {
      check(cudaStreamSynchronize(stream_), "finish field CUDA transfers before resize");
      capacity_ = 0;
      mapped_host_ = nullptr;
      check(cudaFree(std::exchange(device_, nullptr)), "release field CUDA buffers");
      if (host_) {check(cudaFreeHost(std::exchange(host_, nullptr)), "release field transfer buffers");}
      // Orin 的输入和输出共享页锁定内存。独立显卡可把静态内色输出复用为形态学工作掩膜。
      check(cudaMalloc(&device_, (mapped_ ? 2 : 6) * area), "allocate field CUDA buffers");
      unsigned char * host = nullptr;
      check(cudaHostAlloc(&host, 5 * area, mapped_ ? cudaHostAllocMapped : cudaHostAllocDefault),
        "allocate field transfer buffers");
      if (mapped_) {
        unsigned char * mapped = nullptr;
        const auto status = cudaHostGetDevicePointer(&mapped, host, 0);
        if (status != cudaSuccess) {
          cudaFreeHost(host);
          check(status, "map field CUDA transfer buffers");
        }
        mapped_host_ = mapped;
      }
      host_ = host;
      capacity_ = area;
    }
    auto * device_lab = mapped_ ? mapped_host_ : device_ + area;
    auto * device_purple = device_lab + 3 * area;
    auto * device_interior = device_purple + area;
    auto * scratch = device_;
    auto * work = mapped_ ? scratch + area : device_interior;
    auto * host_masks = host_ + 3 * area;
    cv::Mat transfer_lab(lab.size(), CV_8UC3, host_);
    lab.copyTo(transfer_lab);
    if (!mapped_) {
      check(cudaMemcpyAsync(device_lab, host_, 3 * area, cudaMemcpyHostToDevice, stream_),
        "upload field Lab image");
    }

    const dim3 block(32, 8);
    const dim3 grid((width + block.x - 1) / block.x, (height + block.y - 1) / block.y);
    const int radius = config.interior_open_ksize / 2;
    classifyField<<<grid, block, 0, stream_>>>(device_lab, device_purple,
      radius > 0 ? work : device_interior, width, height,
      HueSector::purple(config), HueSector::interior(config));
    if (radius == 1) {
      erodeField<<<grid, block, 0, stream_>>>(work, scratch, width, height, 1, 1);
      dilateField<<<grid, block, 0, stream_>>>(scratch, device_interior, width, height, 1, 1);
    } else if (radius > 1) {
      // 大矩形拆为横、纵两个一维窗口，每像素采样次数随边长增长。
      erodeField<<<grid, block, 0, stream_>>>(work, scratch, width, height, radius, 0);
      erodeField<<<grid, block, 0, stream_>>>(scratch, work, width, height, 0, radius);
      dilateField<<<grid, block, 0, stream_>>>(work, scratch, width, height, radius, 0);
      dilateField<<<grid, block, 0, stream_>>>(scratch, device_interior, width, height, 0, radius);
    }
    check(cudaGetLastError(), "launch field CUDA evidence kernels");
    if (!mapped_) {
      check(cudaMemcpyAsync(host_masks, device_purple, 2 * area, cudaMemcpyDeviceToHost, stream_),
        "download field masks");
    }
    check(cudaStreamSynchronize(stream_), "complete field CUDA evidence");
    cv::Mat(lab.size(), CV_8U, host_masks).copyTo(purple);
    cv::Mat(lab.size(), CV_8U, host_masks + area).copyTo(interior);
  }

private:
  cudaStream_t stream_ = nullptr;
  unsigned char * device_ = nullptr;
  unsigned char * host_ = nullptr;
  unsigned char * mapped_host_ = nullptr;
  size_t capacity_ = 0;
  bool mapped_ = false;
};

}  // namespace

FieldLocator::SegmentEvidence makeCudaEvidence()
{
  return [backend = std::make_shared<CudaEvidence>()](const cv::Mat & lab,
      const FieldConfig & config, cv::Mat & purple, cv::Mat & interior) {
      backend->segment(lab, config, purple, interior);
    };
}

}  // namespace vision_field::detail
