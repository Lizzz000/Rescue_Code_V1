# 固定归档展开后的应用层补丁：静态引擎使用 NVMM 输入，GPU 捕获推理图，DLA 直接提交。
# 完整函数匹配及幂等检查拒绝未知上游。
function(_vision_replace_exact variable original revised description)
  set(_text "${${variable}}")
  string(FIND "${_text}" "${original}" _old)
  string(FIND "${_text}" "${revised}" _new)
  if(NOT _old EQUAL -1 AND _new EQUAL -1)
    string(REPLACE "${original}" "${revised}" _text "${_text}")
  elseif(_old EQUAL -1 AND NOT _new EQUAL -1)
    # 已完整应用。
  else()
    message(FATAL_ERROR "Upstream ${description} does not match the pinned stability patch")
  endif()
  set(${variable} "${_text}" PARENT_SCOPE)
endfunction()

# CMakeLists 每次校验归档，但只在首次配置时展开整个源码树。
# 单独读取这三份原始头，避免将旧构建目录里的补丁产物再当成上游输入。
get_filename_component(_package_name "${_upstream}" NAME)
set(_headers "${_package_name}/include/yolos")
file(ARCHIVE_EXTRACT INPUT "${_archive}" DESTINATION "${_vendor}/patch-input"
  PATTERNS "${_headers}/core/trt_session_base.hpp" "${_headers}/core/trt_utils.hpp"
           "${_headers}/tasks/segmentation.hpp")
set(_original_headers "${_vendor}/patch-input/${_headers}")

set(_session_header "${_upstream}/include/yolos/core/trt_session_base.hpp")
file(READ "${_original_headers}/core/trt_session_base.hpp" _session_text)
# H13：推理前处理只走 NVMM 融合核（yolo/nvmm_preprocess.cu）。删除上游 cv::Mat 入口 inferGpu
# （pinned memcpy + H2D + BGR letterbox kernel）及只为它服务的 pinned/device 暂存缓冲。
set(_removed_infer_gpu [=[
    // ====================================================================
    // GPU-accelerated full pipeline: cv::Mat → detect
    // ====================================================================

    /// @brief Upload raw BGR image to GPU, run CUDA letterbox kernel that
    ///        writes directly into TRT input buffer, then run inference
    ///        and copy outputs to host. Entire preprocess is on GPU.
    ///
    /// @param image  Input BGR cv::Mat (any size)
    void inferGpu(const cv::Mat& image) {
        const int srcH = image.rows;
        const int srcW = image.cols;
        const size_t srcBytes = static_cast<size_t>(srcH) * srcW * 3;

        // Ensure staging buffers are big enough
        ensureSrcCapacity(srcBytes);

        // 1. Copy raw BGR pixels host→device via pinned staging (truly async)
        std::memcpy(pinnedSrc_.data(), image.data, srcBytes);
        CUDA_CHECK(cudaMemcpyAsync(
            deviceSrc_.data(), pinnedSrc_.data(), srcBytes,
            cudaMemcpyHostToDevice, stream_.get()));

        // 2. CUDA letterbox+BGR→RGB+normalize → directly into TRT input buffer
        float* trtInput = static_cast<float*>(inputTensors_[0].deviceBuf.data());
        cuda::letterboxPreprocess(
            static_cast<const uint8_t*>(deviceSrc_.data()),
            srcW, srcH,
            trtInput,
            inputShape_.width, inputShape_.height,
            stream_.get());

        // 3. Inference (CUDA graph if available, else enqueueV3)
        if (graphCaptured_ && graphExec_) {
            CUDA_CHECK(cudaGraphLaunch(graphExec_, stream_.get()));
        } else {
            context_->enqueueV3(stream_.get());
        }

        // 4. D2H copy of outputs
        for (auto& out : outputTensors_) {
            CUDA_CHECK(cudaMemcpyAsync(
                out.hostBuf.data(), out.deviceBuf.data(), out.bytes,
                cudaMemcpyDeviceToHost, stream_.get()));
        }

        // 5. Single sync point
        stream_.synchronize();

        // 6. Cache scale/pad for postprocessing (computed on host, negligible)
        computeScalePad(srcW, srcH);
    }
]=])
_vision_replace_exact(_session_text "${_removed_infer_gpu}" "    // vision: cv::Mat inferGpu removed\n" "inferGpu")
set(_removed_staging [=[
    // ── GPU Preprocessing Buffers ───────────────────────────────────────

    void allocGpuPreprocessBuffers() {
        // Pre-allocate for a common input size (1080p = 1920x1080x3 ≈ 6MB)
        constexpr size_t INITIAL_CAPACITY = 1920 * 1080 * 3;
        maxSrcBytes_ = INITIAL_CAPACITY;
        pinnedSrc_ = trt::PinnedBuffer(maxSrcBytes_);
        deviceSrc_ = trt::DeviceBuffer(maxSrcBytes_);
    }

    void ensureSrcCapacity(size_t bytes) {
        if (bytes > maxSrcBytes_) {
            maxSrcBytes_ = bytes + bytes / 4; // 25% headroom
            pinnedSrc_ = trt::PinnedBuffer(maxSrcBytes_);
            deviceSrc_ = trt::DeviceBuffer(maxSrcBytes_);
        }
    }
]=])
_vision_replace_exact(_session_text "${_removed_staging}" "    // vision: host staging buffers removed\n" "GPU preprocess buffers")
set(_removed_members [=[
    // ── GPU Preprocessing Staging ───────────────────────────────────────
    trt::PinnedBuffer pinnedSrc_;     // pinned host buffer for raw BGR image
    trt::DeviceBuffer deviceSrc_;     // device buffer for raw BGR image
    size_t maxSrcBytes_{0};           // current allocation capacity
]=])
_vision_replace_exact(_session_text "${_removed_members}" "    // vision: staging members removed\n" "staging members")
_vision_replace_exact(_session_text "        allocGpuPreprocessBuffers();\n" "        // vision: no host staging\n" "staging allocation")
set(_original [=[
    void infer(const float* blob, size_t count) {
        // Copy from pinned input host buffer for speed
        TensorInfo& inp = inputTensors_[0];
        const size_t bytes = count * sizeof(float);
        assert(bytes <= inp.bytes);

        // Copy blob into pinned buffer first, then async H2D
        std::memcpy(inp.hostBuf.data(), blob, bytes);
        CUDA_CHECK(cudaMemcpyAsync(
            inp.deviceBuf.data(), inp.hostBuf.data(), bytes,
            cudaMemcpyHostToDevice, stream_.get()));

        if (graphCaptured_ && graphExec_) {
            CUDA_CHECK(cudaGraphLaunch(graphExec_, stream_.get()));
        } else {
            context_->enqueueV3(stream_.get());
        }

        for (auto& out : outputTensors_) {
            CUDA_CHECK(cudaMemcpyAsync(
                out.hostBuf.data(), out.deviceBuf.data(), out.bytes,
                cudaMemcpyDeviceToHost, stream_.get()));
        }
        stream_.synchronize();
    }
]=])
_vision_replace_exact(_session_text "${_original}" "    // vision: no CPU blob input\n" "inferCpuBlob")
_vision_replace_exact(_session_text "    // Legacy CPU-blob path (kept for classification & fallback)\n"
  "    // vision: NVMM only\n" "CPU blob path")
_vision_replace_exact(_session_text "        warmUp(warmupRuns);\n        captureInferenceGraph();\n"
  "        warmUp(warmupRuns);\n        if (dlaCore < 0) {\n            captureInferenceGraph();\n            graphCaptured_ = true;\n        }\n"
  "GPU graph capture only")

# 实际推理使用独立的 runtime，和预验收使用相同的核心范围检查。
set(_dla_init [=[
        if (dlaCore >= 0) {
            if (runtime_->getNbDLACores() > 0) {
                runtime_->setDLACore(dlaCore);
                std::cout << "[INFO] Using DLA core " << dlaCore << std::endl;
            } else {
                std::cout << "[WARN] DLA not available, using GPU." << std::endl;
            }
        }
]=])
set(_strict_device [=[
        if (dlaCore != -1) {
            std::string error;
            if (!::validateDlaCore(dlaCore, runtime_->getNbDLACores(), error)) {
                throw ::vision::BackendError(error);
            }
            runtime_->setDLACore(dlaCore);
        }
]=])
_vision_replace_exact(_session_text "${_dla_init}" "${_strict_device}" "explicit DLA device")

# 捕获绑定固定的缓冲区和形状，不猜测输入的 profile 或输出缓冲大小。
set(_dynamic_shape [=[
            bool hasDynamic = false;
            for (int d = 0; d < dims.nbDims; ++d) {
                ti.shape[d] = dims.d[d];
                if (dims.d[d] == -1) hasDynamic = true;
            }

            if (ti.isInput && hasDynamic) {
                nvinfer1::Dims optDims = dims;
                for (int d = 0; d < dims.nbDims; ++d) {
                    if (dims.d[d] == -1) {
                        if (d == 0) optDims.d[d] = 1;
                        else if (d == 1) optDims.d[d] = 3;
                        else optDims.d[d] = 640;
                    }
                }
                context_->setInputShape(name, optDims);
                for (int d = 0; d < optDims.nbDims; ++d) ti.shape[d] = optDims.d[d];
            }
]=])
set(_fixed_shape [=[
            for (int d = 0; d < dims.nbDims; ++d) {
                if (dims.d[d] <= 0) {
                    throw ::vision::BackendError(std::string("CUDA graph requires static tensor: ") + name);
                }
                ti.shape[d] = dims.d[d];
            }
]=])
_vision_replace_exact(_session_text "${_dynamic_shape}" "${_fixed_shape}" "static tensor dimensions")
set(_original [=[
    void warmUp(int runs) {
        if (runs <= 0) return;
        std::cout << "[INFO] Warming up (" << runs << " iterations)..." << std::endl;

        CUDA_CHECK(cudaMemsetAsync(
            inputTensors_[0].deviceBuf.data(), 0,
            inputTensors_[0].bytes, stream_.get()));

        for (int i = 0; i < runs; ++i) {
            context_->enqueueV3(stream_.get());
        }
        for (auto& out : outputTensors_) {
            CUDA_CHECK(cudaMemcpyAsync(
                out.hostBuf.data(), out.deviceBuf.data(), out.bytes,
                cudaMemcpyDeviceToHost, stream_.get()));
        }
        stream_.synchronize();
        std::cout << "[INFO] Warm-up complete." << std::endl;
    }
]=])
set(_revised [=[
    void warmUp(int runs) {
        if (runs <= 0) return;
        std::cout << "[INFO] Warming up (" << runs << " iterations)..." << std::endl;

        CUDA_CHECK(cudaMemsetAsync(
            inputTensors_[0].deviceBuf.data(), 0,
            inputTensors_[0].bytes, stream_.get()));

        for (int i = 0; i < runs; ++i) {
            ::vision::requireBackendSubmission(context_->enqueueV3(stream_.get()), "warmUp");
        }
        for (auto& out : outputTensors_) {
            CUDA_CHECK(cudaMemcpyAsync(
                out.hostBuf.data(), out.deviceBuf.data(), out.bytes,
                cudaMemcpyDeviceToHost, stream_.get()));
        }
        stream_.synchronize();
        std::cout << "[INFO] Warm-up complete." << std::endl;
    }
]=])
_vision_replace_exact(_session_text "${_original}" "${_revised}" "warmUp")
set(_original [=[
    void captureInferenceGraph() {
        // Only capture for fixed-shape, non-dynamic models
        if (isDynamicInputShape_ || isDynamicBatchSize_) {
            std::cout << "[INFO] Dynamic shapes — CUDA graph disabled." << std::endl;
            return;
        }

        CUDA_CHECK(cudaStreamBeginCapture(stream_.get(), cudaStreamCaptureModeGlobal));
        bool ok = context_->enqueueV3(stream_.get());
        CUDA_CHECK(cudaStreamEndCapture(stream_.get(), &graph_));

        if (ok && graph_) {
            CUDA_CHECK(cudaGraphInstantiate(&graphExec_, graph_, 0));
            graphCaptured_ = true;
            std::cout << "[INFO] CUDA graph captured — inference dispatch optimised." << std::endl;
        } else {
            std::cout << "[WARN] CUDA graph capture failed — using enqueueV3 fallback." << std::endl;
            if (graph_) { cudaGraphDestroy(graph_); graph_ = nullptr; }
        }
    }
]=])
set(_revised [=[
    void captureInferenceGraph() {
        struct CaptureResources {
            cudaStream_t stream;
            cudaGraph_t graph{nullptr};
            cudaGraphExec_t executable{nullptr};
            bool active{false};
            ~CaptureResources() noexcept {
                // 失败时结束已启动的捕获并释放部分成果，保留首个后端错误。
                if (active) {cudaStreamEndCapture(stream, &graph);}
                if (executable) {cudaGraphExecDestroy(executable);}
                if (graph) {cudaGraphDestroy(graph);}
            }
        } capture{stream_.get()};

        const auto check = [](cudaError_t status, const char* stage) {
            if (status != cudaSuccess) {
                throw ::vision::BackendError(std::string("CUDA graph ") + stage +
                    " failed: " + cudaGetErrorString(status));
            }
        };
        check(cudaGetLastError(), "preflight");
        check(cudaStreamBeginCapture(capture.stream, cudaStreamCaptureModeThreadLocal), "begin");
        capture.active = true;
        check(cudaGetLastError(), "begin");
        const bool submitted = context_->enqueueV3(capture.stream);
        // EndCapture 可能覆盖线程错误槽，先保存提交错误。每次成功的 Begin 只结束一次。
        const auto submitError = cudaGetLastError();
        const auto ended = cudaStreamEndCapture(capture.stream, &capture.graph);
        capture.active = false;
        check(submitError, "submission");
        ::vision::requireBackendSubmission(submitted, "CUDA graph capture");
        check(ended, "end");
        check(cudaGetLastError(), "end");
        if (!capture.graph) {
            throw ::vision::BackendError("CUDA graph capture returned no graph");
        }

        check(cudaGraphInstantiate(&capture.executable, capture.graph, 0), "instantiate");
        check(cudaGetLastError(), "instantiate");
        if (!capture.executable) {
            throw ::vision::BackendError("CUDA graph instantiation returned no executable");
        }

        // 构造函数成功返回前才转交所有权。逐帧推理只需启动这个可执行图。
        graph_ = capture.graph;
        graphExec_ = capture.executable;
        capture.graph = nullptr;
        capture.executable = nullptr;
    }
]=])
_vision_replace_exact(_session_text "${_original}" "${_revised}" "transactional CUDA graph capture")
_vision_replace_exact(_session_text "#include <iostream>\n#include <numeric>"
  "#include <iostream>\n#include <limits>\n#include <numeric>\n#include <yolo/engine/engine.hpp>" "engine contract include")

set(_utils_header "${_upstream}/include/yolos/core/trt_utils.hpp")
file(READ "${_original_headers}/core/trt_utils.hpp" _utils_text)
set(_original [=[
inline void cudaCheck(cudaError_t code, const char* file, int line) {
    if (code != cudaSuccess) {
        std::ostringstream ss;
        ss << "CUDA error at " << file << ":" << line
           << " — " << cudaGetErrorName(code)
           << ": " << cudaGetErrorString(code);
        throw std::runtime_error(ss.str());
    }
}
]=])
set(_revised [=[
inline void cudaCheck(cudaError_t code, const char* file, int line) {
    if (code != cudaSuccess) {
        std::ostringstream ss;
        ss << "CUDA error at " << file << ":" << line
           << " — " << cudaGetErrorName(code)
           << ": " << cudaGetErrorString(code);
        throw ::vision::BackendError(ss.str());
    }
}
]=])
_vision_replace_exact(_utils_text "${_original}" "${_revised}" "CUDA failure type")
set(_backend_class "#include <vector>\n#include <yolo/backend_error.hpp>\n#include <string>\nnamespace vision {\ninline void requireBackendSubmission(bool submitted, const char * operation) {\n  if (!submitted) {throw BackendError(std::string(operation) + \": TensorRT enqueueV3 failed\");}\n}\n}\n\nnamespace yolos {")
_vision_replace_exact(_utils_text "#include <vector>\n\nnamespace yolos {" "${_backend_class}" "backend error include")
# 上游分割任务的 cv::Mat 入口依赖已删除的 inferGpu，一并删除；本仓库只用 FastSegmentor::segmentFast。
set(_segmentation_header "${_upstream}/include/yolos/tasks/segmentation.hpp")
file(READ "${_original_headers}/tasks/segmentation.hpp" _segmentation_text)
set(_removed_segment [=[
    /// @brief Run segmentation on an image
    std::vector<Segmentation> segment(const cv::Mat& image,
                                      float confThreshold = 0.4f,
                                      float iouThreshold = 0.45f) {
        // Full GPU pipeline: pinned H2D → CUDA letterbox → TRT infer → D2H
        inferGpu(image);
        return postprocess(image.size(), inputShape_, confThreshold, iouThreshold);
    }
]=])
_vision_replace_exact(_segmentation_text "${_removed_segment}" "    // vision: cv::Mat segment() removed\n" "segment")

# 所有匹配成功后再写入，不把失败配置留下的半补丁当成成功升级。
file(WRITE "${_session_header}" "${_session_text}")
file(WRITE "${_utils_header}" "${_utils_text}")
file(WRITE "${_segmentation_header}" "${_segmentation_text}")
