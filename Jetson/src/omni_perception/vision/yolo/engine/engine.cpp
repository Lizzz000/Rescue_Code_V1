// 阅读：TensorRT 引擎的按指定精度构建和文件验收。
// 缓存身份和内嵌 ONNX 读取在 engine_cache.cpp。
// 逐帧推理不经过这里。生产启动只加载已经建好的引擎。
#include "yolo/engine/engine.hpp"
#include "yolo/tensorrt/int8_calibrator.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <NvInfer.h>
#include <NvInferVersion.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>

constexpr const char * kBuilderRevision = "dual-v4";

std::vector<char> readBinary(const std::filesystem::path & path);

class BuildLogger : public nvinfer1::ILogger {
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {
      std::fprintf(stdout, "[engine][TRT] %s\n", msg ? msg : "(null)");
    }
  }
};

std::string lower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return s;
}

/// 当前设备的签名，例如 "Orin/sm87"（型号字符串以驱动报告为准）。取不到时返回 "unknown-gpu"。
std::string deviceSignature()
{
  int device = 0;
  if (cudaGetDevice(&device) != cudaSuccess) {return "unknown-gpu";}
  cudaDeviceProp prop{};
  if (cudaGetDeviceProperties(&prop, device) != cudaSuccess) {return "unknown-gpu";}
  return std::string(prop.name) + "/sm" + std::to_string(prop.major) + std::to_string(prop.minor);
}

bool resolveSegOutputLayout(
  const std::vector<std::int64_t> & detections,
  const std::vector<std::int64_t> & prototypes, std::size_t class_count,
  SegOutputLayout & layout, std::string & error,
  std::optional<SegOutputLayout> declared)
{
  error.clear();
  const auto fail = [&](const char * reason) {error = reason; return false;};
  if (detections.size() != 3 || prototypes.size() != 4 ||
    detections[0] != 1 || prototypes[0] != 1 ||
    class_count > static_cast<std::size_t>(std::numeric_limits<int>::max()))
  {return fail("segmentation layout requires batch-one shapes and an addressable class count");}
  for (const auto * shape : {&detections, &prototypes}) {
    for (const auto axis : *shape) {
      if (axis <= 0 || axis > std::numeric_limits<int>::max()) {
        return fail("segmentation layout requires positive static dimensions");
      }
    }
  }
  const bool end_to_end = detections[2] == 6 + prototypes[1];
  const bool legacy = prototypes[1] == 32 && detections[1] > 4 + prototypes[1] &&
    (class_count == 0 || static_cast<std::size_t>(detections[1] - 4 - prototypes[1]) == class_count);
  if (declared) {
    if ((*declared != SegOutputLayout::EndToEnd && *declared != SegOutputLayout::Legacy) ||
      (*declared == SegOutputLayout::EndToEnd && !end_to_end) ||
      (*declared == SegOutputLayout::Legacy && !legacy))
    {return fail("declared segmentation layout conflicts with tensor shapes or class count");}
    layout = *declared;
    return true;
  }
  if (end_to_end && legacy) {
    return fail("ambiguous segmentation layout; supply trustworthy class/export metadata");
  }
  if (!end_to_end && !legacy) {
    return fail("segmentation layout conflicts with tensor shapes or class count");
  }
  layout = end_to_end ? SegOutputLayout::EndToEnd : SegOutputLayout::Legacy;
  return true;
}

bool validateSegInputTensors(
  const std::vector<SegEngineTensor> & inputs, std::string & error)
{
  error.clear();
  const auto fail = [&](const char * reason) {error = reason; return false;};
  if (inputs.size() != 1 || !inputs.front().input) {
    return fail("segmentation requires exactly one input tensor");
  }
  const auto & input = inputs.front();
  if (!input.float32) {return fail("segmentation input must use FLOAT");}
  if (input.shape.size() != 4 || input.shape[0] != 1 || input.shape[1] != 3) {
    return fail("segmentation input must be static [1,3,H,W] NCHW");
  }
  std::size_t elements = 1;
  for (const auto axis : input.shape) {
    if (axis <= 0 || axis > std::numeric_limits<int>::max() ||
      elements > std::numeric_limits<std::size_t>::max() / sizeof(float) /
      static_cast<std::size_t>(axis))
    {
      return fail("segmentation input requires positive static dimensions without overflow");
    }
    elements *= static_cast<std::size_t>(axis);
  }
  // CUDA 及 CPU 标定的 plane/通道索引均使用 int，先验收再窄化维度或分配缓冲。
  if (input.shape[2] > std::numeric_limits<int>::max() / 3 / input.shape[3]) {
    return fail("segmentation input exceeds the preprocessor's signed pixel index range");
  }
  return true;
}

bool validateSegEngineTensors(
  const std::vector<SegEngineTensor> & tensors, std::string & error,
  SegOutputLayout * resolved_layout, std::size_t class_count)
{
  error.clear();
  const auto fail = [&](const std::string & reason) {
    error = reason;
    return false;
  };
  if (tensors.size() != 3) {
    return fail("segmentation requires one input and two outputs");
  }
  const SegEngineTensor * input = nullptr;
  std::vector<const SegEngineTensor *> outputs;
  for (const auto & tensor : tensors) {
    if (!tensor.float32 || !tensor.linear_device) {
      return fail("tensor '" + tensor.name + "' must use FLOAT and LINEAR device storage; "
        "the GPU preprocessing and decoder access float buffers");
    }
    if (tensor.shape.empty()) {return fail("tensor '" + tensor.name + "' has no dimensions");}
    std::size_t elements = 1;
    for (const auto axis : tensor.shape) {
      if (axis <= 0 || axis > std::numeric_limits<int>::max() ||
        elements > std::numeric_limits<std::size_t>::max() / sizeof(float) /
        static_cast<std::size_t>(axis))
      {
        return fail("tensor '" + tensor.name +
          "' requires positive static dimensions without overflow");
      }
      elements *= static_cast<std::size_t>(axis);
    }
    if (tensor.input) {
      if (input != nullptr) {return fail("segmentation supports only one input");}
      input = &tensor;
    } else {
      outputs.push_back(&tensor);
    }
  }
  if (!input || outputs.size() != 2) {
    return fail("segmentation requires one input and two outputs");
  }
  if (!validateSegInputTensors({*input}, error)) {return false;}
  // 上游按引擎枚举顺序收集输出，本地也按首个框张量、第二个原型张量读取，不能静默重排。
  const auto & detection_shape = outputs[0]->shape;
  const auto & prototype_shape = outputs[1]->shape;
  if (prototype_shape.size() != 4 || prototype_shape[0] != 1 ||
    prototype_shape[2] * prototype_shape[3] > std::numeric_limits<int>::max())
  {
    return fail("second output must be [1,P,H,W] prototypes with an addressable plane");
  }
  if (detection_shape.size() != 3 || detection_shape[0] != 1) {
    return fail("first output must be a batch-one detection tensor");
  }
  const bool end_to_end = detection_shape[2] == 6 + prototype_shape[1];
  const bool legacy = prototype_shape[1] == 32 && detection_shape[1] > 4 + prototype_shape[1];
  if (!end_to_end && !legacy) {
    return fail("unsupported segmentation layout: expected [1,N,6+P], or legacy "
      "[1,4+C+32,N] with 32 prototypes");
  }
  // 不解码的离线文件验收只检查存储/结构；生产另带类别身份取得唯一布局。
  if (resolved_layout && !resolveSegOutputLayout(
      detection_shape, prototype_shape, class_count, *resolved_layout, error)) {return false;}
  return true;
}

bool BuildCancellation::requested() const noexcept
{
  if (cancelled_.load()) {return true;}
  if (!predicate_) {return false;}
  try {
    if (!predicate_()) {return cancelled_.load();}
  } catch (...) {
    // 停止谓词异常时锁存取消状态，避免异常逃出 noexcept 回调。
  }
  cancelled_.store(true);
  return true;
}


namespace
{
struct TrtVersion
{
  int major{0};
  int minor{0};
  int patch{0};
};

/// NvInferRuntimeBase.h 定义 getInferLibVersion() 为 (MAJOR * 100 + MINOR) * 100 + PATCH。
TrtVersion decodeTrtVersion(std::int64_t value)
{
  TrtVersion v;
  v.major = static_cast<int>(value / 10000);
  v.minor = static_cast<int>((value / 100) % 100);
  v.patch = static_cast<int>(value % 100);
  return v;
}

std::string toString(const TrtVersion & v)
{
  return std::to_string(v.major) + "." + std::to_string(v.minor) + "." + std::to_string(v.patch);
}

TrtVersion runtimeVersion() {return decodeTrtVersion(getInferLibVersion());}

TrtVersion compiledVersion()
{
  return TrtVersion{NV_TENSORRT_MAJOR, NV_TENSORRT_MINOR, NV_TENSORRT_PATCH};
}

/// 反序列化时收集 TensorRT 的错误文本，用于拼进最终报错；警告照常打印。
class CapturingLogger : public nvinfer1::ILogger {
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    // TensorRT 可从内部线程回调；错误路径使用有界存储，不在 noexcept 中分配内存。
    try {
      std::lock_guard<std::mutex> lock(mutex_);
      if (severity <= Severity::kERROR) {
        if (used_ != 0) {append(" | ");}
        append(msg ? msg : "(null)");
      } else if (severity == Severity::kWARNING) {
        std::fprintf(stdout, "[engine][TRT] %s\n", msg ? msg : "(null)");
      }
    } catch (...) {
      // 连锁日志失败不能越过 TensorRT 的 noexcept 边界或终止错误处理。
    }
  }
  std::string messages() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::string(messages_.data(), used_);
  }

private:
  void append(const char * text) noexcept
  {
    while (*text && used_ < messages_.size()) {messages_[used_++] = *text++;}
  }
  mutable std::mutex mutex_;
  std::array<char, 4096> messages_{};
  std::size_t used_{0};
};
}  // namespace

std::string runtimeTensorRTVersion() {return toString(runtimeVersion());}

std::string compiledTensorRTVersion() {return toString(compiledVersion());}

bool checkTensorRTRuntime(std::string & error)
{
  const TrtVersion runtime = runtimeVersion();
  const TrtVersion compiled = compiledVersion();
  if (runtime.major != compiled.major) {
    error = "TensorRT runtime library " + toString(runtime) + " does not match the headers this "
      "node was compiled against (" + toString(compiled) + "). Rebuild omni_perception inside the "
      "environment that runs it (same host or same container image).";
    return false;
  }
  if (runtime.minor != compiled.minor || runtime.patch != compiled.patch) {
    std::cout << "[engine] warning: TensorRT runtime " << toString(runtime)
              << " differs from the compile-time headers " << toString(compiled)
              << "; engines are keyed and verified against the runtime version" << std::endl;
  }
  return true;
}

static bool verifyEngineFileImpl(
  const std::filesystem::path & engine_path, std::string & error,
  const std::size_t * class_count, int dla_core)
{
  const std::string context = " (runtime TensorRT " + runtimeTensorRTVersion() + ", GPU " +
    deviceSignature() + ")";
  std::error_code ec;
  if (!std::filesystem::is_regular_file(engine_path, ec)) {
    error = "engine file not found: " + engine_path.string() + context;
    return false;
  }
  const std::vector<char> blob = readBinary(engine_path);
  if (blob.empty()) {
    error = "engine file is empty or unreadable: " + engine_path.string() + context;
    return false;
  }
  CapturingLogger logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime(nvinfer1::createInferRuntime(logger));
  if (!runtime) {
    error = "failed to create a TensorRT runtime" + context;
    return false;
  }
  if (dla_core != -1) {
    if (!validateDlaCore(dla_core, runtime->getNbDLACores(), error)) {return false;}
    runtime->setDLACore(dla_core);
  }
  // 声明顺序保证 engine 先于 runtime 析构。
  std::unique_ptr<nvinfer1::ICudaEngine> engine(
    runtime->deserializeCudaEngine(blob.data(), blob.size()));
  if (!engine) {
    error = "cannot deserialize TensorRT engine " + engine_path.string() + context +
      ". A serialized engine only loads with the TensorRT version and GPU it was built for. "
      "Select an existing compatible .trt/.engine built for this runtime environment. "
      "Production detect_node accepts prebuilt engines only and never builds from ONNX; "
      "any required engine build belongs to a separately requested offline workflow.";
    const auto messages = logger.messages();
    if (!messages.empty()) {error += " TensorRT said: " + messages;}
    return false;
  }
  // 固定上游按实际 dtype 分配，却用 float 指针做 GPU 预处理和输出读取。
  // 这里先验收布局，避免 HALF/动态/额外输入在构造期间进入预热造成越界。
  std::vector<SegEngineTensor> tensors;
  for (int i = 0; i < engine->getNbIOTensors(); ++i) {
    const char * name = engine->getIOTensorName(i);
    if (name == nullptr || engine->getTensorIOMode(name) == nvinfer1::TensorIOMode::kNONE) {
      error = "invalid engine I/O tensor" + context;
      return false;
    }
    SegEngineTensor tensor;
    tensor.name = name;
    tensor.input = engine->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT;
    tensor.float32 = engine->getTensorDataType(name) == nvinfer1::DataType::kFLOAT;
    tensor.linear_device = engine->getTensorFormat(name) == nvinfer1::TensorFormat::kLINEAR &&
      engine->getTensorLocation(name) == nvinfer1::TensorLocation::kDEVICE;
    const auto dims = engine->getTensorShape(name);
    for (int axis = 0; axis < dims.nbDims; ++axis) {
      tensor.shape.push_back(dims.d[axis]);
    }
    tensors.push_back(std::move(tensor));
  }
  std::string contract_error;
  SegOutputLayout layout;
  if (!validateSegEngineTensors(tensors, contract_error,
      class_count ? &layout : nullptr, class_count ? *class_count : 0)) {
    error = "unsupported segmentation engine " + engine_path.string() + ": " +
      contract_error + context;
    return false;
  }
  error.clear();
  return true;
}

bool verifyEngineFile(const std::filesystem::path & engine_path, std::string & error)
{
  return verifyEngineFileImpl(engine_path, error, nullptr, -1);
}

bool verifyEngineFileForClasses(
  const std::filesystem::path & engine_path, std::string & error, std::size_t class_count,
  int dla_core)
{
  return verifyEngineFileImpl(engine_path, error, &class_count, dla_core);
}

std::vector<char> readBinary(const std::filesystem::path & path)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {return std::vector<char>();}
  std::vector<char> data(std::istreambuf_iterator<char>(f), {});
  if (f.bad()) {return {};}
  return data;
}

static bool buildOnce(
  const std::filesystem::path & onnx, const vision::engine_cache::Paths & paths,
  const BuildOptions & options,
  const std::string & precision, std::string & error_out,
  BuildCancellation & cancellation)
{
  auto cancelled = [&] {
      if (!cancellation.requested()) {return false;}
      error_out = "TensorRT engine build cancelled";
      return true;
    };
  if (cancelled()) {return false;}
  // 先声明构建器借用的资源，保证它们在 builder 析构后才释放。
  BuildProgressMonitor monitor(cancellation);
  BuildLogger logger;
#if NV_TENSORRT_MAJOR < 11
  std::unique_ptr<ImageFolderCalibrator> calibrator;
#endif
  std::unique_ptr<nvinfer1::ITimingCache> timing_cache;

  std::unique_ptr<nvinfer1::IBuilder> builder(nvinfer1::createInferBuilder(logger));
  if (!builder) {
    error_out = "failed to create the TensorRT builder";
    return false;
  }

  if (options.dla_core != -1 &&
    !validateDlaCore(options.dla_core, builder->getNbDLACores(), error_out))
  {
    return false;
  }

  std::unique_ptr<nvinfer1::INetworkDefinition> network(builder->createNetworkV2(0));
  if (!network) {
    error_out = "failed to create the TensorRT network";
    return false;
  }

  std::unique_ptr<nvonnxparser::IParser> parser(
    nvonnxparser::createParser(*network, logger));
  if (!parser) {
    error_out = "failed to create the ONNX parser";
    return false;
  }

  if (cancelled()) {return false;}
  if (!parser->parseFromFile(onnx.string().c_str(),
                             static_cast<int>(nvinfer1::ILogger::Severity::kWARNING)))
  {
    std::ostringstream ss;
    ss << "failed to parse " << onnx;
    for (int i = 0; i < parser->getNbErrors(); ++i) {
      ss << "; " << parser->getError(i)->desc();
    }
    error_out = ss.str();
    return false;
  }

  // 在配置、标定缓冲分配及 buildSerializedNetwork 前验收；最终引擎验收仍保留。
  std::vector<SegEngineTensor> inputs;
  for (int i = 0; i < network->getNbInputs(); ++i) {
    const auto * input = network->getInput(i);
    if (!input) {error_out = "parsed network contains a missing input tensor"; return false;}
    SegEngineTensor tensor;
    tensor.name = input->getName() ? input->getName() : "";
    tensor.input = true;
    tensor.float32 = input->getType() == nvinfer1::DataType::kFLOAT;
    const auto dimensions = input->getDimensions();
    for (int axis = 0; axis < dimensions.nbDims; ++axis) {
      tensor.shape.push_back(dimensions.d[axis]);
    }
    inputs.push_back(std::move(tensor));
  }
  if (!validateSegInputTensors(inputs, error_out)) {return false;}
#if NV_TENSORRT_MAJOR >= 11
  // 强类型网络保留 ONNX 输出类型，构建前拒绝无法交给现有分割管线的低精度输出。
  for (int i = 0; i < network->getNbOutputs(); ++i) {
    const auto * output = network->getOutput(i);
    if (!output || output->getType() != nvinfer1::DataType::kFLOAT) {
      error_out = "TensorRT 11 requires FLOAT ONNX outputs for this segmentation pipeline; "
        "preserve the original input and output types when converting the model";
      return false;
    }
  }
#endif

  if (cancelled()) {return false;}
  std::unique_ptr<nvinfer1::IBuilderConfig> config(builder->createBuilderConfig());
  if (!config) {
    error_out = "failed to create the TensorRT builder config";
    return false;
  }

  if (options.cancel_requested) {config->setProgressMonitor(&monitor);}
  config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE,
                             options.workspace_mb * vision::kBytesPerMiB);
  config->setBuilderOptimizationLevel(options.builder_optimization_level);

  if (options.dla_core >= 0) {
    config->setDefaultDeviceType(nvinfer1::DeviceType::kDLA);
    config->setDLACore(options.dla_core);
  }

  if (options.use_timing_cache) {
    std::error_code ec;
    const bool exists = std::filesystem::exists(paths.timing, ec);
    if (ec) {error_out = "cannot inspect timing cache: " + ec.message(); return false;}
    const auto blob = exists ? readBinary(paths.timing) : std::vector<char>{};
    if (exists && blob.empty()) {
      error_out = "empty or unreadable timing cache: " + paths.timing.string();
      return false;
    }
    timing_cache.reset(config->createTimingCache(blob.data(), blob.size()));
    if (!timing_cache || !config->setTimingCache(*timing_cache, false)) {
      error_out = "cannot attach timing cache: " + paths.timing.string();
      return false;
    }
  }

#if NV_TENSORRT_MAJOR < 11
  // TensorRT 10 支持隐式量化。TensorRT 11 直接使用强类型 ONNX 的类型信息。
  if (precision == "int8") {
    const auto & input_shape = inputs.front().shape;
    const cv::Size input_size(static_cast<int>(input_shape[3]), static_cast<int>(input_shape[2]));

    calibrator = std::make_unique<ImageFolderCalibrator>(
      options.int8_calib_dir, input_size, paths.calibration.string(),
      inputs.front().name, &cancellation);
    if (cancelled()) {return false;}
    if (calibrator->imageCount() == 0) {
      error_out = "no calibration images in " + options.int8_calib_dir;
      return false;
    }
    std::cout << "[engine] INT8 calibration over " << calibrator->imageCount()
              << " images at " << input_size.width << "x" << input_size.height << std::endl;

    config->setFlag(nvinfer1::BuilderFlag::kINT8);
    config->setInt8Calibrator(calibrator.get());
  } else if (precision == "fp16") {
    config->setFlag(nvinfer1::BuilderFlag::kFP16);
  }
#endif

  if (cancelled()) {return false;}
  std::cout << "[engine] buildSerializedNetwork " << precision << " begin" << std::endl;
  std::unique_ptr<nvinfer1::IHostMemory> plan(
    builder->buildSerializedNetwork(*network, *config));
  // 取消可能已由 monitor 观察到；即使 TensorRT 返回计划，也不把它提交为新缓存。
  if (cancelled()) {return false;}
#if NV_TENSORRT_MAJOR < 11
  // getBatch(false) 既可能表示数据耗尽也可能是资源失败；失败不能提交为成功 INT8 引擎。
  if (calibrator && !calibrator->lastError().empty()) {
    error_out = "INT8 calibration failed: " + calibrator->lastError();
    return false;
  }
#endif
  if (!plan) {
    error_out = "TensorRT engine build failed (see the [engine][TRT] lines above)";
    return false;
  }

  const auto stop = [&] {return cancellation.requested();};
  if (timing_cache) {
    std::unique_ptr<nvinfer1::IHostMemory> serialized(timing_cache->serialize());
    if (cancelled()) {return false;}
    if (!serialized) {error_out = "cannot serialize timing cache"; return false;}
    const auto verify_timing = [&](const std::filesystem::path & path, std::string & error) {
        const auto blob = readBinary(path);
        if (blob.size() != serialized->size() ||
          std::memcmp(blob.data(), serialized->data(), blob.size()) != 0)
        {
          error = "timing cache verification failed: " + path.string();
          return false;
        }
        return true;
      };
    if (!vision::commitVerifiedBinary(paths.timing, serialized->data(), serialized->size(),
        verify_timing, stop, error_out)) {return false;}
  }

  const auto verify = [&](const std::filesystem::path & path, std::string & error) {
      return verifyEngineFileImpl(path, error, nullptr, options.dla_core);
    };
  return vision::commitVerifiedBinary(paths.engine, plan->data(), plan->size(),
    verify, stop, error_out);
}

bool isEnginePath(const std::string & path)
{
  const std::string ext = lower(std::filesystem::path(path).extension().string());
  return ext == ".trt" || ext == ".engine";
}

static bool cacheIdentity(
  const std::filesystem::path & model, const BuildOptions & options,
  vision::engine_cache::Identity & identity, std::string & error)
{
  const auto precision = buildPrecision(options, NV_TENSORRT_MAJOR, error);
  if (precision.empty()) {return false;}
  if (!vision::engine_cache::readModel(model, identity, error)) {return false;}
  identity.precision = precision;
  identity.dla_core = options.dla_core;
  identity.gpu = deviceSignature();
  if (identity.gpu == "unknown-gpu") {error = "cannot identify CUDA device"; return false;}
  identity.tensor_rt = runtimeTensorRTVersion();
  identity.builder_revision = kBuilderRevision;
  identity.workspace_mb = options.workspace_mb;
  identity.optimization_level = options.builder_optimization_level;
  identity.calibration = calibrationDatasetFingerprint(options.int8_calib_dir);
  return true;
}

std::string cacheKey(const std::string & onnx_path, const BuildOptions & options)
{
  vision::engine_cache::Identity identity;
  std::string error;
  if (!cacheIdentity(std::filesystem::canonical(onnx_path), options, identity, error)) {
    throw std::runtime_error("cannot create engine cache identity: " + error);
  }
  return vision::engine_cache::key(identity);
}


BuildResult resolveEngine(const std::string & model_path, const BuildOptions & options)
{
  BuildResult result;
  BuildCancellation cancellation(options.cancel_requested);
  auto cancelled = [&] {
      if (!cancellation.requested()) {return false;}
      result.cancelled = true;
      result.error = "TensorRT engine initialization cancelled";
      return true;
    };
  if (cancelled()) {return result;}
  if (options.workspace_mb == 0 || options.workspace_mb > vision::kMaxWorkspaceMiB ||
    options.builder_optimization_level < 0 || options.builder_optimization_level > 5)
  {
    result.error = "invalid builder options: optimization_level must be 0..5 and "
      "workspace_mb must be positive without overflowing its byte conversion";
    return result;
  }
  if (model_path.empty()) {result.error = "model_path is empty"; return result;}
  std::string runtime_error;
  if (!checkTensorRTRuntime(runtime_error)) {result.error = runtime_error; return result;}
  std::cout << "[engine] TensorRT runtime " << runtimeTensorRTVersion() << " (headers "
            << compiledTensorRTVersion() << "), GPU " << deviceSignature() << std::endl;
  if (isEnginePath(model_path)) {
    if (lower(options.precision) != "auto" || !options.int8_calib_dir.empty()) {
      result.error = "precision and calibration options apply only to ONNX builds";
      return result;
    }
    std::string error;
    const bool verified = verifyEngineFileImpl(model_path, error, nullptr, options.dla_core);
    if (cancelled()) {return result;}
    if (!verified) {result.error = error; return result;}
    result.engine_path = model_path;
    result.precision_used = "prebuilt";
    return result;
  }
  if (lower(std::filesystem::path(model_path).extension().string()) != ".onnx") {
    result.error = "model_path must be a .onnx, .trt or .engine file, got " + model_path;
    return result;
  }
  std::error_code ec;
  const auto real_model = std::filesystem::canonical(model_path, ec);
  if (ec) {result.error = "cannot resolve ONNX path: " + ec.message(); return result;}
  vision::engine_cache::Identity identity;
  if (!cacheIdentity(real_model, options, identity, result.error) || cancelled()) {return result;}

  // 默认写入真实模型所在目录，避免符号链接把缓存引向临时安装目录。
  const auto directory = options.cache_dir.empty() ?
    real_model.parent_path() : std::filesystem::path(options.cache_dir);
  const auto current = vision::engine_cache::paths(directory, identity);
  const bool cached = std::filesystem::exists(current.engine, ec);
  if (ec) {result.error = "cannot inspect engine cache: " + ec.message(); return result;}

  bool ready;
  if (cached) {
    ready = verifyEngineFileImpl(current.engine, result.error, nullptr, options.dla_core);
  } else {
    std::filesystem::create_directories(directory, ec);
    if (ec) {result.error = "cannot create engine cache directory: " + ec.message(); return result;}
    std::cout << "[engine] building " << identity.precision << " from " << real_model
              << " dla_core=" << options.dla_core << std::endl;
    ready = buildOnce(real_model, current, options, identity.precision, result.error, cancellation);
  }
  if (cancelled() || !ready) {return result;}
  result.engine_path = current.engine;
  result.precision_used = identity.precision;
  std::cout << "[engine] " << (cached ? "cache hit: " : "wrote: ") << current.engine << std::endl;
  return result;
}
