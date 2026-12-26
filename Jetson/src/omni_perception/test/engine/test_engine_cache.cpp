#include "yolo/engine/engine.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace
{
namespace fs = std::filesystem;

void check(bool value, const char * message)
{
  if (!value) {throw std::runtime_error(message);}
}

void checkBuildOptions()
{
  BuildOptions options;
  std::string error;
  check(buildPrecision(options, 10, error) == "fp16", "TensorRT 10 默认精度");
  check(buildPrecision(options, 11, error) == "model", "TensorRT 11 由模型决定精度");
  options.precision = "INT8";
  check(buildPrecision(options, 10, error).empty() && !error.empty(), "INT8 缺少标定集应报错");
  options.int8_calib_dir = "images";
  check(buildPrecision(options, 10, error) == "int8" && error.empty(), "只使用请求的 INT8");
  check(buildPrecision(options, 11, error).empty(), "强类型模型拒绝运行时 INT8 标定");
  options.precision = "fp32";
  check(buildPrecision(options, 10, error).empty(), "不得忽略不适用的标定集");
  options.int8_calib_dir.clear();
  check(buildPrecision(options, 10, error) == "fp32", "GPU 可明确指定 FP32");
  options.dla_core = 0;
  check(buildPrecision(options, 10, error).empty(), "DLA 不支持 FP32");
  options.precision = "typo";
  check(buildPrecision(options, 10, error).empty(), "未知精度不能改用默认值");
  check(validateDlaCore(-1, 0, error), "无 DLA 时 GPU 仍可用");
  check(validateDlaCore(1, 2, error), "可明确选择第二个核心");
  check(!validateDlaCore(0, 0, error), "无 DLA 时不得改用 GPU");
  check(!validateDlaCore(2, 2, error), "越界核心不能改用其他核心");
  check(!validateDlaCore(-2, 2, error), "非法负值不能改用 GPU");
}

void checkIdentity(const fs::path & directory)
{
  const auto model = directory / "blocks.onnx";
  // IR 10，GraphProto.name 为 g。这里只测试权重存储与身份，不依赖 ONNX 解析器。
  unsigned char embedded[]{0x08, 0x0a, 0x3a, 0x03, 0x12, 0x01, 'g'};
  check(vision::writeBinaryComplete(model, embedded, sizeof(embedded)), "写入内嵌模型");
  vision::engine_cache::Identity id;
  id.precision = "fp16";
  id.gpu = "Orin/sm87";
  id.tensor_rt = "10.3.0";
  id.builder_revision = "dual-v4";
  id.calibration = "none";
  std::string error;
  check(vision::engine_cache::readModel(model, id, error), "接受内嵌模型");
  const auto key = vision::engine_cache::key(id);
  check(key == "436749700d9260dd", "沿用既有 GPU 稳定键");
  const auto paths = vision::engine_cache::paths(directory, id);
  check(paths.engine == directory / ("blocks." + key + ".trt") &&
    paths.calibration == directory / ("blocks." + key + ".trt.calib"), "附属缓存共享身份");

  fs::last_write_time(model, fs::last_write_time(model) - std::chrono::hours(1));
  check(vision::engine_cache::readModel(model, id, error) && vision::engine_cache::key(id) == key,
    "单独改变文件时间不重建");
  auto changed = id;
  changed.content_hash = "new_model";
  check(vision::engine_cache::paths(directory, changed).timing == paths.timing &&
    vision::engine_cache::paths(directory, changed).engine != paths.engine, "模型变化仅复用计时缓存");
  changed = id;
  changed.dla_core = 0;
  check(vision::engine_cache::paths(directory, changed).timing != paths.timing, "DLA 独立计时缓存");
  check(vision::engine_cache::key(changed) == "b5438022ac490721", "严格 DLA 不复用旧混合 GPU 计划");
  changed.dla_core = 1;
  check(vision::engine_cache::key(changed) != "b5438022ac490721", "DLA 核心选择参与缓存键");
  changed = id;
  changed.precision = "int8";
  check(vision::engine_cache::key(changed) != key, "精度参与缓存键");
  const auto image = directory / "sample.png";
  check(vision::writeBinaryComplete(image, "a", 1), "写入标定样本");
  changed.calibration = calibrationDatasetFingerprint(directory.string());
  const auto first = vision::engine_cache::key(changed);
  check(vision::writeBinaryComplete(image, "b", 1), "等长替换标定样本");
  changed.calibration = calibrationDatasetFingerprint(directory.string());
  check(vision::engine_cache::key(changed) != first, "标定集按内容区分");

  embedded[6] = 'h';
  check(vision::writeBinaryComplete(model, embedded, sizeof(embedded)) &&
    vision::engine_cache::readModel(model, id, error) && vision::engine_cache::key(id) != key, "等长模型按内容区分");
  const unsigned char external[]{0x08, 0x0a, 0x3a, 0x04, 0x2a, 0x02, 0x70, 0x01};
  check(vision::writeBinaryComplete(model, external, sizeof(external)) &&
    !vision::engine_cache::readModel(model, id, error) && error.find("external") != std::string::npos,
    "查缓存前拒绝外部权重");
  check(vision::writeBinaryComplete(model, embedded, sizeof(embedded) - 1) &&
    !vision::engine_cache::readModel(model, id, error), "拒绝截断的 ONNX");
}

std::string read(const fs::path & path)
{
  std::ifstream stream(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}

void checkCommit(const fs::path & directory)
{
  const auto target = directory / "plan.trt";
  const auto running = [] {return false;};
  std::string error;
  // 在第一份临时文件验收时嵌入第二次提交，确定性地模拟同名并发写入。
  const auto reject = [&](const fs::path & outer, std::string & reason) {
      check(!fs::exists(target), "未验收的引擎不能提前发布");
      const auto accept = [&](const fs::path & inner, std::string &) {
          return inner != outer && read(inner) == "ok" && read(outer) == "bad";
        };
      std::string inner_error;
      check(vision::commitVerifiedBinary(target, "ok", 2, accept, running, inner_error),
        "同名并发写入互不覆盖临时文件");
      reason = "rejected";
      return false;
    };
  check(!vision::commitVerifiedBinary(target, "bad", 3, reject, running, error) &&
    error == "rejected" && read(target) == "ok", "验收失败不覆盖已提交结果");
  bool cancelled = false;
  const auto cancel = [&](const fs::path &, std::string &) {cancelled = true; return true;};
  check(!vision::commitVerifiedBinary(target, "new", 3, cancel, [&] {return cancelled;}, error) &&
    error.find("cancelled") != std::string::npos && read(target) == "ok", "验收后取消仍保护原文件");
  check(!vision::commitVerifiedBinary(target, nullptr, 0, cancel, running, error) &&
    read(target) == "ok", "写入失败仍保护原文件");
  for (const auto & entry : fs::directory_iterator(directory)) {
    check(!entry.is_directory(), "提交结束后只清理自己的临时目录");
  }
}
}  // namespace

int main()
{
  const auto directory = fs::temp_directory_path() / ("omni-engine-test-" +
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  try {
    check(fs::create_directory(directory), "创建独立缓存测试目录");
    struct Cleanup
    {
      fs::path directory;
      ~Cleanup() {std::error_code error; fs::remove_all(directory, error);}
    } cleanup{directory};
    checkBuildOptions();
    checkIdentity(directory);
    checkCommit(directory);
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
  std::cout << "engine cache tests passed\n";
  return 0;
}
