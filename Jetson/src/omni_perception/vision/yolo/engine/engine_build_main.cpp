// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: AGPL-3.0
// vision_engine_build 的命令行入口：从 ONNX 构建或复用本机 TensorRT 引擎缓存。
#include <iostream>
#include <stdexcept>

#include "yolo/engine/engine.hpp"

int main(int argc, char ** argv)
{
  const bool help = argc == 2 && std::string_view(argv[1]) == "--help";
  if (help || argc < 2 || argc > 8) {
    auto & output = help ? std::cout : std::cerr;
    output << "usage: vision_engine_build <model.onnx> [cache_dir] [optimization_level] "
              "[workspace_mb] [precision] [int8_calib_dir] [dla_core]\n"
              "TensorRT 10: auto (fp16), fp32, fp16 or int8 (requires int8_calib_dir).\n"
              "TensorRT 11: auto (model) or model. Use \"\" for no calibration directory.\n"
              "Device: -1 for GPU (default), otherwise the requested DLA core only.\n";
    return help ? 0 : 2;
  }
  BuildOptions options;
  if (argc >= 3 && argv[2][0] != '\0') {options.cache_dir = argv[2];}
  try {
    if (argc >= 4) {
      options.builder_optimization_level = static_cast<int>(
        vision::parseBuildInteger(argv[3], 0, 5, "optimization_level"));
    }
    if (argc >= 5) {
      options.workspace_mb = vision::parseBuildInteger(
        argv[4], 1, vision::kMaxWorkspaceMiB, "workspace_mb");
    }
    if (argc >= 6) {options.precision = argv[5];}
    if (argc >= 7) {options.int8_calib_dir = argv[6];}
    if (argc >= 8 && std::string_view(argv[7]) != "-1") {
      options.dla_core = static_cast<int>(
        vision::parseBuildInteger(argv[7], 0, std::numeric_limits<int>::max(), "dla_core"));
    }
  } catch (const std::invalid_argument & error) {
    std::cerr << error.what() << '\n';
    return 2;
  }
  const BuildResult result = resolveEngine(argv[1], options);
  if (result.cancelled || result.engine_path.empty()) {
    std::cerr << result.error << '\n';
    return result.cancelled ? 3 : 1;
  }
  std::cout << result.engine_path.string() << '\n';
  std::cout << "precision " << result.precision_used << '\n';
  return 0;
}
