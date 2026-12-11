// Copyright 2026 jetson_yolo integration
// SPDX-License-Identifier: Apache-2.0
// vision 和 detect 使用同一个识别节点。
#include <omni_interfaces/common/core.hpp>

#include "node/detect_node.hpp"

int main(int argc, char ** argv)
{
  return rescue::dispatchRuntime(argc, argv, {
    {"vision", rescue::runNodeRole<DetectNode>}, {"detect", rescue::runNodeRole<DetectNode>}});
}
