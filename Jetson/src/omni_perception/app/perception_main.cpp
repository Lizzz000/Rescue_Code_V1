// Copyright 2026 li
// SPDX-License-Identifier: Apache-2.0

#include <omni_interfaces/common/ros/ros.hpp>
#include "tracking/node/target_tracker_node.hpp"
#ifdef OMNI_ENABLE_VISION
#include "node/detect_node.hpp"
#endif

int main(int argc, char ** argv)
{
  return rescue::dispatchLifecycleRuntime(argc, argv, {
    {"tracker", rescue::runLifecycleRole<omni_perception::TargetTrackerNode>},
#ifdef OMNI_ENABLE_VISION
    {"detect", rescue::runLifecycleRole<omni_perception::DetectNode>},
#endif
  });
}
