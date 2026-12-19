#include <omni_interfaces/common/ros/ros.hpp>
#include "omni_control/mission/node/mission_node.hpp"

// 任务决策节点独立进程入口（托管模式下由 lifecycle_manager 驱动状态转换）。
int main(int argc, char ** argv)
{
  return rescue::runStandaloneLifecycleNode<omni_control::MissionNode>(argc, argv);
}
