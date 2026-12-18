#include <cstring>
#include <omni_interfaces/common/ros/ros.hpp>
#include "omni_control/mission/node/mission_node.hpp"

int main(int argc, char ** argv)
{
  bool managed = false;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--managed") == 0) {
      managed = true;
      break;
    }
  }
  return rescue::runLifecycleRole<omni_control::MissionNode>(argc, argv, managed);
}
