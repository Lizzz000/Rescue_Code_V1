#include "mission_test_harness.hpp"

int main()
{
  mission_test::runCargoTests();
  mission_test::runDeliveryTests();
  mission_test::runFaultPauseTests();
  std::printf("test_control_mission PASSED\n");
  return 0;
}
