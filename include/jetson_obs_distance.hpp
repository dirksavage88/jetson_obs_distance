#include <cstdio>
#include <chrono>
#include <iostream>
#include <unistd.h>
#include "TCA9548A.h"

enum class SensorState {

  Uninitialized,
  CommsInit,
  CheckAlive,
  Init,
  SetRes,
  SetFreq,
  RangingActive,
  Failure,
  InitComplete

};
