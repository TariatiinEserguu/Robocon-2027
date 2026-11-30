#pragma once
#include <math.h>

// Hardware-independent steering math, shared by the sketch and native tests.
namespace Steering {
  // Match Arduino's PI constant without depending on Arduino.h.
  constexpr double PI_RADIANS = 3.1415926535897932384626433832795;

  // Angle in radians -> encoder target closest to the previous multi-turn
  // target. cpr must be positive. An exact half-turn tie chooses +cpr/2.
  inline int nearestTarget(int prevTarget, float radians, int cpr) {
    int targetCount = (int)roundf(radians / (2.0f * PI_RADIANS) * cpr);
    int diff = targetCount - prevTarget;
    diff = ((diff % cpr) + cpr) % cpr;
    if (diff > cpr / 2) diff -= cpr;
    return prevTarget + diff;
  }
}
