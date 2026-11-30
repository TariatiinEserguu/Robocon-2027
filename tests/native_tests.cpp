#include <cmath>
#include <cstdlib>
#include <iostream>
#include <set>
#include "config.h"
#include "steering.h"

namespace {
int checks = 0;

void check(bool condition, const char* message) {
  ++checks;
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
  }
}

void testSteeringTargets() {
  const float pi = static_cast<float>(Steering::PI_RADIANS);
  struct Case { int previous; float angle; int cpr; int expected; };
  const Case cases[] = {
    {0, 0, 4000, 0},
    {0, pi / 2, 4000, 1000},
    {0, -pi / 2, 4000, -1000},
    {0, pi, 4000, 2000},
    {0, -pi, 4000, 2000},  // half-turn tie always chooses positive
    {3900, 0, 4000, 4000},
    {-3900, 0, 4000, -4000},
    {4100, -pi / 2, 4000, 3000},
    {-4100, pi / 2, 4000, -3000},
    {10000, 0, 4000, 12000},
    {-10000, 0, 4000, -8000},
    {0, 2 * pi, 4000, 0},
    {0, -2 * pi, 4000, 0},
    {0, 3 * pi / 2, 4000, -1000},
    {0, -3 * pi / 2, 4000, 1000},
    {1949, 0, 360, 1800},
    {0, pi, 7, -3},
    {17, pi / 2, 1, 17},
  };
  for (const Case& c : cases) {
    const int actual = Steering::nearestTarget(c.previous, c.angle, c.cpr);
    if (actual != c.expected) {
      std::cerr << "previous=" << c.previous << ", angle=" << c.angle
                << ", cpr=" << c.cpr << ", actual=" << actual
                << ", expected=" << c.expected << '\n';
    }
    check(actual == c.expected, "steering target regression");
  }

  // A continuous sweep across both wrap boundaries must stay on the nearest
  // revolution, including after several forward or backward revolutions.
  const int resolutions[] = {7, 360, 4000, 4096};
  for (int cpr : resolutions) {
    for (int previous = -3 * cpr; previous <= 3 * cpr; previous += cpr / 7 + 1) {
      for (int degrees = -720; degrees <= 720; degrees += 15) {
        const float angle = degrees * pi / 180.0f;
        const int target = Steering::nearestTarget(previous, angle, cpr);
        const int roundedAngle = static_cast<int>(std::round(
            angle / (2.0 * Steering::PI_RADIANS) * cpr));
        check(std::abs(target - previous) <= cpr / 2,
              "steering movement exceeds half a revolution");
        check((target - roundedAngle) % cpr == 0,
              "steering target does not represent the requested angle");
        check(Steering::nearestTarget(target, angle, cpr) == target,
              "repeated steering command drifts");
        check(Steering::nearestTarget(previous + cpr, angle, cpr) == target + cpr,
              "steering target loses multi-turn position");
      }
    }
  }
}

void testConfiguration() {
  std::set<int> pins;
  const auto addPin = [&pins](int pin, bool output) {
    // GPIOs exposed for general I/O on the original ESP32-WROOM-32.
    const bool usable = (pin >= 0 && pin <= 5) ||
                        (pin >= 12 && pin <= 19) ||
                        (pin >= 21 && pin <= 23) ||
                        (pin >= 25 && pin <= 27) ||
                        (pin >= 32 && pin <= 36) || pin == 39;
    check(usable, "pin is unavailable or reserved for flash");
    check(!output || pin < 34, "output assigned to input-only GPIO");
    check(pins.insert(pin).second, "GPIO assigned to multiple functions");
  };
  std::set<int> channels, moduleOrder, shiftBits;
  const auto addChannel = [&channels](int channel) {
    check(channel >= 0 && channel < 16, "invalid ESP32 LEDC channel");
    check(channels.insert(channel).second, "LEDC channel reused");
  };
  const auto addBit = [&shiftBits](int bit) {
    check(bit >= 0 && bit < 24, "shift-register bit outside the chain");
    check(shiftBits.insert(bit).second, "shift-register output reused");
  };
  for (int i = 0; i < Cfg::WHEEL_COUNT; ++i) {
    addPin(Cfg::ESC_PINS[i], true);
    addPin(Cfg::STEER_PWM_PINS[i], true);
    addPin(Cfg::ENC_A_PINS[i], false);
    addPin(Cfg::ENC_B_PINS[i], false);
    addChannel(Cfg::ESC_CH[i]);
    addChannel(Cfg::STEER_CH[i]);
    addBit(Cfg::STEER_INA_BITS[i]);
    addBit(Cfg::STEER_INB_BITS[i]);
    check(Cfg::MOTOR_ORDERS[i] >= 0 && Cfg::MOTOR_ORDERS[i] < Cfg::WHEEL_COUNT,
          "wheel maps to a nonexistent physical module");
    check(moduleOrder.insert(Cfg::MOTOR_ORDERS[i]).second,
          "two logical wheels map to the same physical module");
    check(Cfg::COUNTS_PER_REV[i] > 0, "encoder resolution must be positive");
    check(std::abs(Cfg::ENC_DIR[i]) == 1, "encoder direction must be +1 or -1");
    check(std::abs(Cfg::STEER_MOTOR_DIR[i]) == 1,
          "steering direction must be +1 or -1");
  }
  addPin(Cfg::CONVEYOR_PWM_PIN, true);
  addPin(Cfg::ARM_PWM_PIN, true);
  addPin(Cfg::SR_SCLK, true);
  addPin(Cfg::SR_MOSI, true);
  addPin(Cfg::SR_LATCH, true);
  check(Cfg::SR_OE >= -1, "use -1 to disable output-enable GPIO");
  if (Cfg::SR_OE >= 0) addPin(Cfg::SR_OE, true);
  addChannel(Cfg::CONVEYOR_CH);
  addChannel(Cfg::ARM_CH);
  const int valveBits[] = {Cfg::BIT_RAISE, Cfg::BIT_EXTEND, Cfg::BIT_GRAB,
    Cfg::BIT_WLIFT, Cfg::BIT_WTILT, Cfg::BIT_WGRAB1, Cfg::BIT_WGRAB2};
  for (int bit : valveBits) {
    check(bit >= 0 && bit < 8, "valve must fit in the command's eight-bit mask");
    addBit(bit);
  }
  addBit(Cfg::BIT_CONVEYOR_A);
  addBit(Cfg::BIT_CONVEYOR_B);
  addBit(Cfg::BIT_ARM_A);
  addBit(Cfg::BIT_ARM_B);
  check(Cfg::ESC_MIN_US > 0 && Cfg::ESC_MIN_US < Cfg::ESC_MAX_US,
        "invalid ESC pulse limits");
  check(Cfg::MAX_SPEED >= 0 && Cfg::ESC_MIN_US + Cfg::MAX_SPEED <= Cfg::ESC_MAX_US,
        "drive speed exceeds ESC pulse range");
  check(Cfg::MIN_ACCEPTABLE_SPEED >= 0 && Cfg::MIN_ACCEPTABLE_SPEED <= Cfg::MAX_SPEED,
        "steering activation threshold exceeds drive speed");
  check(Cfg::CONTROL_PERIOD_MS > 0 && Cfg::CONTROLLER_TIMEOUT_MS > 0,
        "control period and controller timeout must be positive");
}
}

int main() {
  testSteeringTargets();
  testConfiguration();
  std::cout << "Passed " << checks << " steering and configuration checks.\n";
}
