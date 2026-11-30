# Contributing to Robocon-2027

R1 is an ESP32-WROOM-32 swerve-drive robot. Contributions to firmware,
wiring documentation, and tests are welcome. Start with the [README](README.md)
and [wiring guide](r1-main/WIRING.md) to understand the current hardware.

## Set up a checkout

1. Fork the repository on GitHub, then clone your fork:

   ```sh
   git clone https://github.com/YOUR_USERNAME/Robocon-2027.git
   cd Robocon-2027
   git switch -c your-change
   ```

2. For firmware work, install the Bluepad32 ESP32 board package and select its
   **ESP32 Dev Module**, following [Building and flashing](README.md#building-and-flashing).
3. For native tests, install a C++11 compiler (`g++` or `clang++`) and a POSIX
   shell. An ESP32, Arduino IDE, and Bluetooth controller are not needed to run
   these tests.

## Run the checks

From the repository root:

```sh
sh scripts/test-native.sh
git diff --check
```

To select a different compiler:

```sh
CXX=clang++ sh scripts/test-native.sh
```

The script builds in a temporary directory and removes its output on exit.
It treats compiler warnings as errors. The GitHub Actions workflow runs the
same command for pushes and pull requests.

The tests exercise the actual `Steering::nearestTarget()` helper used by the
sketch: wraparound, positive and negative multi-turn positions, half-turn
ties, and different encoder resolutions. Configuration checks detect GPIO,
LEDC-channel, shift-register-bit, and wheel-mapping conflicts.

These are native logic tests. They do not compile the full ESP32 sketch or
verify Bluetooth, the hardware pulse counter, LEDC timing, electrical wiring,
or mechanical behavior. Compile `r1-main/r1-main.ino` with the Bluepad32 board
package for firmware changes, and report the package version and result in
your pull request. The wrappers include Arduino-ESP32 3.x code paths, but
those paths are not validated by the native tests.

## Make a focused change

- Keep pin assignments and tuning values in `r1-main/config.h`.
- Keep actuator output writes in the control task; pass commands through
  `Shared::publish()` instead of writing outputs from the gamepad loop.
- Add a regression test when changing hardware-independent steering behavior.
- Update `README.md`, `config.h`, and `WIRING.md` together when changing wiring.
- Include only code and assets you have permission to contribute, and retain
  attribution and notices for third-party material.

Useful starting points include reproducing a reported build problem,
clarifying a wiring step, and adding a steering regression case. Please
describe a larger hardware or control change in an issue before implementing it.

## Report a problem

Use the bug-report form and include the commit, ESP32 module, board-package
version, gamepad model, reproduction steps, and expected versus observed
behavior. Copy serial output as text and remove private information. For
wiring problems, include the relevant GPIOs and driver/encoder part numbers.

## Open a pull request

Explain the problem, the resulting behavior, and how you checked it. Distinguish
native tests, firmware compilation, and tests on a physical robot; mark any
check you could not run. If testing hardware, start with drive power isolated
and the robot supported, following the README's bring-up sequence. Document
the effect of changes to controller timeout, steering recentering, and valve
state retention.

Contributions are made under the repository's [MIT license](LICENSE).
Be respectful and keep feedback specific to the work.
