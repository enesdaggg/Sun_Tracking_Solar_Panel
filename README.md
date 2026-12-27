# Sun tracking solar panel

English | [Türkçe](README.tr.md)

[![Build](https://github.com/enesdaggg/Sun_Tracking_Solar_Panel/actions/workflows/build.yml/badge.svg)](https://github.com/enesdaggg/Sun_Tracking_Solar_Panel/actions/workflows/build.yml)

STM32F4 firmware that turns a small solar panel toward the brightest light on two axes. Four light dependent resistors (LDRs) find the light, and two SG90 servos move the panel left/right and up/down.

<p align="center">
  <img src="docs/prototype.jpg" width="420" alt="Prototype: a solar panel on a two-servo mount, with the cross-shaped sensor divider beside it">
</p>

## How it works

The LDRs sit in the four quarters of a cross-shaped divider that moves with the panel. When the light comes from one side, the divider shades the sensors on the other side and their readings differ. When the panel faces the light, all four read about the same.

![The four sensors around the divider, and the shadow it casts when light comes from one side](docs/sensors.svg)

ADC1 scans the sensors continuously and DMA writes the results to a buffer. About every 40 ms the main loop takes a finished scan from the buffer, adds the readings up in pairs and moves each servo by at most one small step:

```mermaid
flowchart TD
    A[Read the four sensors] --> B{"Left and right differ<br/>by more than 240?"}
    B -- yes --> C[Step the left/right servo]
    B -- no --> D{"Top and bottom differ<br/>by more than 240?"}
    C --> D
    D -- yes --> E[Step the up/down servo]
    D -- no --> F[Wait 40 ms]
    E --> F
    F --> A
```

Smaller differences are ignored; otherwise the panel would keep twitching in even light. The servos stop at limits set in the code, and hold their position if the ADC stops delivering data.

TIM2 generates the 50 Hz servo signal. It counts at 3 MHz, so 3 timer ticks are 1 µs of pulse width.

## Hardware

- STM32F407G-DISC1 (STM32F4DISCOVERY) board
- 2 × SG90 servo
- 4 × LDR
- 4 × 10 kΩ resistor
- Solar panel; the original build used a 4.2 V, 100 mA one

![Wiring diagram: four LDR dividers on the ADC pins and two servos on the PWM pins](docs/wiring.svg)

| Pin | Peripheral | Connected to |
| --- | --- | --- |
| PB0 | ADC1_IN8 | Top left LDR |
| PB1 | ADC1_IN9 | Bottom left LDR |
| PC1 | ADC1_IN11 | Bottom right LDR |
| PC2 | ADC1_IN12 | Top right LDR |
| PA15 | TIM2_CH1 | Left/right servo signal |
| PA1 | TIM2_CH2 | Up/down servo signal |

Each LDR goes to ground and its 10 kΩ resistor goes to the supply, so a reading drops as the light gets brighter.

Before you wire it up:

- The original build powered the LDR dividers from 5 V. The STM32F407 pins are not 5 V tolerant in analog mode, so the diagram uses the board's 3V pin. The original firmware was only run with the 5 V dividers. At 3 V the differences are smaller and `SUN_TRACKER_DEADBAND` may need to go down.
- Two servos can draw more current than a USB port supplies. If the board resets when they move, give them their own 5 V supply and connect its ground to the board.

## Building

### STM32CubeIDE

Choose File > Import > Existing Projects into Workspace, select the repository folder, then build and run. The peripheral setup is in `SunTrackingSolarPanel.ioc`.

### CMake

You need CMake 3.22 or later, Ninja and the Arm GNU toolchain (`arm-none-eabi-gcc`) on your `PATH`.

```sh
cmake --preset release
cmake --build --preset release
```

To flash the board with STM32CubeProgrammer:

```sh
STM32_Programmer_CLI -c port=SWD -w build/release/SunTrackingSolarPanel.elf -rst
```

## Tuning

The start positions, limits, step sizes and dead band are in [`Core/Inc/sun_tracker.h`](Core/Inc/sun_tracker.h). The servo limits were set for the original panel mount. Check them against yours before powering the servos, because a servo pushing against an end stop can be damaged.

If an axis turns away from the light, its servo is mounted the other way round. Swap the two sensor pairs for that axis.

The firmware prints the sensor readings and servo positions over SWO. To see them in STM32CubeIDE, enable Serial Wire Viewer in the debug configuration with a 168 MHz core clock, then turn on port 0 in the SWV ITM Data Console.

## Tests

The tracking logic in `Core/Src/sun_tracker.c` does not use the HAL, so its tests run on a PC:

```sh
cmake -S tests -B build/tests -G Ninja
cmake --build build/tests
ctest --test-dir build/tests --output-on-failure
```

## Repository layout

```
Core/       Application code and CubeMX-generated setup
Drivers/    ST HAL and CMSIS
cmake/      Toolchain file for the CMake build
docs/       Photo and diagrams
tests/      PC tests for the tracking logic
```

## License

The [MIT license](LICENSE) covers the original work in this repository: the tracking module, the tests, the CMake and CI files, the documentation, and the code between the `USER CODE` markers in the CubeMX-generated files.

The rest of the generated files in `Core/`, the startup file and the linker scripts are copyright STMicroelectronics, under the notices at the top of each file. The license files in `Drivers/` apply to the ST HAL and CMSIS.
