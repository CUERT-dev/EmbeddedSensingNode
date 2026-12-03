# LIS2MDL magnetometer bring-up

This branch targets **NUCLEO-G431RB / STM32G431RBT6**, matching the existing
project and the ASM330LHH branch. The shared PDF instead names G431KB; confirm
the board printed on your hardware before flashing. The PDF's `LTS2MDLTR` appears
to be a typo for `LIS2MDLTR`; this implementation requires an actual LIS2MDL
(`WHO_AM_I` register 0x4F must return 0x40).

## Wiring

### Current fast configuration with external pull-ups

Keep the two external **5 kohm pull-ups** connected from SDA and SCL to 3V3.
Internal GPIO pull-ups are disabled and the former C USER CODE override has
been removed. The peripheral configuration is saved in the `.ioc` and was
regenerated with CubeMX; no manual configuration is required.

I2C1 uses fast mode with nominal 400 kHz timing `0x00600812` at the 16 MHz HSI
kernel clock, analog filter enabled and digital filter zero. The timing uses
300 ns rise and 100 ns fall assumptions; actual signal edges have not been
measured with an oscilloscope. This is a bench-validated configuration, not a
claim that the bus meets all timing margins with every cable or capacitance.
1 MHz was not selected because the 5 kohm pull-ups and unknown wiring
capacitance do not establish the tighter rise-time requirement for that mode.

The sensor's output data rate is now **100 Hz**, its maximum selectable ODR.
The ODR is set in the component driver, not the `.ioc` (CubeMX configures the
STM32 peripheral, not the external LIS2MDL registers). The application polls
with a 1 ms delay. Sensor sampling remains at 100 Hz; the longer human-readable
serial/SWV output is limited to 20 Hz at 115200 baud.

An earlier temporary 10 kHz/internal-pull-up configuration produced live
readings before external resistors were available; it is no longer active.

The user confirmed the adapter is **STEVAL-MKI181V1**. Its official schematic
shows separate VDD and VDD_IO header pins and no SDA/SCL pull-up resistors.
For this adapter, wire the following header pins (use the board markings to
identify pin 1; do not infer header orientation from this table):

| STEVAL-MKI181V1 header pin | Signal | Nucleo connection |
| --- | --- | --- |
| JP1 pin 1 | VDD | 3V3 |
| JP1 pin 2 | VDD_IO | 3V3 |
| JP2 pin 1 | GND | GND |
| JP2 pin 9 | SDA | PB9 / D14, plus an external 5 kohm pull-up to 3V3 |
| JP2 pin 8 | SCL | PB8 / D15, plus an external 5 kohm pull-up to 3V3 |
| JP2 pin 7 | CS | 3V3 |
| JP2 pin 3 | DRDY | Leave unconnected |

Powering VDD alone does not power VDD_IO on this adapter. Add both pull-ups
externally unless they already exist elsewhere on the connected bus.
Source: [ST adapter schematic](https://www.st.com/resource/en/schematic_pack/steval-mki181v1_schematic.pdf).

| LIS2MDL signal | NUCLEO-G431RB connection |
| --- | --- |
| VDD and VDD_IO (or suitable breakout supply input) | 3V3 |
| GND | GND |
| SCL / SPC | PB8, Arduino D15 / SCL |
| SDA / SDI | PB9, Arduino D14 / SDA |
| CS | 3V3 / VDD_IO to select I2C |
| INT / DRDY | Not connected for polling |

SDA and SCL require external pull-ups to 3V3, typically 4.7 kohm for short
bench wires, unless the breakout already provides them. Check the breakout's
schematic; the bare sensor needs its datasheet's supply decoupling and C1
capacitor. This setup does not use SPI. It leaves the ASM branch's SPI2 pins
PB13/PB14/PB15 and PB5 chip select available, but does not merge that branch.

## Settings already saved in EmbeddedSensingNode.ioc

Open the `.ioc` from this repository. No manual configuration is required for
the assumed wiring above. These settings were loaded and regenerated with the
installed STM32CubeMX 6.18.1 and STM32CubeG4 1.6.3:

| CubeMX setting | Saved value |
| --- | --- |
| Board / MCU | NUCLEO-G431RB / STM32G431RBT6 |
| Connectivity > I2C1 | I2C fast mode, nominal 400 kHz |
| SCL / SDA | PB8-BOOT0 / PB9, AF4 open drain, no internal pull; external 5 kohm pull-ups |
| Clock Configuration > I2C1 clock source | HSI, 16 MHz |
| I2C1 timing | Custom timing enabled, 0x00600812; rise 300 ns, fall 100 ns |
| Addressing | 7 bit, own address 0, no dual/general-call addressing |
| Filters | Analog enabled, digital filter 0 |
| DMA / I2C interrupts | Not used |
| Project Manager > Code Generator | Separate peripheral .c/.h files; keep user code |
| Board virtual COM | Enabled, PA2/PA3, LPUART1 via BSP COM1 |

The I2C timing is paired with the 16 MHz HSI kernel clock; do not reuse it with
a 170 MHz I2C kernel clock. The CPU remains at its existing 170 MHz setting.
Serial is initialized by the board BSP at 115200, 8 data bits, no parity,
1 stop bit, no flow control. Do not add a second LPUART1 initializer.

Generated `Core/Src/i2c.c` owns I2C initialization and GPIO/clock setup;
`gpio.c` owns the general GPIO initialization. The needed I2C HAL files were
copied from the installed matching firmware package. No vendor source was edited.

## Driver and application

- `Components/LIS2MDL/lis2mdl_reg.c/.h`: ST's official register driver, pinned to
  commit `fd338ca6b45d033a6fd8d7d60624fdfa8bd2176f`, with its BSD license.
- `Components/LIS2MDL/lis2mdl.c/.h`: STM32 HAL I2C adapter and small device API.
  Checks identity, performs a bounded software reset, enables block data update,
  high resolution, temperature compensation, offset cancellation, and continuous
  100 Hz measurement. Multi-byte transfers set the I2C auto-increment bit.
- `bsp/magnetometer_monitor.c/.h`: serial output and retry behavior. Reconnects
  after an initialization error, bus error, or one second without fresh data.
- `Core/Src/main.c`: calls `MagnetometerMonitor_Init` once after BSP COM startup,
  then `MagnetometerMonitor_Process` and a 1 ms delay in the loop. The added
  application code is in CubeMX USER CODE sections.

`LIS2MDL_Read` returns HAL_OK for a new sample, HAL_BUSY when no sample is ready,
and HAL_ERROR for invalid arguments, an uninitialized device, or an I2C error.
It leaves the caller's sample unchanged unless a complete read succeeds.
Each sample contains signed raw counts and integer nanotesla, using the nominal
150 nT/count sensitivity. Hard/soft iron correction support is now included. The coefficient header is
initially disabled; angles remain uncalibrated until an actual rotation capture
passes the fitting checks. A fitted correction still requires a known-turn check.

## Angles and total field strength

The serial/SWV output now adds three fields without adding application logic
to `main.c`:

```text
LIS2MDL X=-59850 Y=65550 Z=-50400 nT YawMag=227.6deg FieldTilt=-29.6deg FieldStrength=102.1uT Cal=UNCALIBRATED
```

This line illustrates the format; it is not a new live capture.

| Field | Definition | Interpretation |
| --- | --- | --- |
| YawMag | atan2(-Y, X), normalized into [0, 360) degrees | Uncalibrated level-board magnetic heading estimate, assuming sensor +X forward, +Y right and +Z down |
| FieldTilt | atan2(Z, sqrt(X*X + Y*Y)) in degrees | Magnetic field angle relative to the sensor XY plane, positive toward sensor +Z; not board pitch or roll |
| FieldStrength | sqrt(X*X + Y*Y + Z*Z) / 1000 | Total magnetic field in microtesla |

Keep the board level when interpreting YawMag as a compass direction. The sensor
axes must be mapped to the stated body axes for that interpretation; no
installation-specific remapping is assumed by the driver. The correction header starts with state 0 (disabled). No declination correction
or tilt compensation is applied, even after magnetic calibration.
The 0.1-degree display precision is not a claim of 0.1-degree accuracy. Nearby
metal, magnets, and current-carrying wiring can change the measured field.
An accelerometer is needed to estimate pitch/roll and compensate heading for
tilt; a magnetometer alone does not determine full 3D attitude.

YawMag is shown as NA for an exactly zero corrected XY field, and FieldTilt
is NA for an exactly
zero XYZ field. A very small horizontal field also makes heading poorly
conditioned, even when a numeric angle can be calculated. The calculations
use floating-point math internally but integer formatting for serial output.
Host tests cover the four compass quadrants, zero and vertical fields,
positive/negative inclination, normalization and serial formatting.

Angle-output firmware was built, host-tested, flashed and verified on
2026-12-03. The user's active VS Code serial monitor already owned COM4, so a
second live capture could not be opened; live angle output remains for the
user to confirm in that existing terminal.

## Build and serial monitor

From the repository root:

```powershell
cmake --preset release
cmake --build --preset release
```

Outputs: `build/sensing.elf`, `build/sensing.bin`, `build/sensing.map`.
Flash `sensing.elf` with STM32CubeProgrammer or the existing OpenOCD script.
Connect the Nucleo's ST-LINK USB port, open its virtual COM port in your serial
monitor, and select **115200 / 8N1 / no flow control**. Press reset after opening
the monitor to see the startup message. Successful output looks like:

```text
LIS2MDL ready: 100 Hz; X,Y,Z in nT (1000 nT = 1 uT)
LIS2MDL X=12000 Y=-34500 Z=48000 nT
```

Numbers above are examples. Rotate the sensor and verify that the readings
change. If initialization fails, check the sensor part, common ground, CS high,
PB8/PB9 wiring, pull-ups, and 7-bit address 0x1E (STM32 HAL address 0x3C).

The `.ioc` and generated code are already saved. You do not need to regenerate
just to build or test this branch. If you regenerate later, retain/review the
team's top-level CMakeLists.txt and presets: CubeMX can replace those files.
The top-level CMake additions include the component, monitor, generated GPIO/I2C
sources, and I2C HAL sources. Keep the repository's lowercase `drivers` paths for
Linux CI; CubeMX normally emits uppercase `Drivers` paths on Windows.

## Verification and setup audit

The release firmware builds with warnings treated as errors. Host tests cover
identity rejection, bounded reset failure, configuration failure, signed axis
limits, unit conversion, auto-increment, no-data behavior, read errors, serial
formatting, stale-data detection, and reconnecting. CI includes these tests and
format checks for the new component code; ST register sources are excluded from
formatting so their upstream formatting and notices remain intact.

Run the host tests on Linux/WSL:

```sh
mkdir -p build
gcc -std=c11 -Wall -Wextra -Werror -Itests/lis2mdl -IComponents/LIS2MDL -Ibsp \
  tests/lis2mdl/test_lis2mdl.c Components/LIS2MDL/lis2mdl.c \
  Components/LIS2MDL/lis2mdl_reg.c bsp/magnetometer_monitor.c -lm -o build/test_lis2mdl
./build/test_lis2mdl
```

Local audit on 2026-12-03:

| Tool | Result |
| --- | --- |
| Git | 2.54.0, on PATH |
| Arm GNU | 12.2.1, on PATH; firmware build succeeds |
| CMake | 4.3.3, on PATH |
| Ninja | 1.13.2, on PATH |
| CubeMX | 6.18.1 installed; project regeneration checked |
| STM32CubeG4 | 1.6.3 installed |
| clang-format | 14.0.0 bundled with Arduino IDE; not on PATH |
| OpenOCD | 0.12.0 development build bundled with CubeIDE; not on PATH |
| STM32CubeProgrammer | CLI installed |
| GitHub CLI (`gh`) | Not found on PATH |
| WSL Ubuntu 24.04 | GCC available; host tests run here |
| Serial hardware | NUCLEO-G431RB detected on COM4; 115200 baud serial output verified |

Existing executables usable without reinstalling:

```text
C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\clang-format.exe
C:\ST\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.openocd.win32_2.4.400.202601091506\tools\bin\openocd.exe
C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe
```

Add the first two parent folders to your user PATH if you want the guide's short
commands to work in new terminals. GitHub CLI is useful for PRs; it is not needed
to compile or view serial readings. No commit, push, or PR was performed.

After the board was connected, STM32CubeProgrammer identified NUCLEO-G431RB,
STM32G43x/G44x device ID 0x468, 128 KB flash, and 3.30 V. The release ELF was
programmed, verified successfully, and the MCU reset. COM4 at 115200 baud showed
the expected repeating initialization error while the sensor was disconnected.
After VDD_IO was connected, actual magnetic sample output was verified. The
current firmware uses external 5 kohm pull-ups, nominal 400 kHz I2C and 100 Hz
magnetic sampling, as described above.

Fast-configuration verification on 2026-12-03: release build and host tests
passed, programming verified successfully, and a fresh COM4 capture contained
1020 complete sample lines in 10.028 seconds (approximately 100 Hz), with zero
failure/timeout/retry messages. MCU readback confirmed I2C1 TIMINGR=0x00600812
and GPIOB PB8/PB9 internal pull-ups disabled. The raw serial capture is in
`build/lis2mdl-400khz-100hz-serial.txt` (local build output, excluded from Git).

References: [ST LIS2MDL register driver](https://github.com/STMicroelectronics/lis2mdl-pid/tree/fd338ca6b45d033a6fd8d7d60624fdfa8bd2176f),
[ST LIS2MDL datasheet](https://www.st.com/resource/en/datasheet/lis2mdl.pdf).


## Calibrating the physical sensor

The active output names are `YawMag`, `FieldTilt`, `FieldStrength`, and `Cal`.
`YawMag` is a level-board magnetic yaw estimate, not true-north yaw.
`FieldTilt` describes the magnetic vector relative to sensor XY, not pitch/roll.
Raw X/Y/Z stay uncorrected for calibration capture; the reported angles and
strength use the correction if one is enabled.

A 90-degree level turn yielding only a 14-degree heading change is not a
validated compass. A constant declination or mounting-yaw correction cannot
repair that compressed angular response. Check tilt, local magnetic sources,
and collect a full 3D rotation dataset before estimating offsets and distortion.
The hardware's internal offset-cancellation mode does not replace this external
hard/soft iron calibration.

1. Stop the existing VS Code serial monitor with Ctrl+C so COM4 is free.
2. Place the sensor away from laptop speakers, steel furniture, magnets, and
   changing currents. Keep its physical mounting and magnetic surroundings
   stable for calibration and subsequent use.
3. Record 60 seconds while slowly rotating through all orientations, including
   each of the six faces pointing up. Repeat those orientations throughout
   the recording so the final 15 seconds also provide useful validation data.

```powershell
./scripts/capture-magnetometer.ps1 -Port COM4 -Seconds 60
python scripts/calibrate_magnetometer.py build/magnetometer-calibration.csv `
  --header Components/LIS2MDL/lis2mdl_calibration.h
```

The fitting script needs NumPy. It estimates a three-axis offset and a full
symmetric correction matrix from the first 75% of the recording, with robust
outlier rejection. It checks orientation coverage, matrix conditioning, field
plausibility, and training residuals, then checks norm consistency on the held-out
last 25%. Failed checks do not write a new coefficient header. Always check
its exit status before building or flashing.

The correction preserves nominal overall sensitivity (matrix determinant one).
It does not independently determine the absolute Earth-field magnitude, true
north, or sensor-to-body mounting rotation. Sphere-fit quality alone does not
prove heading accuracy.

If accepted, the script writes `build/magnetometer-calibration.json` and the
coefficient header. Reformat the header with the project's clang-format, build,
and flash. Output then says `Cal=FITTED_NEEDS_TURN_TEST`. The header survives
CubeMX regeneration because it is under Components; calibration is not a CubeMX
peripheral setting. Coefficients apply to that sensor and mounting environment.

Finally, keep the board level and verify several known 90-degree turns in both
directions and a full 360-degree turn. Use wrapped angle differences, so crossing
359 to 0 is treated correctly. Only a physical reference test can confirm the
heading response. If it fails, investigate tilt/axis mapping or magnetic changes
rather than claiming a successful calibration from the sphere fit alone.
