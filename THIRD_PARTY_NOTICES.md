# Third-party notices

This repository includes or adapts the following third-party components. They keep their own
licences; the root `LICENSE` (Apache-2.0) does not change their terms.

## Bundled in the firmware tree (`firmware/omnicar_f4/`)

| component | location | licence |
|-----------|----------|---------|
| STM32 CMSIS (core, DSP, device headers) | `Drivers/CMSIS/` | Apache-2.0 (`Drivers/CMSIS/LICENSE.txt`, `Drivers/CMSIS/DSP/ComputeLibrary/LICENSE.txt`) |
| STM32F4 HAL driver | `Drivers/STM32F4xx_HAL_Driver/` | STMicroelectronics; BSD-3-Clause unless a package licence applies (`Drivers/STM32F4xx_HAL_Driver/LICENSE.txt`) |
| ST STM32 USB Device Library (Core + CDC class), from STM32CubeF4 v1.28.3 | `Middlewares/ST/STM32_USB_Device_Library/` | ST "Ultimate Liberty" software licence (`LICENSE.md`) |

The board firmware (`Core/`, `USB_DEVICE/`, `gcc/`, `tests/`) is the project's own work, based
on the authors' `fullOrientationCar` firmware. The clock tree, BMI088 bring-up sequence and
board pin conventions follow DJI's public
[RoboMaster Development Board Type-C examples](https://github.com/RoboMaster/Development-Board-C-Examples);
no DJI source files are vendored here. DJI product manuals are not included in this repository.

## ROS 2 side (`ros2_ws/`)

* `omnicar_base`, `omnicar_bringup` — Apache-2.0 (this project).
* `launch/nav2_navigation.launch.py`, the Nav2 parameter layout and the behaviour-tree
  structure are adapted from [Navigation2](https://github.com/ros-planning/navigation2) /
  `nav2_bringup` (Apache-2.0); no Nav2 source code is vendored.
* Runtime dependencies (ROS 2 Humble packages, Livox ROS Driver 2, Livox-SDK2, ...) are
  installed separately and are not redistributed here.
