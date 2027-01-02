<p align="center">
  <a href="https://github.com/UniXNU/UniXNU">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/UniXNU/UniXNU/main/assets/logo-dark.svg">
      <img alt="UniXNU" src="https://raw.githubusercontent.com/UniXNU/UniXNU/main/assets/logo-light.svg" width="160">
    </picture>
  </a>
</p>

<p align="center">
  <a href="https://unixnu.com"><img alt="Documentation" src="https://img.shields.io/badge/docs-unixnu.com-2A5BD7?logo=readthedocs&logoColor=white"></a>
  <a href="https://t.me/unixnu"><img alt="Telegram" src="https://img.shields.io/badge/Telegram-@unixnu-26A5E4?logo=telegram&logoColor=white"></a>
  <a href="https://discord.gg/n6qdhfYPnP"><img alt="Discord" src="https://img.shields.io/badge/Discord-join-5865F2?logo=discord&logoColor=white"></a>
  <a href="https://github.com/UniXNU/UniXNU"><img alt="Start here" src="https://img.shields.io/badge/start%20here-UniXNU%2FUniXNU-111111?logo=github&logoColor=white"></a>
</p>

<p align="center">English | <a href="README.zh-CN.md">简体中文</a></p>

# FuxiCamera

Runs the four cameras of the phone on iOS: preview, photo and video through the camera hardware of the chip.

Part of [UniXNU](https://github.com/UniXNU/UniXNU). To build a system for a device, start there.

## Hardware

The system is iOS 27.0.1, the device is fuxi (Xiaomi 13), and the image processor is Titan 780 in the SM8550.

| Camera (stream) | Sensor | Modes |
| --- | --- | --- |
| Rear wide (0) | Sony IMX800, AK7314 focus, BU24721 OIS | 4096x3072 30 fps, 4384x2464 30 and 60 fps, 1920x1080 120 and 240 fps, 8192x6144 photo |
| Front (1) | OmniVision OV32C | 3264x2448 30 fps, 3264x1836 30 fps, 1280x720 60 and 120 fps |
| Rear ultra wide (2) | OmniVision OV13B10 | 4000x3000 30 fps, 4000x2252 30 fps, 2000x1500 60 fps |
| Rear telephoto (3) | Samsung S5K3K1, AK7314 focus, BU24721 or BU24618 OIS | 3648x2736 30 fps, 3648x2052 30 and 60 fps |

## What works

- An `AppleH16CamIn` service, so the camera stack of iOS opens the cameras as its own.
- Images written by the hardware straight into the surfaces of iOS, including 10-bit formats.
- Exposure, white balance, and phase and contrast autofocus with touch and face areas.
- Optical stabilisation, and gyroscope data for electronic stabilisation.
- Flash and torch through [QcomPmicFlash](https://github.com/UniXNU/QcomPmicFlash).

## Use in a build

```xml
<project name="FuxiCamera" path="external/drivers/FuxiCamera" remote="unixnu" revision="<commit>" />
```

The sources have no entry in the component catalog. In the device repository, `scripts/build-fuxi-camera.py` and `scripts/build-fuxi-touch-hid-27.py` compile them, and `package/CameraProbe.cpp` starts the driver.

| The board provides | Purpose |
| --- | --- |
| Calls to `qcom_camera_probe()` and `fuxi_apple_h16_camin_start()` | Start |
| `/arm-io/isp` in the device tree | Camera presence for iOS |
| `fuxi_cam_load_icp_pil()`, `fuxi_cam_shutdown_icp_pil()` | Loads the signed `CAMERA_ICP.mbn` |
| `fuxi_mm_rail_get()`, `fuxi_mm_rail_put()`, `fuxi_camera_set_bw()` | Power rails and bus bandwidth |
| `armcpu_spi_attach()`, `sm8550_apps_smmu_lock()` | Interrupts, SMMU access |
| `qcom_qsh_gyro_camera_demand()`, `qcom_qsh_gyro_read_window()` | Gyroscope, from QcomQshSensors |

## Options

| Boot argument | Values | Default | Effect |
| --- | --- | --- | --- |
| `h16-plat` | `0x61`, `0x63` and others | `0x63` | Platform number shown to iOS. fuxi uses `0x61`, which has a telephoto. `camPlatform` is the second name |
| `h16-tele` | `0`, `1` | by platform | Forces the telephoto off or on |
| `cam-jpeg` | `0`, `1` | `0` | JPEG encoding in the camera hardware |
| `cam`, `cam-h16`, `cam-uvc` | `0`, `1` | `1`, `1`, `0` | In `CameraProbe.cpp`: the driver, the iOS service, a virtual USB camera |

The root-only `sysctl hw.fuxi_cam_dbg` passes a command to `qcom_camera_dbg_cmd()`. In the debug shell it is `camdbg`.

| Command | Result |
| --- | --- |
| none | Power state and frame counters |
| `ae [stream]`, `af [stream]`, `lsc [stream]` | Exposure, focus, and white balance with lens shading |
| `af <stream> <dac>`, `af <stream> auto` | Holds the lens, returns to autofocus |
| `tele auto`, `tele never`, `tele always` | Lens advised to iOS from 3x zoom |
| `iq [flags]`, `jpeg [0 or 1]`, `rail` | Image stages and timing, JPEG encoder, supplies |

## Source

| Path | Contents |
| --- | --- |
| `kernel/FuxiAppleH16CamIn.cpp`, `src/FuxiAppleH16Abi.c` | iOS service and its protocol |
| `kernel/QcomCameraDarwin.cpp` | Memory, interrupts, threads, debug commands |
| `src/QcomCamPipeline.c` | Streams and frames |
| `src/QcomCamSensor.c`, `src/QcomCamFocus.c` | Sensors, lens, OIS, module EEPROM |
| `src/QcomCamIfe780.c`, `src/QcomCamIpeBps.c`, `src/QcomCamIcpHfi.c` | Image processor stages and their firmware |
| `src/QcomCamIsp.c` | Exposure and white balance |

## Checks

`./tools/check.sh` runs the host tests, then compiles for the kernel and checks the section sizes. The size check reports an error for `QcomCameraDarwin.cpp`, whose replay tables are in `__TEXT,__const`.

## Limits

- Without the ICP firmware, and at 120 fps or more, the first image stage writes the frames directly. The later stage with noise reduction and sharpening is not used.
- The calibration comes from the EEPROM of each camera module. It belongs to one phone.
- The H16 service matches iOS build `24A446`.

## License

Files with an SPDX header are BSD-2-Clause-Patent. The other files name no license.
