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

<p align="center"><a href="README.md">English</a> | 简体中文</p>

# FuxiCamera

在 iOS 上驱动手机的四颗摄像头，由芯片的相机硬件完成预览、拍照与录像。

本仓库属于 [UniXNU](https://github.com/UniXNU/UniXNU)。要为设备构建系统，请从那里开始。

## 硬件

系统为 iOS 27.0.1，设备为 fuxi（Xiaomi 13），图像处理器为 SM8550 的 Titan 780。

| 摄像头（流编号） | 传感器 | 模式 |
| --- | --- | --- |
| 后置广角（0） | Sony IMX800，AK7314 对焦，BU24721 OIS | 4096x3072 30 fps，4384x2464 30 与 60 fps，1920x1080 120 与 240 fps，8192x6144 拍照 |
| 前置（1） | OmniVision OV32C | 3264x2448 30 fps，3264x1836 30 fps，1280x720 60 与 120 fps |
| 后置超广角（2） | OmniVision OV13B10 | 4000x3000 30 fps，4000x2252 30 fps，2000x1500 60 fps |
| 后置长焦（3） | Samsung S5K3K1，AK7314 对焦，BU24721 或 BU24618 OIS | 3648x2736 30 fps，3648x2052 30 与 60 fps |

## 功能

- 提供 `AppleH16CamIn` 服务，iOS 相机框架可直接打开这些摄像头。
- 图像由硬件直接写入 iOS 的 surface，包括 10 位格式。
- 曝光、白平衡，以及相位与反差自动对焦，支持触摸与人脸区域。
- 光学防抖，并为电子防抖提供陀螺仪数据。
- 通过 [QcomPmicFlash](https://github.com/UniXNU/QcomPmicFlash) 使用闪光灯与手电筒。

## 在构建中使用

```xml
<project name="FuxiCamera" path="external/drivers/FuxiCamera" remote="unixnu" revision="<commit>" />
```

源码在组件目录中没有条目。设备仓库的 `scripts/build-fuxi-camera.py` 与 `scripts/build-fuxi-touch-hid-27.py` 负责编译，`package/CameraProbe.cpp` 启动驱动。

| 板级提供 | 用途 |
| --- | --- |
| 调用 `qcom_camera_probe()` 与 `fuxi_apple_h16_camin_start()` | 启动 |
| 设备树中的 `/arm-io/isp` | 向 iOS 表明摄像头存在 |
| `fuxi_cam_load_icp_pil()`、`fuxi_cam_shutdown_icp_pil()` | 加载已签名的 `CAMERA_ICP.mbn` |
| `fuxi_mm_rail_get()`、`fuxi_mm_rail_put()`、`fuxi_camera_set_bw()` | 供电与总线带宽 |
| `armcpu_spi_attach()`、`sm8550_apps_smmu_lock()` | 中断与 SMMU 访问 |
| `qcom_qsh_gyro_camera_demand()`、`qcom_qsh_gyro_read_window()` | 陀螺仪，来自 QcomQshSensors |

## 选项

| 启动参数 | 取值 | 默认 | 作用 |
| --- | --- | --- | --- |
| `h16-plat` | `0x61`、`0x63` 等 | `0x63` | 向 iOS 报告的平台编号。fuxi 使用带长焦的 `0x61`。`camPlatform` 是该参数的另一名称 |
| `h16-tele` | `0`、`1` | 由平台决定 | 强制关闭或开启长焦 |
| `cam-jpeg` | `0`、`1` | `0` | 由相机硬件编码 JPEG |
| `cam`、`cam-h16`、`cam-uvc` | `0`、`1` | `1`、`1`、`0` | 位于 `CameraProbe.cpp`：驱动、iOS 服务、虚拟 USB 摄像头 |

仅 root 可用的 `sysctl hw.fuxi_cam_dbg` 把命令传给 `qcom_camera_dbg_cmd()`，在调试 shell 中对应 `camdbg`。

| 命令 | 结果 |
| --- | --- |
| 无 | 供电状态与帧计数 |
| `ae [流]`、`af [流]`、`lsc [流]` | 曝光、对焦、白平衡与镜头阴影 |
| `af <流> <dac>`、`af <流> auto` | 固定镜头位置、恢复自动对焦 |
| `tele auto`、`tele never`、`tele always` | 3 倍变焦起建议 iOS 使用的镜头 |
| `iq [标志]`、`jpeg [0 或 1]`、`rail` | 图像处理级与耗时、JPEG 编码器、供电 |

## 源码

| 路径 | 内容 |
| --- | --- |
| `kernel/FuxiAppleH16CamIn.cpp`、`src/FuxiAppleH16Abi.c` | iOS 服务及其协议 |
| `kernel/QcomCameraDarwin.cpp` | 内存、中断、线程、调试命令 |
| `src/QcomCamPipeline.c` | 流与帧 |
| `src/QcomCamSensor.c`、`src/QcomCamFocus.c` | 传感器、镜头、OIS、模组 EEPROM |
| `src/QcomCamIfe780.c`、`src/QcomCamIpeBps.c`、`src/QcomCamIcpHfi.c` | 图像处理各级及其固件 |
| `src/QcomCamIsp.c` | 曝光与白平衡 |

## 检查

`./tools/check.sh` 先运行主机测试，再按内核选项编译并检查各段大小。段大小检查对 `QcomCameraDarwin.cpp` 报错，原因是其中的重放表位于 `__TEXT,__const`。

## 限制

- 缺少 ICP 固件，或帧率达到 120 fps 及以上时，由第一级图像处理直接写出帧，不使用后一级的降噪与锐化。
- 标定数据来自各摄像头模组的 EEPROM，只对应一台手机。
- H16 服务对应 iOS 构建 `24A446`。

## 许可证

带 SPDX 头的文件为 BSD-2-Clause-Patent，其余文件未写明许可证。
