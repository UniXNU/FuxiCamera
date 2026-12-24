# FuxiCamera

Pure-kernel Qualcomm SM8550 (Titan 780) camera subsystem driver for Xiaomi 13 (`fuxi`), grounded in `OS3.0.310.0.WMCCNXM` camera firmware and MiCode `fuxi-t-oss`.

- **Sensors & Modes**: IMX800 (rear wide 50MP, CSIPHY2 3-trio C-PHY: 4384×2464@30/60, 4096×3072@30), OV13B10 (rear ultrawide 12MP, CSIPHY0: 2000×1500@60, 4000×2252@30, 4000×3000@30), S5K3K1 (rear 3.2× tele 10MP, CSIPHY1: 3648×2052@30/60, 3648×2736@30), OV32C (front 32MP, CSIPHY4 + AON CCI: 3264×1836@30, 3264×2448@30, 1280×720@60).
- **Focus, OIS & EEPROM**: AK7314 closed-loop Hall VCM (`0x0C`), Rohm BU24721 / BU24618 safe OIS centering & mode control (`0x3E`, never flashes NVM), Xiaomi 13 EEPROM calibration parser/reader (`0x51`/`0x50`/`0x54`: Module `[0x00..0x24]`, AF `[0x27..0x43]`, AWB `[0x47..0x51]`, 17×13 LSC mesh `[0x60..0x74D]`), and integer RAW10 center-ROI CDAF autofocus + manual focus DAC override.
- **Hardware AE & Anti-Banding**: Exact `com.qti.sensor.fuxi_*.so` `RealToRegisterGain` register formulas for all 4 sensors + closed-loop 50Hz/60Hz anti-banding AE strictly clamped to `frame_length_lines - exposure_margin` for smooth 30/60 FPS viewfinder and video recording.
- **Chromatix Color Pipeline (`-mgeneral-regs-only`, 100% integer)**: Per-sensor 10-bit black level (`bls12_ife_v2`/`demuxblklevel14_ife_v2`), optional 17×13 bilinear EEPROM LSC, 10-illuminant `refPtV1` AWB locus + EEPROM D50 ratio calibration, 5-CCT `cc14_ipe_v2` 3×3 CCM interpolation (exact row-sum = 1024), 257-knot `gamma15_ipe_v2` tone curves, and BT.601 (`cst12_ife`) / BT.709 NV12, YUY2, and BGRA32 outputs.
- **Flash Sync**: Optional weak `extern "C"` hooks into `UniXNU/QcomPmicFlash` (`qcom_pmic_flash_*`) for 90 mA/ch video torch / AF-assist pre-flash and 400 mA/ch CCT-blended 200 ms snapshot strobe (`camxoverridesettings.txt`).
- **Verification**: `./tools/check.sh`
