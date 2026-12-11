# LnlI2CSensors-macOS

Native macOS IOKit kernel extensions and menu bar companion app for **Intel Lunar Lake LPSS I2C** physical sensors and HID-over-I2C touchscreen, developed and verified on **H3C MegaBook 14** (Core Ultra 5 228V, macOS 26 Tahoe).

为 **Intel Lunar Lake LPSS I2C** 物理传感器（重力加速度计 + 环境光传感器）与 HID-over-I2C 电容触摸屏/主动笔打造的原生 macOS IOKit 内核驱动与菜单栏控制组件，在 **H3C MegaBook 14**（Core Ultra 5 228V，macOS 26 Tahoe）实机验证通过。

---

## 组件一览 / Components

| 目录 / Directory | 说明 / Description |
|---|---|
| `LnlI2CSensors/` | **`I2C2 (8086:a87a)`** 原生 IOKit kext：驱动 **Bosch BMI323** 16-bit 加速度计（支持 ACPI `ROTM` 旋转矩阵）与 **Capella/Vishay CM3218/CM32181** 环境光传感器；内置 **VirtualSMC 1.3.9** 原生 ALS 桥接（注册 `AL! / ALI0 / ALI1 / ALRV / ALV0 / ALV1 / LKSB / LKSS / MSLD` 并自动发布 `ACPI0008`，无需 SSDT 即可让 `AppleSMCLMU` + `corebrightnessd` 原生接管系统「自动调节亮度」）。 |
| `LnlI2CTouch/` | **`I2C4 (8086:a850)`** 原生 IOKit kext：驱动 **Goodix GXTP7386 (`0x27C6:0x0121`)** HID-over-I2C 10 点电容触控 + 4096 级压感/倾斜主动笔；支持 **iPad 风格单指惯性滚动 + 双击坐标吸附 + 延迟防误触 + Goodix 硬件 Confidence 防手掌误触**、四向屏幕旋转实时坐标同步，并零链接依赖对接 **`VoodooInput 1.1.6` → `AppleMultitouchDriver`** 实现 2–5 指原生触控板手势（与「系统设置 → 触控板」实时同步）。 |
| `MegaBookSensorsApp/` | 原生 macOS 菜单栏应用 **`MegaBookSensors.app`** + 旋转辅助 CLI `rotate_display`：支持重力自动旋转（走苹果原生 `SLSSetDisplayRotation` 并自动维持横竖屏 2× Retina HiDPI）、系统原生自动亮度联动、触摸屏启停 (`⌘T`)、iPad 单指滚动/鼠标拖拽热切换、原生 MT2 手势开关、中文分项驱动状态面板与开机自启。 |
| `overrides/` | 2880×1800 OLED 竖屏 2× Retina HiDPI @ 120 Hz 显示器覆盖配置示例（`DisplayVendorID-148f / DisplayProductID-1428`）。 |

---

## 核心特性 / Highlights

- **零 Lilu 依赖、纯 IOKit 驱动**：仅依赖标准 Apple KPI（`LnlI2CSensors` 仅声明 `VirtualSMC` 用于原生 ALS 键提交，`LnlI2CTouch` 通过 `LnlTouchMt2Nub` 动态匹配已加载的 `VoodooInput`，无链接期依赖）。
- **S0ix 低功耗睡眠友好**：两款驱动均完整实现 PCI `D3hot` 电源管理、休眠前下发传感器/触摸屏低功耗命令及 MT2 干净抬指复位，实测与 `S0ixStandby` 协同正常进入 `SLP_S0` 深度驻留（无阻塞、无报错）。
- **iPad 风格 + 原生多指混合触控**（`LnlI2CTouch`）：
  - **单指轻点**：左键点击；内置 `450 ms / 7.4 mm` 双击坐标吸附 + `6 ms` 真实按键间隔，窗口标题栏（含 Electron 应用）一次双击必中。
  - **单指直接滑动**：经 `VoodooInput` 合成恒定间距双指位移，享受 macOS 原生惯性滑行与回弹滚动（可通过 `debug.lnltouch.one_finger_scroll` 或菜单栏随时切回单指拖拽）。
  - **单指左键拖拽**：支持「按住停顿 ≥ 230 ms 再滑」或「轻点后 300 ms 内再按住滑 (Tap-and-Drag)」；原地长按 650 ms 呼出右键菜单。
  - **2–5 指原生手势**：双指捏合缩放、双指轻点右键、三/四指调度中心与切桌面、五指显示桌面/启动台，全部自动同步「系统设置 → 触控板」。
  - **主动触控笔**：始终保持原生精确左/右键书写与拖拽。
- **主机端单元测试**：`./test.sh` 提供 **66 项**宿主纯 C++ 单元测试（ACPI `_CRS` / `ROTM` / CM3218 / BMI323 / HID-over-I2C / 四向旋转 / 防误触 / 双击吸附 / iPad 单指滚动 / VoodooInput 1.1.6 ABI 偏移 `static_assert`）。

---

## 编译与测试 / Build & Test

### 1. 运行全部宿主单元测试（无需 MacKernelSDK）
```zsh
./test.sh
```

### 2. 编译内核驱动（需要 [MacKernelSDK](https://github.com/acidanthera/MacKernelSDK)）
```zsh
export MACKERNELSDK=/path/to/MacKernelSDK

python3 LnlI2CSensors/build.py
python3 LnlI2CTouch/build.py
```
编译产物分别位于 `LnlI2CSensors/out/LnlI2CSensors.kext` 与 `LnlI2CTouch/out/LnlI2CTouch.kext`。将它们放入 OpenCore `EFI/OC/Kexts/` 并在 `config.plist` 中启用（顺序上需位于 `VirtualSMC.kext` 和 `VoodooInput.kext` 之后）。

### 3. 编译并安装菜单栏应用
```zsh
./MegaBookSensorsApp/build_app.sh --install
```

---

## 常用 `sysctl` 与应急启动参数 / Sysctls & Boot-Args

### `LnlI2CSensors.kext`
- `sysctl debug.lnlsensors.info` — 查看 I2C2、BMI323、CM3218、VirtualSMC 与休眠统计
- `sysctl debug.lnlsensors.accel` / `debug.lnlsensors.als` — 实时重力 (mg) 与光照 (mLux)
- `sudo sysctl -w debug.lnlsensors.als_scale=8` — 热调黑框玻璃透光倍率（默认 `8`，范围 `1..100`）
- `sysctl -w debug.lnlsensors.als_min_lux=2` — 热调上报给 VirtualSMC 的暗室最低 lux 下限（默认 `2`，范围 `0..100`，防止捂住传感器或暗室掉到 0% 黑屏）
- 应急 boot-arg：`-lnlsensors_off`（完全停用）、`-lnlsensors_no_vsmc`（仅关闭 VirtualSMC 原生 ALS 桥接）

### `LnlI2CTouch.kext`
- `sysctl debug.lnltouch.info` — 查看 I2C4、Goodix HID、`VoodooInput` MT2 接入状态、单指模式与统计
- `sysctl -w debug.lnltouch.enabled=0|1` — 热启停触摸屏
- `sysctl -w debug.lnltouch.one_finger_scroll=1|0` — 热切换 iPad 单指惯性滚动 (`1`) / 鼠标单指拖拽 (`0`)
- `sysctl -w debug.lnltouch.mt2=1|0` — 热启停 `VoodooInput` 原生多指手势
- `sysctl -w debug.lnltouch.rotation=0|90|180|270` — 实时同步屏幕旋转方向
- 应急 boot-arg：`-lnltouch_off`（完全停用）、`-lnltouch_no_mt2`（仅关闭 VoodooInput MT2 桥接）

---

## 移植到其他机型 / Porting to Other Laptops

本仓库已将底层硬件与交互逻辑解耦，**大部分代码跨机型可直接复用**：
- **通用底座**：Intel 10–16 代（ICL/TGL/ADL/RPL/MTL/LNL/PTL）LPSS DesignWare I2C 主控 + PCI `D3hot` S0ix 睡眠、ACPI `_CRS` / `ROTM` / `_DSM` 自动发现、VirtualSMC 1.3.9 原生 ALS 桥接、混合触控状态机（iPad 单指惯性滚动 + 双击吸附 + 四向旋转 + `VoodooInput` 原生多指手势）与 `MegaBookSensors.app` 均与具体芯片解耦。

移植到新机器通常只需完成以下 3 步：

### 1. 查找并添加 I2C 控制器的 PCI Device ID
在目标机器上通过 `ioreg -l | grep -iE "I2C|8086"` 或 Hackintool / Linux `lspci -nn | grep -i I2C` 查出传感器和触摸屏分别挂载在哪两个 Intel LPSS I2C 控制器上，然后把对应的 PCI ID（格式 `0x<DevID>8086`）加入：
- `LnlI2CSensors/build.py` 的 `IOPCIMatch`（多个 ID 可用空格分隔，例如 `"0xa87a8086 0x51e88086"`）；
- `LnlI2CTouch/build.py` 的 `IOPCIMatch`。

> **注意**：`LnlI2CSensors` 和 `LnlI2CTouch` 通过读取对应 I2C 控制器在 ACPI 下的子设备（`_CRS` / `_DSM` / `ROTM`）自动获取从设备地址、总线速率和安装方向，无需硬编码地址或编写额外 SSDT。

### 2. 适配新的加速度计 / 光线传感器芯片（`LnlI2CSensors`）
- 如果新机型使用 **Bosch 家族加速度计**（`BMI323 / BMA250 / BMI160 / BMC150` 等）或 **CM3218 / CM32181** 环境光传感器，通常可直接识别；
- 如果更换了其他 I2C 传感器芯片（如 ST `LSM6DS` / `LIS2DH`、Kionix `KXCJ9`、AMS / ROHM 光感）：
  1. 在 `LnlI2CSensors/LnlI2CSensors.cpp` 的 `discoverAcpiChildren()` 增加新设备的 ACPI `_HID` 匹配；
  2. 在 `LnlI2CSensors/LnlSensorParse.h` 与 `LnlI2CSensors.cpp` 的 `probeAccelLocked()` / `pollAccelLocked()` / `probeAlsLocked()` / `pollAlsLocked()` 中补上对应寄存器的初始化与读数换算；
  3. 光感芯片只要将结果写入 `fAlsMilliLux`（毫勒克斯）并调用 `updateSmcLuxLocked()`，VirtualSMC 原生自动亮度链路即自动生效；
  4. 如实机玻璃透光率不同，可用 `sudo sysctl -w debug.lnlsensors.als_scale=<N>` 免重启微调倍率。
- **例外说明**：部分笔记本将加速度计/光感挂在 **Intel ISH（Integrated Sensor Hub）** 下而非直连 LPSS I2C，此类硬件需走 ISH HID Sensor Hub 协议，不直接适用本 I2C 驱动。

### 3. 适配新的 HID-over-I2C 触摸屏（`LnlI2CTouch`）
只要新机型的触摸屏符合标准 **Microsoft HID-over-I2C (`PNP0C50`)** 规范（Goodix / ELAN / Synaptics / Wacom / Ilitek / FocalTech 等主流触控芯片均支持）：
1. 添加新 I2C 控制器 PCI ID 并加载 `LnlI2CTouch.kext` 后，运行：
   ```zsh
   sysctl debug.lnltouch.info
   sysctl -n debug.lnltouch.rdesc
   ```
   确认 `touch=1` 且读出完整的 HID Report Descriptor 十六进制数据（也可顺手检查 `sysctl -n debug.lnltouch.last` 查看触摸时的原始数据包）。
2. 对照 `rdesc` 解出的 Report ID、单指槽字节布局以及 X/Y Logical Maximum，修改 `LnlI2CTouch/LnlHidParse.h` 中的 `kGoodixMaxX` / `kGoodixMaxY` 与 `parseGoodixTouchReport()`（以及可选的 `parseGoodixStylusReport()`）；
3. 同步更新 `LnlI2CTouch/LnlI2CTouch.cpp` 中 `kVirtualHidReportDesc` 与 `LnlTouchMt2Nub::start()` 的逻辑/物理尺寸范围（Physical Max 按屏幕长宽比换算至约 `16000 × 10000` 即可）；
4. 如新屏 90°/270° 旋转方向与面板相反，可直接用 `sysctl -w debug.lnltouch.swap_90_270=1` 免重启验证并按需改默认值；
5. 运行 `./test.sh` 验证单元测试全部通过，再重新编译安装即可享用完整的 iPad 单指滚动、双击吸附与 `VoodooInput` 原生多指手势。

---

## 致谢与许可 / License

- Released under the [MIT License](LICENSE).
- Uses [MacKernelSDK](https://github.com/acidanthera/MacKernelSDK) for kext building, [VirtualSMC](https://github.com/acidanthera/VirtualSMC) API for native SMC ALS integration, and [VoodooInput](https://github.com/acidanthera/VoodooInput) message protocol for native macOS multi-touch gestures.
