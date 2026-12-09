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
- 应急 boot-arg：`-lnlsensors_off`（完全停用）、`-lnlsensors_no_vsmc`（仅关闭 VirtualSMC 原生 ALS 桥接）

### `LnlI2CTouch.kext`
- `sysctl debug.lnltouch.info` — 查看 I2C4、Goodix HID、`VoodooInput` MT2 接入状态、单指模式与统计
- `sysctl -w debug.lnltouch.enabled=0|1` — 热启停触摸屏
- `sysctl -w debug.lnltouch.one_finger_scroll=1|0` — 热切换 iPad 单指惯性滚动 (`1`) / 鼠标单指拖拽 (`0`)
- `sysctl -w debug.lnltouch.mt2=1|0` — 热启停 `VoodooInput` 原生多指手势
- `sysctl -w debug.lnltouch.rotation=0|90|180|270` — 实时同步屏幕旋转方向
- 应急 boot-arg：`-lnltouch_off`（完全停用）、`-lnltouch_no_mt2`（仅关闭 VoodooInput MT2 桥接）

---

## 致谢与许可 / License

- Released under the [MIT License](LICENSE).
- Uses [MacKernelSDK](https://github.com/acidanthera/MacKernelSDK) for kext building, [VirtualSMC](https://github.com/acidanthera/VirtualSMC) API for native SMC ALS integration, and [VoodooInput](https://github.com/acidanthera/VoodooInput) message protocol for native macOS multi-touch gestures.
