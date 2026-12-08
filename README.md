# Fully Actuated Hexacopter

设计资料仓：五寸六旋翼全驱动（可倾转）机架的机械、电路网表、气动/推进仿真，
以及构成完整飞行系统的两个固件子模块。

**状态：已归档（ARCHIVED）。** 本仓仅作为设计记录保存，不再主动维护。

## 整机

![六旋翼全驱动整机等轴视图](docs/images/iso.jpg)

俯视图（含六片护罩环与可倾转桨组）：

![俯视图](docs/images/top.jpg)

模型源文件：`model/Hexarotor_V30_FullAssembly.FCStd`（FreeCAD）。整机外包络约
494 × 444 × 153 mm（含护罩）。

## 电路

三块自研板（EasyEDA 工程导出，编辑器视图）：

| 飞控 CYT4BB7 | 分电板 |
|---|---|
| ![CYT4BB7 飞控 PCB](docs/images/pcb-fc.jpg) | ![分电板 PCB](docs/images/pcb-pdb.jpg) |

| 双路 BLDC 电调（AI8051U + 2×DRV8320H） | IMU 模块 / 双摄像头板 |
|---|---|
| ![双路 BLDC 电调 PCB](docs/images/pcb-esc.jpg) | 网表见 `Netlist_ICM45868+BMI088_IMU模块_2026-11-30.tel`、`Netlist_CYT2BL3…` |

板级网表导出：`Netlist_CYT4BB7飞控_五寸六旋翼_2026-11-30.tel`、
`Netlist_分电板_五寸六旋翼_2026-11-30.tel`、
`Netlist_双路BLDC电调_五寸六旋翼_2026-11-30.tel`。

## 结构

| 路径 | 内容 |
|---|---|
| `model/` | FreeCAD 装配与打印件（机架、护罩环、电池仓等），`model/print_profiles/` 为切片工程 |
| `docs/` | 设计规格（`docs/superpowers/specs/`）、交接文档、验收清单 |
| `sim/` | 推进/气动仿真（`propulsion_model.py` 等） |
| `Netlist_*.tel` | 分电板、双路 BLDC 电调、CYT4BB7 飞控、IMU 模块的网表导出 |
| `docs/images/` | 整机渲染与各板 PCB 图 |
| `ardupilot/` | 飞控固件（submodule，`feat/mt9v034-capture`） |
| `AI8051U_AM32_ESC/` | AI8051U 上的 AM32 移植与 ESC Bus 协议（submodule，`feat/escbus-tel`） |

子模块固定在本仓记录的 commit 上，即"实际装机/台架验证过的组合"。克隆：

```fish
git clone --recurse-submodules <url>
```

## 电调路线的结论（避免重复踩坑）

`AI8051U_AM32_ESC` 把 AM32 移植到 AI8051U（8051/C251）并自研 ESC Bus（UART 从机）
控制。起转链路最终打通，但运行中持续抖动无法收敛，且抖动导致的错误换相电流烧毁过
一片 DRV8320H 栅驱，因此该路线停止投入。

完整排查记录（已修缺陷、死胡同、安全规则、独立分析的根因）见
`AI8051U_AM32_ESC/docs/ESC_BUS_STARTUP_BRINGUP.md`。

## 许可

- `ardupilot/`：GPL-3.0（见其 `COPYING.txt`）
- `AI8051U_AM32_ESC/`：GPL-3.0（AM32 派生，见其 `firmware/LICENSE`）
- 本仓自有内容（机械模型、网表、文档、仿真脚本）：GPL-3.0，见 `LICENSE`

AM32 与 ArduPilot 均为 GPLv3 项目；本仓作为组合分发同样采用 GPLv3。
