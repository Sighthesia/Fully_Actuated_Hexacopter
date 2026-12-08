# STM32H750 FC 硬件实施实施包（Hardware Implementation Package）

本包旨在为 EasyEDA Pro 原理图绘制提供直接、可落地的输入。

## 1. 核心模块原理图绘制指导（Netlist & Connectivity）

依据 approved 规格书，各功能模块需按以下网络连接绘制：

### 1.1 系统供电树（Power Tree）
- **eFuse**: `5V_IN` (XT30) → `TPS259521` (IN) → `TPS259521` (OUT) → `5V_PROT`
- **Buck**: `5V_PROT` → `MP2161GJ-Z` → `3.3V_SYS`
- **保护**: `USB_VBUS` (Type-C) 经 `LM66200` 理想二极管接到 `5V_PROT`，隔离 XT30。
- **指示**: `3.3V_SYS` 经 `1N4148` → `WS2812B_VDD` → `WS2812B_DATA` (PE9)。

### 1.2 ESC 串口总线（USART1 + 电平缓冲）
- **TX 方向（STM32 → ESC）**: `PB14` → `SN74LVC1T45` (A1) / `VCCA=3.3V` / `DIR=VCCB(5V)` / `VCCB=5V` → `B1` → **3× 22Ω 串阻** → 3个 `GH1.25-3P` 的 `pin2`。
- **RX 方向（ESC → STM32）**: 3个 `GH1.25-3P` 的 `pin1` → **并联 2.2k 上拉**（预留 2.2k 下拉焊盘）→ `SN74LVC1T45` (B1) → `A1` → `PB15`。
- **GND**: 3个 `GH1.25-3P` 的 `pin3` → `GND`（无需电阻）。

### 1.3 摄像头 FPC (24P 0.5mm 下接) 详表
| 飞控引脚 | Net 名称 | 备注 |
| :--- | :--- | :--- |
| `PE0/1/4/5/6, PD3, PA9/10` | `DCMI_D0..D7` | 8-bit Data |
| `PA4/6/7(PB7)/PA8` | `HREF/PCLK/VSYNC/XCLK` | 22Ω 串阻 |
| `PD4/PE3` | `CAM_RST/PWDN` | 10k 上拉/下拉 |
| `PB10/11` | `I2C2_SCL/SDA` | 2.2k 上拉 |
| `3.3V` | `DOVDD` | 0Ω 切 2.8V |
| `LDO_2V8` | `AVDD` | 10uF+100nF |
| `LDO_1V2` | `DVDD` | 10uF+100nF（预留可调电阻位置） |

---

## 2. 推荐 BOM（嘉立创库存优选）

| 模块 | 推荐型号（立创商城） | 备注 |
| :--- | :--- | :--- |
| MCU | `STM32H750VBT6` | LQFP100 |
| QSPI Flash | `W25Q128JVSIQ` | SOIC-8 |
| SPI FRAM | `MB85RS256B` | SOP-8 |
| eFuse | `TPS259521DSGR` | WSON-8 |
| 理想二极管 | `LM66200DRLR` | SOT-583 |
| 电平缓冲 | `SN74LVC1T45DBVR` | SOT-23-6 |
| DCMI LDO 2.8V | `RT9013-28GB` | SOT-23-5 |
| DCMI LDO 1.2V | `SGM2033-ADJ` | SOT-23-5 (可调) |
| 电流采样 | `SIT1050TK` (沿用) | SOP-8 |
| 连接器 | `FPC-05F-14PH15` / `FH12-24S-0.5SH` | 下接座 |

---

## 3. PCB 布局与布线约束 (Layout Constraints)

1. **层叠 (6层板，L1-GND-L3-L4-GND-L6)**
   - **L1/L6**: 元件、关键小信号、PWM 信号、电源分支。
   - **L2/L5**: **完整 GND**，不允许任何分割，保证信号回流。
   - **L3/L4**: QSPI 总线、SDMMC 总线、DCMI 高速总线（严格差分/等长处理）、电源层。
2. **高速信号约束**
   - **QSPI**: 所有 IO 等长误差 ≤ 1 mm；CLK 长度应略长于 Data，严禁并行走线太长。
   - **DCMI**: XCLK 与 PCLK 必须远离 I2C 等易受干扰线；与 D0..D7 等长误差 ≤ 5 mm。
3. **射频与抗干扰**
   - **晶振**: 晶振下层必须无走线，四周严密打地孔。
   - **电源模块**: `MP2161` 布局须极度紧凑，电感引脚离芯片尽可能近，减小环路面积。

---
建议直接在嘉立创 EDA 新建原理图，按此连接关系手动拉线，并使用**“自动+手动布线”**策略优先保证 L2/L5 完整性。是否需要我继续输出 `EasyEDA` 格式的 Netlist 表格（按 netlist-generator 格式）以辅助你批量导入封装？
