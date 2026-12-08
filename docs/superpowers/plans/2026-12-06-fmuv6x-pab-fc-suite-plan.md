# FMUv6X PAB 通用商业飞控套件分阶段实施计划

日期：2026-12-06  
依据规格：[2026-12-05-fmuv6x-pab-fc-suite-design.md](file:///home/Sighthesia/0_Files/Projects/Drone/Fully_Actuated_Hexacopter/docs/superpowers/specs/2026-12-05-fmuv6x-pab-fc-suite-design.md)（已批准）  
执行策略：**先软件/小板/载板闭环（Phase 1，可先插市售 Pixhawk 6X 核心板飞通整机），再自研 PAB 核心板无缝替换（Phase 2）**。所有硬件工程必须通过 **EasyEDA 原生 DRC 零 error + 自动网表逐脚审计脚本** 后方可投板。

---

## 总里程碑与依赖路线

```mermaid
flowchart LR
    M0["M0: ArduPilot 固件基础<br/>FMUM_H753 + CAN2ESCBUS_G474 hwdef<br/>& ESC Bus v1 桥接编译通过"]
    M1["M1 (Phase 1A): CAN2ESCBUS-G474<br/>28×22mm 4层板 + AI8051U 实机闭环"]
    M2["M2 (Phase 1B): CARRIER-V6X-IND<br/>62×42mm 6层精简载板(无IOMCU) + 商用6X联调"]
    M3["M3 (Phase 1C 可选): CARRIER-V6X-MINI<br/>44×44mm 4层五寸轻量载板"]
    M4["M4 (Phase 2): FMUM-H753 核心板<br/>31.8×38.8mm 6层VIPPO + 铝壳悬浮腔"]

    M0 --> M1
    M0 --> M2
    M1 --> M2
    M2 --> M3
    M2 --> M4
```

---

## M0：ArduPilot 固件与 `hwdef` 基础（零硬件依赖，可立即开工）

**目标**：在本地 `/home/Sighthesia/0_Files/Projects/Drone/ardupilot` 仓库新建规范工作分支，落地两套 `hwdef` 与 `AP_Periph` 桥接驱动，并全部跑通 `waf` 编译。

### 任务清单
1. **分支整理**：从 `master`（含 `AP_MotorsTiltedHexaX`）新建开发分支 `feat/fmuv6x-pab-suite`；确认 `ESC Bus v1` 帧定义单一真值（对齐 `AI8051U_AM32_ESC/docs/ESC_BUS_PROTOCOL.md`）。
2. **新增 `FMUM_H753` 目标**：
   - 文件：`libraries/AP_HAL_ChibiOS/hwdef/FMUM_H753/{hwdef.dat, hwdef-bl.dat, defaults.parm}`
   - 内容：基于已通过 `chibios_hwdef.py` 校验的 Rev 1.2 配置（`STM32H753xx`, `CANFD_SUPPORTED 8`, `env USE_ALT_RAM_MAP 1`, `HAL_EKF_IMU_MASK_DEFAULT 7`, 3×独立 SPI IMU, 双气压, `BMM150`, `SPI5` FRAM, `SDMMC2`, `LAN8742A` + `HAL_GPIO_ETH_ENABLE 113`, `USART6` 专用 `RC_IN`, 6 路 AUX BDShot, `PE11 FMU_CAP1` 急停输入）。
3. **新增 `CAN2ESCBUS_G474` 目标与 `AP_Periph` 桥接后端**：
   - 文件：`libraries/AP_HAL_ChibiOS/hwdef/CAN2ESCBUS_G474/{hwdef.dat, hwdef-bl.dat}`
   - 驱动：`Tools/AP_Periph/escbus_bridge.{h,cpp}`，挂接 `Tools/AP_Periph/rc_out.cpp`（订阅 `uavcan.equipment.esc.RawCommand` 与 `ESC_CMD_TIMO`）与 `AP_ESC_Telem`（回发 `uavcan.equipment.esc.Status`）：
     - `USART1` 500000 baud 独占 DMA，支持由 `PB2` 跳线或参数切换 `8-O-1` / `8N1`；
     - 1 kHz 发送 16 B `CTRL (0x01)` 并轮询 1 路节点 `poll=1..6`；解析 22 B `TEL (0x02)` 校验 CRC-16/CCITT-FALSE；
     - 100 ms 未收到 CAN 指令强制清零 `ARM` 位与油门。

### 验收门禁
- `chibios_hwdef.py` 5 目标全绿、`#error=0`；
- `./waf configure --board FMUM_H753 && ./waf copter` 零错误编出固件与 Bootloader；
- `./waf configure --board CAN2ESCBUS_G474 && ./waf AP_Periph` 零错误编出固件与 Bootloader（Flash 占用 < 70%）。

---

## M1（Phase 1A）：`CAN2ESCBUS-G474` 转换小板硬件与台架实测

**目标**：最快打出一块 28×22 mm 4 层小板，验证现有 3 块双路 AI8051U 电调经标准 DroneCAN 受控并回传遥测。

### 任务清单
1. **投板前实测前置项**：万用表二极管档实测现有电调板 `D1/D6 (BAT54WS)` 极性，定死 `R_PU`（2.2 kΩ 上拉）或 `R_PD`（2.2 kΩ 下拉）唯一装配档。
2. **EasyEDA Pro 原理图与关键立创 BOM 核对**：
   - MCU：`STM32G474CET6`（LQFP48/UFQFPN48）+ 8 MHz 晶振；
   - CAN 侧：2× `GH1.25-4P` 菊花链（DS-009：`5V, CANH, CANL, GND`）+ `TCAN1044VDRBRQ1` + `NUP2105LT1G` + 120 Ω 选装焊盘；
   - 电源：`SMAJ5.8A` + 理想二极管 **`LM66100DCKR`**（SC-70-6）+ `AP2112K-3.3`；`PA0` 配 `10k/10k` 1:2 分压；
   - UART 侧：2× `SN74LVC1T45DBVR` + `22 Ω` + `PESD5V0S1BA` + 二选一偏置焊盘 → 3× `GH1.25-3P`（全套件唯一 3P GH）；
   - 调试：6P JST-SH `SM06B` (DS-009 Debug Mini) + 双色 LED + `PB2` 校验跳线焊盘。
3. **4 层 PCB 布局布线**：28×22 mm（L1 信号/元件，L2 完整 GND，L3 3.3V/5V，L4 信号）；CAN 差分 120 Ω 阻抗控制，两 4P 座板内短直连无分叉。
4. **原生网表审计脚本**：编写 `verify_can2escbus_netlist.py` 校验 `SMAJ5.8A`、`LM66100`、偏置电阻互斥、CAN 线序与 MCU 48 脚零错连。

### 验收门禁
- EasyEDA 原生 DRC 0 error + 自动网表审计通过；
- 样板实测：USB/CAN 5.0 V 输入下 `TCAN1044V` `VCC ≥ 4.95 V`；示波器确认 500 kbps `ESC_TX` 5 V 边沿陡峭无振铃；与现市售 CAN 适配器或 Pixhawk 6X 联调，6 路 AI8051U 电机 1 kHz 稳态受控、166 Hz TEL 回传、拔 CAN 线 ≤ 100 ms 停机。

---

## M2（Phase 1B）：`CARRIER-V6X-IND` CAN-First 精简载板硬件与商用 6X 联调

**目标**：交付 62×42 mm 6 层无 IOMCU 精简工业载板（对齐 `ARKV6X` 路线），插一颗市售 Pixhawk 6X 核心板（设 `BRD_IO_ENABLE=0`）率先跑通双 CAN-FD、6 路 BDShot、`/OE` 急停、专用 `RC_IN` 与 100M 以太网。

### 任务清单
1. **关键机械与立创物料锁型**：
   - PAB 底座：Hirose **`DF40HC(3.0)-100DS-0.4V(58)`**（`C424649` 核对）+ **`DF40HC(3.0)-50DS-0.4V(51)`**，精确按 DS-010 坐标定位 4× M2.0 金属接地立柱；
   - 双电源砖座：**Molex CLIK-Mate 2.0 mm 6P 侧出 `502494-0670`**（或直立 `502443-0670`，配对插头 `502439-0600`），线序锁定 `1:5.3V, 2:5.3V, 3:SCL, 4:SDA, 5:GND, 6:GND`；
   - 电源链：2× **`LM74700QDBVRQ1`**（`C2941042`）+ `AON7544` N-MOS（10 A OR-ing）；USB-C 经 **`LM66100DCKR`** 仅入 `VDD_5V_FMU`；2× **`TPS259533DSGR`**（5.7 V 钳位 + **低有效 `/EN`**）管 `HIPOWER` 与 `PERIPH`；独立 `AP2112K-3.3` 供 `GPS1 Pin8`；
   - 安全开关与专用 `RC_IN`：**取消 `STM32F103` IOMCU**；`GPS1 Pin6/7` 直连 PAB `X1.21/23`；PAB `X1.70/72 (USART6)` + `X1.39 (PPM)` 直出至独立 5P `RC_IN` 座（免外部反相芯片，同吃 ELRS CRSF 与 SBUS/PPM）；
   - 8 路 FMU 直出缓冲输出：1× **`SN74CB3Q3245PWR`**（`CH1..6` 双向 DShot 3.3 V + `33 Ω` + `100 kΩ` 下拉）+ 1× **`SN74LVC8T245PWR`**（或 2 路缓冲，`CH7..8` 3.3/5 V 强推切换 + `10 kΩ` 下拉）；全部低有效 `/OE` 统一接常闭 `E-STOP`（JST-XH 4P 2.5 mm），状态反馈经 `1 kΩ` 接 `X1.97 (FMU_CAP1)`；
   - 双路 CAN-FD 主干：2× **`TCAN1044VDRBRQ1`** + `NUP2105` + 拨码 `120 Ω` + 4× `GH-4P` 双口菊花链 + Pin 1 `5V` 跳线断开位；
   - 100M 以太网：**`LAN8742A-CZ`**（25 MHz 晶振 + `nINTSEL=0` 输出 50 MHz `REFCLKO` → `X2.3`；`X2.6` 高有效使能）+ `HX1188NL` 变压器（下方全层净空）→ `GH-4P ETH`；
   - 全 DS-009 连接器：`GPS1 (10P)`, `GPS2 (6P)`, `TELEM1/2/3 (3×6P)`, `UART4_I2C3 (6P)`, `I2C_EXT (4P, 5V)`, `ADC_AUX (4P)`, `RC_IN (5P)`, `DEBUG (JST-SH 10P)`, `USB-C`。
2. **6 层 PCB 布局与阻抗规则**：
   - 层叠：`L1-GND-L3-L4-GND-L6`；单端 50 Ω、USB 90 Ω、ETH 100 Ω、CAN 120 Ω；RMII 严格遵循 DS-010 等长与无跨分割约束；`VDD_5V_MAIN` 走线宽 ≥ 1.5 mm 多过孔。
3. **原生网表审计脚本**：编写 `verify_carrier_netlist.py` 逐脚核对 X1 100P、X2 50P、CLIK-Mate 6P `SCL/SDA`、`TPS259533` 极性、安全开关直连、8 路 `/OE` 急停链路。

### 验收门禁
- EasyEDA 原生 DRC 0 error + 自动网表审计通过；
- 插市售 Pixhawk 6X 核心板台架实测：
  - 拔掉 `POWER1` 毫秒级无缝切 `POWER2` 且 `nPOWER_IN_A` 告警；单插 USB 仅 `FMU` 上电不拉垮电脑；
  - 示波器验收 `SN74CB3Q3245` 在 BDShot600 下正/反向 GCR 边沿（上升时间 < 50 ns）；
  - 拍下/拔掉 `E-STOP`：8 路输出微秒级全归 0 V 且 `FMU_CAP1 (GPIO58)` 翻转停发 DroneCAN；
  - 100M 以太网与伴随计算机直连 `ping`/MAVLink 稳态零丢包；双 CAN-FD 2 Mbps 与 `CAN2ESCBUS-G474` 及 VESC 通信正常。

---

## M3（Phase 1C，按需）：`CARRIER-V6X-MINI` 五寸轻量载板

**触发条件**：仅当需要将 PAB 核心板塞入现有五寸全驱动六旋翼（25 mm 净高 / 44×44 mm）内部舱时启动。
- **裁剪基线**：直接从 M2 载板复制工程，4 层板 44×44 mm（30.5×30.5 M3 孔），保留 X1 100P + 单 `TPS2121`/`LM66100` + `TPS259533` + 双 `TCAN1044V` + `GPS1(6P)`/`TELEM1(6P)`/`UART4(4P)` + 6–8 路紧凑 AUX 焊盘，省去 IOMCU / ETH / 2.54 排针，总叠高 ~17 mm。

---

## M4（Phase 2）：`FMUM-H753` 自研 PAB 核心板与悬浮铝壳结构

**目标**：交付与商业 Pixhawk 6X 100% 物理和电气互换的自研核心板，完成与商业核心板的交叉对照验收。

### 任务清单
1. **双板原理图设计（核心主板 + 内部悬浮 IMU 子板）**：
   - **核心主板（30.4×37.4 mm，6 层嘉立创免费 VIPPO）**：`STM32H753IIK6`（UFBGA176，0.65 mm NSMD 0.32 mm 焊盘，0.15/0.30 mm 树脂塞孔）+ `ICM-45686` (`SPI1`) + `BMP581` (`I2C2`) + 超薄 `BMM150` (`I2C4`, 远离加热器) + `MB85RS256B` (`SPI5`) + `SDMMC2` TF 座 + 4× `TPS7A2033PDBVR` + `MP2161GJ-Z` + **全部 6 路 `SCALE(2)` ADC 10k/10k (0.1%) 1:2 精密分压** + `I2C1/2/3` 1.5 kΩ 上拉 + `DF40C-100DP-0.4V(51)` (`C531031`) + `DF40C-50DP-0.4V(51)`；
   - **悬浮恒温 IMU 子板（~16×14 mm，4 层板）**：`IIM-42652`（兼容 `ICM-42688-P`, `SPI2`）+ `BMI088` (`SPI3`) + `ICP-20100` (`I2C4`) + `AT24C64` (`I2C4`) + 1.5 W 加热电阻阵列与 NMOS 驱动（`PB10`），经内部超柔细聚酰亚胺 FPC 桥接至核心主板；三颗 IMU 贴片朝向对齐 `CUAV-V6X-v2`。
2. **结构 CAD 与减震封装**：在 `cad/` 下用 `build123d` 设计 31.8×38.8×14.6 mm CNC 铝合金散热上壳（导热垫直贴 H753）+ 硅胶悬浮减震泡棉槽位，模态评估避开 40–65 Hz（36 寸大桨基频）与五寸高频段。
3. **自动网表审计与交叉对照验收**：
   - 编写 `verify_fmum_netlist.py` 逐脚校验 176 球 H753、X1 100P、X2 50P、4 域独立 LDO 与 6 路 ADC 分压；
   - 将 `FMUM-H753` 直接插入 M2 载板，分别刷自研 `FMUM_H753` 固件与上游 `CUAV-V6X-v2` 固件，在振动台上与商用 Pixhawk 6X 核心板对比三路 IMU PSD 噪声、45 °C 恒温收敛曲线与 EKF3 零偏漂移。

---

## 建议的立即开工入口

推荐按 **“软件 + 最小硬件齐头并进”** 立刻启动前两项（风险最低、反馈最快）：
1. **优先启动 M0**：在 `../ardupilot` 新建 `feat/fmuv6x-pab-suite` 分支，落地 `FMUM_H753` 与 `CAN2ESCBUS_G474` `hwdef` 及 `escbus_bridge` 驱动并跑通 `waf` 编译；
2. **同步启动 M1**：在 EasyEDA Pro 新建 `CAN2ESCBUS-G474` 工程（仅 ~40 颗器件，1 天即可完成原理图 + 审计 + 布局打样）。
