# FMUv6X PAB 通用商业飞控套件硬件架构与接口设计规格书

日期：2026-12-05（Rev 1.2 — 经独立 Builder 评审修订，并按全 CAN 主干精简取消载板 IOMCU）  
状态：已批准（Approved — 2026-12-06）  
套件组成：**① PAB 核心板 (`FMUM-H753`)** + **② 通用工业/倾转载板 (`CARRIER-V6X-IND`，CAN-First 精简无 IOMCU 版 ~62×42 mm，含五寸轻量载板裁剪指南)** + **③ DroneCAN→AI8051U 转换小板 (`CAN2ESCBUS-G474`)**  
适用平台：六旋翼、八旋翼（X8）、倾转旋翼、全驱动等四旋翼以上特种构型（电调对准 AM32 与 VESC），向上兼容 98.4 kg / 18S 可载人 Pitch 倾转 X8（`TiltX8-Kart`），向下经转换小板与轻量载板兼容现有五寸全驱动六旋翼（AI8051U 电调）  
目标固件：ArduPilot（`AP_HAL_ChibiOS`、`AP_Periph`）为主栈，100% 兼容商业 Pixhawk FMUv6X / `ARKV6X` / Dronecode DS-009 / DS-010 开放生态

---

## 1. 设计意图、目标与硬边界

### 1.1 为什么从 H750 单板全面转向 FMUv6X PAB 商业分体架构
对既有 `STM32H750` 单板最新导出网表（`reopen_native_netlist.txt`，127 器件）逐脚审计后，确认其存在系统性非主流瓶颈与硬件隐患，无法支撑中大型多旋翼/倾转/载人演进：
1. **传感器与主控单点风险**：无板载 IMU（用无锁 0.5 mm 14P FPC 外挂双 IMU 且共用 `SPI1`）、无三取二投票冗余；`STM32H750` 依赖外部 QSPI XIP 且 LQFP100 80/80 引脚枯竭；单气压计挂在外部 `I2C1` 上易被外设线束拉死。
2. **执行器与高压生态不匹配**：仅 6+1 路直连 GPIO PWM（无电平缓冲、无独立舵机轨、缺 IOMCU）；`SIT1050TK` 仅支持 1 Mbps 经典 CAN 且无 `VIO` 引脚向 MCU 输出 ~5 V；模拟分压 `100k/10k` 上限仅 36.3 V（8S），对 18S（74.7 V）平台完全失效。
3. **智能车遗留接口严重挤占资源与防呆失控**：24P DVP 裸摄像头（占 14 脚）与裸 SPI 光流/ToF（与板载 FRAM 共用 `SPI4`）完全偏离商业飞控范式；7 个相同 `GH1.25-4P` 座存在 5 种不兼容线序，3 个 `GH-8P` 座电源镜像反向。
4. **旧原理图 4 处必除硬缺陷**：`U23 = TPS259521DSGR` 实为 **3.8 V 过压钳位版**（上 5 V 电必钳死热保护）；`J1 (BAT_ADC)` 误用与 ESC 相同的 `GH1.25-3P` 座；`BZ1 (KMTG1909)` 为 19×19 mm 无源压电蜂鸣器直连 `PE11` 无驱动且与 `TIM1` 灯带冲突；`CN1` 供电座为仅 1 A 额定的 2P GH1.25。

### 1.2 目标（Goals）
- **核心板与商业 Pixhawk 6X 双向互换**：`FMUM-H753` 严格遵循 **DS-010 (PAB 100P+50P)**、**DS-012 (FMUv6X)** 及 ArduPilot 生产级 `Pixhawk6X` / `CUAV-V6X-v2` 引脚真值。前期可直接插市售 Holybro / CUAV Pixhawk 6X 核心板到自研载板飞通整机，后期无缝换回自研 `FMUM-H753`。
- **特种构型与载人级安全底线**：核心板内置 **3× 独立 SPI 恒温悬浮异构 IMU（ICM-45686 + IIM-42652/ICM-42688-P + BMI088）+ 双气压计 + 独立 SPI5 FRAM + 4 路独立可控传感器 LDO**；载板采用 **CAN-First 无 IOMCU 精简架构（对标 `ARKV6X`）**，配备 **双 6P 2.0 mm 数字电源砖（10 A 理想二极管 OR-ing）+ 独立 USB 仅逻辑域 + 三域隔离 5 V 保护 + 双路高耐压 CAN-FD 主干 + FMU 原生直出 8 路缓冲输出（6 路 3.3V BDShot + 2 路 3.3/5V PWM）+ 统一低有效 `/OE` 常闭硬件急停 + 100M 以太网 + 双 GPS**（需要 8 路以上 PWM 时经 CAN 扩 DroneCAN→PWM 节点）。
- **彻底剥离遗留电调协议**：飞控主板零定制 3P 串口座，全面走标准 Dronecode 4P CAN-FD；通过独立 `CAN2ESCBUS-G474` 转换小板将标准 DroneCAN `RawCommand`/`esc.Status` 实时桥接至现有 3 块双路 AI8051U 电调，飞控固件零私有补丁。
- **全目标 `chibios_hwdef.py` 实跑验证**：`FMUM-H753`（App + BL，无 IOMCU 默认将 `USART6` 转为专用 `RC_IN`）与 `CAN2ESCBUS-G474`（App + BL）全部经 ArduPilot 官方脚本校验零引脚/AF/DMA 冲突，零弃用宏。

### 1.3 非目标与反目标（Non-Goals / Anti-Goals）
- **非目标**：
  - 不在飞控核心板或载板上集成大电流电调或动力配电（PDB）；载板不向伴随计算机或倾转舵机提供大电流主电源（舵机经独立 `VSERVO` 轨外部注入）。
  - 本规格为单 FMUM 架构（覆盖 `TiltX8-Kart` Stage 1–4 无人试飞及单点传感/电源/执行器隔离容错）；Stage 5 真人载人双飞控热备通过未来**双 PAB 槽载板**复用两颗相同 `FMUM-H753` 实现，不在首版载板内硬塞双槽。
- **反目标（工程红线）**：
  - 严禁在 5 V 电源轨上使用 3.8 V 钳位的 `TPS25952x` 或高有效使能直连低有效 `nEN`（必须使用 **5.7 V 钳位 + 低有效 `/EN` 的 `TPS259533DSGR` 或 `MIC2026-2BM`**）。
  - 严禁使用无 `VIO` 引脚的 5 V 非 CAN-FD 收发器（如 `SIT1050TK`）。
  - 严禁把板载 FRAM 或内部 IMU 的 SPI 总线引出到板外长线插头，严禁在飞控主板上保留 DVP 裸摄像头或裸 SPI 外挂座。
  - 严禁任何违背 DS-009 的“同座异义”连接器（尤其是电源砖必须采用 2.0 mm Molex CLIK-Mate 6P，绝不与 1.25 mm GH 6P 串口共用座型）。

---

## 2. 架构方案对比与选型裁决（Approaches）

| 维度 | 方案 A（已选）：FMUv6X PAB 分体套件（核心板 + 工业载板 + 转换小板） | 方案 B：LQFP144 工业一体化单板（约 58×45 mm） | 方案 C：44×44 mm LQFP100 紧凑单板急救 |
| :--- | :--- | :--- | :--- |
| **粗线束与 IMU 减震** | **最优**：载板刚性锁机架承受 16 路排针/双粗电源/双 CAN/ETH 应力，核心板内部仅对极轻 IMU 子板做恒温悬浮减震 | 整板减震易受大型机硬线束拉扯破坏减震效果 | 同 B，且无空间做内置三 IMU 减震 |
| **多构型扩展与载人演进** | **最优**：核心板一次定型，新特种机型（倾转/隔离/五寸/双核心板热备）仅花数天换一块低速载板 | 每改一次接口/隔离等级或升双机冗余均需重画整套高速 H7 + 3×IMU | 引脚与板面已满载，无法支撑 16 路 PWM、IOMCU、以太网与载人级冗余 |
| **商业生态互换与落地风险** | **零风险两步走**：Phase 1 先投载板+转换小板，插市售 Pixhawk 6X 核心板飞通；Phase 2 无缝替换为自研 `FMUM-H753` | 全自研零 BGA/BTB，单次成功概率高，但无商业互换对照路径 | 仅能救活五寸小机，与 X8 载人目标脱节 |
| **选型结论** | **选中**：契合四旋翼以上特种/倾转/全驱动/可载人长期主线 | 放弃：无法解耦多变载板需求与未来双核心板冗余 | 放弃：仅作历史五寸机参考 |

---

## 3. 三板联动系统架构与分阶段落地路线

```mermaid
flowchart LR
    subgraph FMUM["板1: FMUM-H753 核心板 (31.8×38.8mm, PAB)"]
        H7["STM32H753IIK6<br/>2MB Flash / 1MB RAM"]
        IMU["3×独立SPI 异构IMU<br/>ICM45686 + IIM42652 + BMI088<br/>(悬浮恒温45°C + 4域独立LDO)"]
        MEM["SPI5 32KB FRAM<br/>SDMMC2 MicroSD<br/>I2C4/I2C2 双气压+BMM150"]
        H7 <--> IMU
        H7 <--> MEM
    end

    subgraph CARRIER["板2: CARRIER-V6X-IND CAN-First 精简载板 (~62×42mm, 无IOMCU)"]
        PAB["PAB 底座<br/>DF40HC(3.0) 100P+50P"]
        PWR["双6P 2.0mm电源砖 LM74700 OR-ing<br/>+ USB仅逻辑域(LM66100)<br/>三域隔离5V (TPS259533低有效)"]
        RC["专用 RC_IN (USART6 X1.70/72)<br/>H7原生硬件反相: ELRS CRSF + SBUS"]
        PWM["8路直出三排针: 6路BDShot(CB3Q3245)<br/>+ 2路PWM(8T245/2T45 3.3/5V)<br/>+ 统一低有效/OE硬件E-STOP"]
        CAN["双路CAN-FD主干 (双口菊花链)<br/>TCAN1044V ±58V + Pin1 5V跳线"]
        ETH["LAN8742A(25MHz PLL) 100M ETH<br/>+ 10P GPS1(直连安全开关) / 6P GPS2 / 3×6P TELEM"]
        PAB <--> PWR
        PAB <--> RC
        PAB --> PWM
        PAB <--> CAN
        PAB <--> ETH
    end

    subgraph BRIDGE["板3: CAN2ESCBUS-G474 转换小板 (28×22mm)"]
        G4["STM32G474CET6<br/>AP_Periph DroneCAN"]
        CT["TCAN1044V + LM66100<br/>双4P CAN菊花链"]
        LT["双 SN74LVC1T45<br/>3.3V↔5V + 3×GH-3P"]
        CT <--> G4 <--> LT
    end

    FMUM <== "PAB X1(100P)+X2(50P)" ==> PAB
    CAN <== "Dronecode 4P CAN1" ==> CT
    CAN <== "双路CAN-FD 2Mbps" ==> VESC["VESC / DroneCAN AM32<br/>(含TiltX8 8×隔离G474电调)"]
    LT <== "500kbps ESC Bus v1" ==> AI8["现有 3×双路 AI8051U 电调"]
    ETH <== "100BASE-TX" ==> COMP["伴随计算机 (Jetson/RPi)"]
    PWM ==> ACT["AM32 BDShot / 倾转伺服"]
```

**推荐投板顺序**：
1. **Phase 1（最快飞通）**：先投 **板 2 (`CARRIER-V6X-IND`)** + **板 3 (`CAN2ESCBUS-G474`)**（如五寸机急用可同步投极简 44×44 mm 轻量载板）；载板先插一颗市售 Holybro/CUAV Pixhawk 6X 核心板，快速闭环五寸机（经转换小板）及倾转/X8 台架。
2. **Phase 2（核心完全自主）**：投 **板 1 (`FMUM-H753`)**，直接替换载板上的商业核心板，交叉对比 IMU 噪声、温控漂移与 EKF3 表现。

---

## 4. 板 1：自研 FMUv6X PAB 核心板 (`FMUM-H753`) 规格

### 4.1 机械、散热与悬浮恒温 IMU 架构（严格对齐 DS-010 / DS-012）
- **外廓尺寸**：PCB 约 **30.4 × 37.4 mm**，含铝合金屏蔽散热外壳 **≤ 31.8 × 38.8 × 14.6 mm**（与市售 Pixhawk 6X FMUM 100% 机械互换）。
- **固定与接地**：四角 **4× Ø2.0 mm 沉铜安装孔（Ø3.6 mm 焊盘）**，经 3.0 mm 金属导电立柱锁紧至载板 GND，彻底消除 0.4 mm BTB 的振动微动腐蚀。
- **板对板连接器（模块底面）**：
  - `X1`（100P 主总线）：**Hirose `DF40C-100DP-0.4V(51)`**（或 `(58)`）
  - `X2`（50P 扩展总线）：**Hirose `DF40C-50DP-0.4V(51)`**（或 `(58)`）
- **双板内部堆叠（核心主板 + 内部悬浮 IMU 子板）**：
  - **核心主板（FMU PCB，6/8 层 VIPPO）**：承载 `STM32H753IIK6`（经导热硅胶垫贴金属顶盖散热）、板载非减震高量程 IMU1 (`ICM-45686`, SPI1)、BARO2 (`BMP581`, I2C2)、超薄板载备份磁力计 **`BMM150`**（`1.56×1.56×0.6 mm` LGA-12，贴于核心主板远离加热器边缘，彻底避开 `RM3100` 6 mm 顶壳高度与加热器强磁干扰——*设计裁决*）、32 KB FRAM (`MB85RS256B`, SPI5)、MicroSD (`SDMMC2`)、4 路独立低噪传感器 LDO、SD 电源开关、RGB LED 与 X1/X2 连接器。
  - **内部悬浮恒温 IMU 子板（4 层小板，约 16 × 14 mm）**：四周/底部以低邵氏硬度硅胶减震泡棉悬浮于外壳微腔内，用 **超柔细聚酰亚胺 FPC（内部短桥，约 20–24P 0.4/0.5 mm，绝不暴露到机外）** 连接到核心主板；搭载 **IMU2 (`IIM-42652`，兼容 `ICM-42688-P` 封装, SPI2)** + **IMU3 (`BMI088`, SPI3)** + **BARO1 (`ICP-20100`, I2C4, 0x64)** + **校准 EEPROM `AT24C64` (I2C4, 0x50)** + **45 °C 闭环加热电阻阵列（由 `PB10 HEATER_EN` 经 NMOS 驱动，峰值 ~1.5 W）**。
  - **固件互换策略（设计裁决）**：`FMUM-H753` 维护独立 ArduPilot target `FMUM_H753`；同时建议在 PCB 布局时锁定三颗 IMU 的贴片朝向与上游 `CUAV-V6X-v2` 一致（`ICM-45686: ROLL_180_YAW_90`、`IIM-42652: ROLL_180_YAW_270`、`BMI088: PITCH_180`），从而同时获得直刷上游 `CUAV-V6X-v2` 固件的兼容红利。
  - **I2C 上拉规范（DS-010 硬要求）**：所有引出至 PAB X1 的 `I2C1` / `I2C2` / `I2C3` 均在 **FMUM 核心板侧放置 1.5 kΩ 上拉电阻至 `FMU_VDD_3V3`**（载板侧不重复上拉）。

### 4.2 四独立传感器冗余电源域与 ADC 前端分压（防单芯片短路致盲与过压烧芯）
所有传感器 LDO 采用 **低噪、高 PSRR、带 EN 使能脚** 的 **`TPS7A2033PDBVR`（300 mA，SOT-23-5）**，**全部 `SCALE(2)` 通道（`PA0/PA4/PB0/PF12/PB1/PC2`）在 FMUM 核心板进入 STM32H753 前必须全部配备 `10 kΩ / 10 kΩ (0.1%)` 1:2 精密分压 + `100 nF` 滤波 + `BAT54S` 钳位至 3.3 V**（严禁将 5.3 V 或 6.6 V 直连 MCU 3.6 V 上限引脚！）：

| 电源域 | 使能脚 (H753) | 电压监测脚 (ADC1，带 1:2 分压) | 供电对象与物理隔离边界 |
| :--- | :--- | :--- | :--- |
| **Domain 1** | `PI11` (`VDD_3V3_SENSORS1_EN`) | `PA0` (`SCALED1_V3V3`) | 核心主板 IMU1：`ICM-45686` (`SPI1`) — 非减震高量程（±32g），高频振动分析与减震失效兜底 |
| **Domain 2** | `PF4` (`VDD_3V3_SENSORS2_EN`) | `PA4` (`SCALED2_V3V3`) | 悬浮 IMU2：`IIM-42652`（或 `ICM-42688-P`, `SPI2`）+ 核心板 BARO2 (`BMP581`, `I2C2`) |
| **Domain 3** | `PE7` (`VDD_3V3_SENSORS3_EN`) | `PB0` (`SCALED3_V3V3`) | 悬浮 IMU3：`BMI088` (`SPI3`, 异构 Bosch 抗振芯) |
| **Domain 4** | `PG8` (`VDD_3V3_SENSORS4_EN`) | `PF12` (`SCALED4_V3V3`) | 内部 `I2C4`：悬浮板 BARO1 (`ICP-20100`) + `AT24C64` EEPROM + 核心主板 `BMM150` |
| **SD 域** | `PC13` (`VDD_3V3_SD_CARD_EN`) | — | 板载 MicroSD 卡槽独立电源开关（支持卡死断电硬复位） |
| **MCU/FRAM 核心域** | 常供电（`VDD_5V_IN` → `MP2161GJ-Z` 3.3 V） | `PB1` (`VDD_5V_SENS`，经 1:2 分压) | `STM32H753IIK6` + 32 KB `MB85RS256B` FRAM (`SPI5`) + X1 Pin 84/86 `FMU_VDD_3V3`（仅限核心调试/拉电阻 ≤100 mA，禁供外部长线传感器） |

### 4.3 `STM32H753IIK6`（UFBGA176+25）完整引脚分配表（100% 兼容上游 `Pixhawk6X` / `CUAV-V6X-v2`）

> 下表严格对齐 **ArduPilot 上游量产 `Pixhawk6X` & `CUAV-V6X-v2` 真值**，并已通过 `chibios_hwdef.py` 实跑零冲突验证。

| 功能组 | STM32H753 引脚 | 复用/方向 | 信号名 | 去向（内部 / PAB 引脚） |
| :--- | :--- | :--- | :--- | :--- |
| **时钟/调试/USB** | `PH0 / PH1` | OSC_IN / OUT | `16M_IN / OUT` | 16 MHz 无源温补晶振（3225/2016） |
| | `PC14 / PC15` | OSC32_IN / OUT | `32K_IN / OUT` | 32.768 kHz RTC 晶振（`VBAT` 接 X1.29） |
| | `PA13 / PA14 / NRST` | SWD / RST | `FMU_SWDIO / SWCLK / nRST` | X1.75 / X1.77 / X1.87 |
| | `PA11 / PA12 / PA9` | OTG1 / VBUS | `USB_D_N / USB_D_P / VBUS_SENSE` | X1.78 / X1.76 / X1.80 |
| **IMU1 (SPI1)** | `PA5 / PG9 / PB5 / PI9` | SPI1 + CS | `SCK / MISO / MOSI / ICM45686_CS` | 内部 Domain 1 (`ICM-45686`) |
| **IMU2 (SPI2)** | `PI1 / PI2 / PI3 / PH5 / PA10` | SPI2 + CS + DRDY | `SCK / MISO / MOSI / IIM42652_CS / DRDY` | 内部悬浮 Domain 2 (`IIM-42652` / `ICM-42688-P`) |
| **IMU3 (SPI3)** | `PC10 / PC11 / PB2 / PI4 / PI8 / PI6 / PI7` | SPI3 + 2×CS + 2×DRDY | `SCK / MISO / MOSI / BMI_A_CS / BMI_G_CS / DRDY1,2` | 内部悬浮 Domain 3 (`BMI088`) |
| **FRAM (SPI5)** | `PF7 / PH7 / PF11 / PG7` | SPI5 + CS | `SCK / MISO / MOSI / FRAM_CS` | 内部 `MB85RS256B` (32 KB)，**绝不外引** |
| **MicroSD (SDMMC2)** | `PD6 / PD7 / PB14 / PB15 / PG11 / PB4` | SDMMC2 4-bit | `CK / CMD / D0 / D1 / D2 / D3` | FMUM 板载 TF 自弹座（电源受 `PC13` 控制） |
| **4× I2C** | `PF14 / PF15` | I2C4 (内部) | `I2C4_SCL / SDA` | 内部 Domain 4 (`ICP-20100` + `BMM150` + `AT24C64`) |
| | `PB8 / PB9` | I2C1 (外部) | `I2C1_SCL / SDA` | X1.18 / X1.16（GPS1 罗盘 + POWER1 数字 PMU） |
| | `PF1 / PF0 / PG5` | I2C2 + DRDY | `I2C2_SCL / SDA / BARO_DRDY` | 内部 BARO2 (`BMP581`) + X1.14 / X1.12（GPS2 + POWER2 PMU） |
| | `PA8 / PH8` | I2C3 (外部) | `I2C3_SCL / SDA` | X1.10 / X1.8（外置罗盘 / 空速计 / 倾转编码器） |
| **双路 CAN-FD** | `PD0 / PD1` | FDCAN1 | `CAN1_RX / CAN1_TX` | X1.65 / X1.63（`CANFD_SUPPORTED 8`） |
| | `PB12 / PB13` | FDCAN2 | `CAN2_RX / CAN2_TX` | X1.59 / X1.57（`CANFD_SUPPORTED 8`） |
| **100M 以太网 (RMII)** | `PA1 / PA2 / PC1 / PA7` | RMII | `REF_CLK / MDIO / MDC / CRS_DV` | X2.3 / X2.2 / X2.4 / X2.7 |
| | `PC4 / PC5 / PG13 / PG12 / PB11 / PG15` | RMII + EN | `RXD0 / RXD1 / TXD0 / TXD1 / TX_EN / ETH_PWR_EN` | X2.11 / X2.15 / X2.19 / X2.23 / X2.27 / X2.6（**高有效使能**） |
| **7× 外部 UART + 专用 RC_IN** | `PE8 / PF6 / PF8 / PE10` | UART7 (TELEM1) | `TX / RX / RTS / CTS` | X1.64 / X1.66 / X1.22 / X1.24 |
| | `PC12 / PD2 / PC8 / PC9` | UART5 (TELEM2) | `TX / RX / RTS / CTS` | X1.52 / X1.54 / X1.58 / X1.60 |
| | `PD5 / PA3 / PD4 / PD3` | USART2 (TELEM3) | `TX / RX / RTS / CTS` | X1.40 / X1.42 / X1.46 / X1.48 |
| | `PB6 / PB7` | USART1 (GPS1) | `TX / RX` | X1.36 / X1.34 |
| | `PE1 / PE0` | UART8 (GPS2) | `TX / RX` | X1.28 / X1.30 |
| | `PH13 / PH14` | UART4 (光流/测距/扩展) | `TX / RX` | X1.98 / X1.96 |
| | `PD8 / PD9` | USART3 (DEBUG) | `TX / RX` | X1.69 / X1.71 |
| | `PC6 / PC7` | USART6 (`SERIAL8 RC_IN` / 兼容 IOMCU) | `TX / RX` | X1.72 / X1.70（无 IOMCU 载板直连专用 `RC_IN`，H7 原生支持 CRSF+SBUS 反相；插有 IOMCU 商业载板仍可作 IOMCU 口） |
| **8× AUX PWM** | `PI0 / PH12 / PH11 / PH10` | TIM5_CH4/3/2/1 | `FMU_CH1..4`（**TIM5 组全 4 路支持 BDShot**） | X1.17 / X1.15 / X1.13 / X1.11 |
| | `PD13 / PD14` | TIM4_CH2/3 | `FMU_CH5..6`（**TIM4 组全 2 路支持 BDShot**） | X1.7 / X1.5 |
| | `PH6 / PH9` | TIM12_CH1/2 | `FMU_CH7..8`（PWM / 相机触发） | X1.3 / X1.1 |
| | `PD15` | GPIO OUT | `PWM_VOLT_SEL` (0=3.3V, 1=5V) | X2.26 (`SPARE09`，仅控制非 BDShot 通道) |
| **电源/安全/状态/ADC** | `PA0 / PA4 / PB0 / PF12 / PB1` | ADC1 (1:2 分压) | `SCALED1..4_V3V3 / VDD_5V_SENS` | 内部 4 域 3.3V + 5V 主轨电压自检 |
| | `PC2 (1:2 分压) / PC3` | ADC1 | `ADC1_6V6 / ADC1_3V3` | X1.90 / X1.92（通用外部模拟监测） |
| | `PG1 / PG2 / PG3` | INPUT PULLUP | `nPOWER_IN_A / B / C` | X1.89 / X1.91 / X1.93（三电源有效检测） |
| | `PG10 / PF13 / PG4 / PE15` | **低有效 nEN** / nOC | `HIPOWER_nEN,nOC / PERIPH_nEN,nOC` | X1.81 / X1.83 / X1.35 / X1.37 |
| | `PF5 / PD10 / PE6` | IN / OUT / OUT | `SAFETY_IN / LED_SAFETY / nARMED` | X1.21 / X1.23 / X1.85（无 IOMCU 载板直连 `GPS1 Pin6/7` 安全开关与灯） |
| | `PB10 / PF9 / PI5` | OUT / TIM14 / TIM8 | `HEATER_EN / BUZZER_1 / FMU_PPM_IN` | 内部加热 / X1.4 / X1.39 |
| | `PE3 / PE4 / PE5` | OD OUT | `nLED_RED / GREEN / BLUE` | FMUM 顶面三色状态灯（DS-010 标准定位） |
| | `PE11` | INPUT PULLUP `GPIO(58)` | `FMU_CAP1 (ESTOP_STAT_IN)` | X1.97（商业 Pixhawk 6X 原生兼容输入脚！） |
| | `PH2 / PC0 / PG0` | GPIO | `SPEKTRUM_PWR / NFC / HW_DRV` | X1.33 / X2.48 / X1.25 |

### 4.4 PAB 总线连接器 X1 (100P) & X2 (50P) 逐针合同（严格对齐 DS-010 v0.7）

#### X1 — 100-Pin 主总线（FMUM: `DF40C-100DP-0.4V(51)` ↔ 载板: `DF40HC(3.0)-100DS-0.4V(58)`）
| 奇脚 | 信号名 | 偶脚 | 信号名 | 奇脚 | 信号名 | 偶脚 | 信号名 |
|---:|---|---:|---|---:|---|---:|---|
| 1 | `FMU_CH8` | 2 | `GND` | 51 | `VDD_5V_IN` | 52 | `UART5_TX_TELEM2` |
| 3 | `FMU_CH7` | 4 | `BUZZER_1` | 53 | `VDD_5V_IN` | 54 | `UART5_RX_TELEM2` |
| 5 | `FMU_CH6` | 6 | `GND` | 55 | `VDD_5V_IN` | 56 | `GND` |
| 7 | `FMU_CH5` | 8 | `I2C3_SDA` | 57 | `CAN2_TX` | 58 | `UART5_RTS_TELEM2` |
| 9 | `GND` | 10 | `I2C3_SCL` | 59 | `CAN2_RX` | 60 | `UART5_CTS_TELEM2` |
| 11 | `FMU_CH4` | 12 | `I2C2_SDA` | 61 | `GND` | 62 | `GND` |
| 13 | `FMU_CH3` | 14 | `I2C2_SCL` | 63 | `CAN1_TX` | 64 | `UART7_TX_TELEM1` |
| 15 | `FMU_CH2` | 16 | `I2C1_SDA` | 65 | `CAN1_RX` | 66 | `UART7_RX_TELEM1` |
| 17 | `FMU_CH1` | 18 | `I2C1_SCL` | 67 | `GND` | 68 | `GND` |
| 19 | `GND` | 20 | `GND` | 69 | `USART3_TX_DEBUG` | 70 | `USART6_RX_FROM_IO` |
| 21 | `FMU_SAFETY_SWITCH_IN` | 22 | `UART7_RTS_TELEM1` | 71 | `USART3_RX_DEBUG` | 72 | `USART6_TX_TO_IO` |
| 23 | `FMU_nSAFETY_LED_OUT` | 24 | `UART7_CTS_TELEM1` | 73 | `GND` | 74 | `GND` |
| 25 | `HW_VER_REV_DRIVE` | 26 | `GND` | 75 | `FMU_SWDIO` | 76 | `USB_D_P` |
| 27 | `HW_VER_SENSE` | 28 | `UART8_TX_GPS2` | 77 | `FMU_SWCLK` | 78 | `USB_D_N` |
| 29 | `V_RTC_BAT` | 30 | `UART8_RX_GPS2` | 79 | `GND` | 80 | `VBUS_SENSE` |
| 31 | `GND` | 32 | `GND` | 81 | `VDD_5V_HIPOWER_nEN` | 82 | `GND` |
| 33 | `VDD_3V3_SPEKTRUM_EN` | 34 | `USART1_RX_GPS1` | 83 | `VDD_5V_HIPOWER_nOC` | 84 | `FMU_VDD_3V3` |
| 35 | `VDD_5V_PERIPH_nEN` | 36 | `USART1_TX_GPS1` | 85 | `nARMED` | 86 | `FMU_VDD_3V3` |
| 37 | `VDD_5V_PERIPH_nOC` | 38 | `GND` | 87 | `FMU_nRST` | 88 | `GND` |
| 39 | `FMU_PPM_INPUT` | 40 | `USART2_TX_TELEM3` | 89 | `nPOWER_IN_A` | 90 | `ADC1_6V6` |
| 41 | `GND` | 42 | `USART2_RX_TELEM3` | 91 | `nPOWER_IN_B` | 92 | `ADC1_3V3` |
| 43 | `GND` | 44 | `GND` | 93 | `nPOWER_IN_C` | 94 | `GND` |
| 45 | `GND` | 46 | `USART2_RTS_TELEM3` | 95 | `GND` | 96 | `UART4_RX` |
| 47 | `GND` | 48 | `USART2_CTS_TELEM3` | 97 | `FMU_CAP1 (ESTOP_STAT)` | 98 | `UART4_TX` |
| 49 | `VDD_5V_IN` | 50 | `GND` | 99 | `GND` | 100 | `GND` |

#### X2 — 50-Pin 扩展总线（FMUM: `DF40C-50DP-0.4V(51)` ↔ 载板: `DF40HC(3.0)-50DS-0.4V(51)`）
| 奇脚 | 信号名 | 偶脚 | 信号名 | 奇脚 | 信号名 | 偶脚 | 信号名 |
|---:|---|---:|---|---:|---|---:|---|
| 1 | `GND` | 2 | `ETH_MDIO` | 27 | `ETH_TX_EN` | 28 | `NC (SPARE10)` |
| 3 | `ETH_REF_CLK` | 4 | `ETH_MDC` | 29 | `GND` | 30 | `NC (SPARE11)` |
| 5 | `GND` | 6 | `ETH_POWER_EN` | 31 | `SPI6_MISO_EXT` (预留) | 32 | `NC (SPARE12)` |
| 7 | `ETH_CRS_DV` | 8 | `GND` | 33 | `SPI6_MOSI_EXT` (预留) | 34 | `GND` |
| 9 | `GND` | 10 | `NC (ETH_RX_ER)` | 35 | `SPI6_SCK_EXT` (预留) | 36 | `NC (SPARE14)` |
| 11 | `ETH_RXD0` | 12 | `NC (ETH_nINT)` | 37 | `GND` | 38 | `NC (SPARE15)` |
| 13 | `GND` | 14 | `GND` | 39 | `SPI6_nRST_EXT` | 40 | `NC (CAN3_TX 预留)` |
| 15 | `ETH_RXD1` | 16 | `NC (FMU_CH9 预留)` | 41 | `SPI6_nCS1_EXT` | 42 | `NC (CAN3_RX 预留)` |
| 17 | `GND` | 18 | `NC (FMU_CH10 预留)` | 43 | `SPI6_nCS2_EXT` | 44 | `NC (PG6 保留不接)` |
| 19 | `ETH_TXD0` | 20 | `NC (FMU_CH11 预留)` | 45 | `SPI6_DRDY2_EXT` | 46 | `GND` |
| 21 | `GND` | 22 | `NC (FMU_CH12 预留)` | 47 | `SPI6_DRDY1_EXT` | 48 | `NFC_GPIO` |
| 23 | `ETH_TXD1` | 24 | `GND` | 49 | `SPIX_SYNC` | 50 | `NC (PH11)` |
| 25 | `GND` | 26 | `PWM_VOLT_SEL (SPARE09)` | — | — | — | — |

### 4.5 板 1 关键 BOM 与 PCB 工艺约束
- **PCB 工艺**：**6 层或 8 层板（推荐嘉立创 6 层免费盘中孔 VIPPO）**，0.65 mm BGA176 NSMD 焊盘（0.32 mm），过孔 0.15/0.30 mm 树脂塞孔电镀盖帽；中心 25 颗地焊球直连内层完整 GND 散热。
- **核心器件**：`STM32H753IIK6` (UFBGA176)、`ICM-45686`、`IIM-42652`（或 `ICM-42688-P`）、`BMI088`、`ICP-20100` + `BMP581`、`BMM150`、`MB85RS256BPNF` (32 KB FRAM)、`AT24C64`、`TPS7A2033PDBVR` ×4、`MP2161GJ-Z`、`DF40C-100DP-0.4V(51)`、`DF40C-50DP-0.4V(51)`。

---

## 5. 板 2：通用工业/倾转载板 (`CARRIER-V6X-IND`, CAN-First 无 IOMCU 精简版) 规格

外廓推荐 **62 × 42 mm**（6 层板，四角 M3 安装孔；装入 CNC 屏蔽外壳并刚性固定于机架；主动力以双路 CAN-FD 为核心，取消仅对固定翼有价值的 `STM32F103` IOMCU 与 8 路 MAIN 大排针，完全对齐 `ARKV6X` 现代多旋翼/工业路线）。

### 5.1 10 A 级双电源砖 OR-ing、独立 USB 逻辑供电与三域隔离 5 V 树
```text
[POWER1 (Molex CLIK-Mate 2.0mm 6P, 5.3V×2)] ──▶ SMBJ5.8A ──▶ [LM74700-Q1 + AON7544 (10A)] ─┐
[POWER2 (Molex CLIK-Mate 2.0mm 6P, 5.3V×2)] ──▶ SMBJ5.8A ──▶ [LM74700-Q1 + AON7544 (10A)] ─┴─▶ [VDD_5V_MAIN (≥10A, 压降<30mV)]
                                                                                                    │
  ├─▶ [TPS259533DSGR #1] (5.7V 钳位 + 2.0A 限流 + 低有效 /EN ← PG10, /FLT → PF13) ──▶ VDD_5V_HIPOWER (TELEM1/2, GPS1, Buzzer, GPS1独立3V3 LDO)
  ├─▶ [TPS259533DSGR #2] (5.7V 钳位 + 2.0A 限流 + 低有效 /EN ← PG4,  /FLT → PE15) ──▶ VDD_5V_PERIPH  (CAN1/2, GPS2, TELEM3, UART4, I2C, RC)
  └─▶ [LM66100 #1 (主源优先)] ──┐
                                ├─▶ [VDD_5V_FMU] (仅直供 PAB X1.49/51/53/55 核心板，无外设挂接)
[USB Type-C VBUS] ─▶ [LM66100 #2] ─┘  (单插 USB 仅给核心逻辑供电调参，不拖带 HIPOWER/PERIPH，杜绝电脑 USB 过流掉电！)

[外部独立 BEC / 5V~8.4V 舵机电源] ──▶ [VSERVO 独立轨]（与上述全部 5V 轨物理隔离，可选经分压接入 X1.90 ADC1_6V6 监测）
```
- **核心纠偏（设计裁决）**：
  1. `POWER1/2` 采用 **Molex CLIK-Mate 2.0 mm 6P（`502494-0670` 侧出 / `502443-0670` 直立，双脚 6 A 载流，直插市售 Holybro PM02D/PM03D/CUAV PMU，物理杜绝与 1.25 mm GH 串口混插）**，线序严格对齐 **`3:SCL, 4:SDA`**！
  2. 主电源切换采用 **双路 `LM74700-Q1` + 低阻 N-MOS (`AON7544`, 3 mΩ)**；USB-C 仅向 `VDD_5V_FMU` 供电。
  3. 外设限流开关严格采用 **5.7 V 钳位 + 低有效 `/EN` 的 `TPS259533DSGR`**（与 FMU `PG10/PG4 OUTPUT LOW` 极性 100% 匹配，严禁使用高有效 `TPS259531` 或 3.8 V 钳位 `TPS259521`！）。
  4. `GPS1 Pin 8 (3.3 V)` 由载板独立 `AP2112K-3.3` 从 `VDD_5V_HIPOWER` 降压供给，**绝不直连 `FMU_VDD_3V3 (X1.84/86)`**。
- **电源有效监测与 RTC 备份**：三路输入经比较器输出低有效 `nPOWER_IN_A / B / C` 至 PAB X1.89/91/93；载板配贴片超级电容或 `CR1220` 接 X1.29 (`V_RTC_BAT`)。

### 5.2 无 IOMCU 精简架构与专用 `RC_IN` / 安全开关直连（对齐 `ARKV6X`）
- **为什么取消 IOMCU**：多旋翼 / X8 / 倾转 / 全驱动失去飞控混控无法纯手动直通滑翔，取消 `STM32F103` IOMCU 后少一颗 MCU、少一半排针与缓冲器、消除 FMU↔IOMCU 串口延迟与安全开关争抢，且 **100% 兼容市售 Pixhawk 6X 核心板（设 `BRD_IO_ENABLE=0`）**。
- **专用双向 `RC_IN`（零外部反相芯片，释放 `UART4`）**：PAB X1.70/72 (`USART6_RX/TX`) 直接引出至独立 5P `RC_IN` 座（ArduPilot 默认 `DEFAULT_SERIAL8_PROTOCOL = SerialProtocol_RCIN`）。借助 STM32H7 `USART6` 原生硬件 RX/TX 反相能力，**单口同时原生支持 ELRS CRSF（双向遥测）与反相 SBUS / FPort / SRXL2**，另同座并联引出 `X1.39 (FMU_PPM_INPUT)` 兼容传统 PPM；`UART4` 彻底释放给串口光流/测距/倾转遥测。
- **安全开关直连 FMU**：`GPS1 Pin6/7` 直接连至 PAB `X1.21 (SAFETY_IN)` 与 `X1.23 (LED_SAFETY)`，无双驱动短路隐患，且与常闭 `E-STOP` 完全独立。

### 5.3 8 路 FMU 直出缓冲执行器 + 统一低有效 `/OE` 纯硬件 `E-STOP`
- **排针布局**：标准 **2.54 mm 3×8 侧出排针**（上 `GND` / 中独立 `VSERVO` / 下 `SIG`，对应 `FMU_CH1..8`）：
  - **6 路双向 DShot 兼 PWM 通道（`CH1..6`: `TIM5` 4 路 + `TIM4` 2 路）**：经 **一颗低阻双向模拟总线开关 `SN74CB3Q3245PWR`（5 Ω 导通电阻、低有效 `/OE`、锁定 3.3 V AM32/DShot 标准电平）+ `33 Ω` 串阻 + `ESD5Z3V3` + 输出端 `100 kΩ` 弱下拉**。直接兼容四/六旋翼成品 AM32 双向 DShot 电调，或用于倾转伺服/辅助执行器。
  - **2 路 3.3 V / 5 V 强推 PWM / 触发通道（`CH7..8`: `TIM12`）**：经 **一颗 `SN74LVC8T245PWR`（或 2 路 `SN74LVC2T45` + 独立 `/OE` 门控，支持 3.3 V / 5 V 强推切换 + `22 Ω` + 输出端 `10 kΩ` 下拉）**，强推 5 V 工业大扭力倾转舵机、弹射开伞器或相机硬触发；电平经 3 焊盘跳线选 `3.3V` / `5V` / `AUTO (X2.26 PWM_VOLT_SEL)`。
  - **8 路以上扩展**：需要 >8 路 PWM/DShot 时，通过标准 `CAN1/2` 挂载外置 DroneCAN→PWM 节点（如 `mRoCANPWM`）实现无限路数扩展。
- **硬件常闭 `E-STOP` 急停联动（100% 故障安全 + 兼容商业 6X）**：
  - 专设物理异型 **JST-XH 4P (2.5 mm)** 锁紧座，串联乘员急停 + 地面安全员急停（常闭触点 NC；**拔掉插头或断线即触发急停**，台架调试插短接环）。
  - 触发时双通道联动：① **纯硬件**拉高 `CH1..8` 缓冲芯片的低有效 `/OE` 引脚 → **全部 8 路输出在微秒级断开并由输出端下拉电阻归零**（即使 MCU 死机亦绝对切断！）；② 经 `1 kΩ` 限流保护将急停状态送入 **`X1.97 (FMU_CAP1 = PE11 INPUT PULLUP GPIO(58))`**（商业 Pixhawk 6X 原生即为输入脚，零总线短路风险！），触发飞控停发 DroneCAN `RawCommand`（200 ms 内触发 VESC / AI8051U 电调看门狗停机）。

### 5.4 双路高耐压 CAN-FD 与 100M 以太网
- **双路 CAN-FD（`CAN1A/1B` + `CAN2A/2B`，每路双口 4P JST-GH 菊花链）**：
  - **架构裁决（隔离边界清晰化）**：载板双路 CAN 统一采用高故障耐压 **`TCAN1044VDRBRQ1`**（5 Mbps CAN-FD、3.3 V VIO、±58 V 总线耐压、±30 V 共模范围）+ `NUP2105LT1G` ESD + 拨码可选 `120 Ω` 端接，保持 100% 兼容 Dronecode Pin 1 = `VDD_5V_PERIPH`（直接为 CAN GPS / CAN PMU / `CAN2ESCBUS-G474` 供电，不产生隔离栅短路矛盾）。
  - **高压 18S 适配**：每路 CAN 座 Pin 1 (`5V`) 配 **0 Ω / 跳线断开位**；`TiltX8-Kart` 自制 18S VESC 电调自身已带板载隔离 CAN-FD，直接断开该路 Pin 1 5V 即可互联；若未来接入非隔离第三方高压 VESC，在外部串入独立 CAN 电气隔离模块（配独立隔离电源），保持通用载板简洁可靠。
- **100M 以太网（直连 Jetson / RPi 伴随计算机）**：
  - **`LAN8742A-CZ`** RMII PHY，采用 **25 MHz 晶振（`XTAL1/XTAL2`）+ `nINTSEL=0` 绑定（内部 PLL 输出 50 MHz `nINT/REFCLKO` 经 `33 Ω` 串阻送往 PAB X2.3 `ETH_REF_CLK`）**，单晶振免时钟偏斜；电源/复位使能脚接 PAB X2.6 (`ETH_POWER_EN`，**高有效使能**，与 ArduPilot `AP_Networking_ChibiOS` 一致）；经 `HX1188NL` 网络变压器 + `SRV05-4` ESD 引至 **4P JST-GH `ETH` 口**（变压器下方净空无铺铜）。

### 5.5 载板外部连接器逐针清单（100% 遵循 Dronecode DS-009，零混插风险）

| 丝印 | 座型（防呆） | 逐针定义（Pin 1 起，红线在 Pin 1） | 所属电源域 | 典型用途 |
| :--- | :--- | :--- | :--- | :--- |
| `POWER1` | **Molex CLIK-Mate 2.0mm 6P** | `1:5.3V, 2:5.3V, 3:I2C1_SCL, 4:I2C1_SDA, 5:GND, 6:GND` | 主电源输入 A | 数字电源砖 1（6A 载流，直插 PM02D/PM03D，6S–18S+） |
| `POWER2` | **Molex CLIK-Mate 2.0mm 6P** | `1:5.3V, 2:5.3V, 3:I2C2_SCL, 4:I2C2_SDA, 5:GND, 6:GND` | 主电源输入 B | 冗余数字电源砖 2 |
| `USB_C` | Type-C 16P | USB 2.0 FS + CC 5.1k + `USBLC6-2SC6` | 仅 `VDD_5V_FMU` | 调参 / MAVLink / Bootloader |
| `GPS1_SAFE` | JST-GH **10P** | `1:5V, 2:TX1, 3:RX1, 4:SCL1, 5:SDA1, 6:FMU_SAFE_IN, 7:FMU_SAFE_LED, 8:3V3_GPS(独立LDO), 9:BUZ_DRV(NMOS), 10:GND` | `HIPOWER` | 主 GPS/RTK + 安全开关（直连 FMU X1.21/23）+ 外置蜂鸣器 |
| `GPS2` | JST-GH **6P** | `1:5V, 2:TX8, 3:RX8, 4:SCL2, 5:SDA2, 6:GND` | `PERIPH` | 副 GPS（双天线移动基线定向，抗 18S 磁干扰） |
| `TELEM1` | JST-GH **6P** | `1:5V, 2:TX7, 3:RX7, 4:CTS7, 5:RTS7, 6:GND` | `HIPOWER` | 主数传电台（带流控） |
| `TELEM2` | JST-GH **6P** | `1:5V, 2:TX5, 3:RX5, 4:CTS5, 5:RTS5, 6:GND` | `HIPOWER` | 副数传 / 伴随计算机串口备份（带流控） |
| `TELEM3` | JST-GH **6P** | `1:5V, 2:TX2, 3:RX2, 4:CTS2, 5:RTS2, 6:GND` | `PERIPH` | 副遥控 (双链路冗余) / OSD / 载荷（带流控） |
| `UART4_I2C3` | JST-GH **6P** | `1:5V, 2:TX4, 3:RX4, 4:SCL3, 5:SDA3, 6:GND` | `PERIPH` | 串口光流 (`MTF-01`/`LC302`) / 测距 + I2C3（倾转 `AS5600` 编码器） |
| `CAN1A / 1B` | 2× JST-GH **4P** | `1:5V(可跳线断), 2:CAN1_H, 3:CAN1_L, 4:GND` | `PERIPH` | 主动力 CAN-FD（VESC / DroneCAN AM32 / `CAN2ESCBUS` 小板） |
| `CAN2A / 2B` | 2× JST-GH **4P** | `1:5V(可跳线断), 2:CAN2_H, 3:CAN2_L, 4:GND` | `PERIPH` | 冗余 CAN-FD（`TiltX8` 备份总线 / CAN 倾转伺服 / CAN PMU） |
| `ETH` | JST-GH **4P** | `1:TX+, 2:TX-, 3:RX+, 4:RX-`（无供电，丝印醒目标注） | 隔离变压器 | 100BASE-TX 伴随计算机（Jetson / ROS2 / DDS） |
| `I2C_EXT` | JST-GH **4P** | `1:5V, 2:SCL3, 3:SDA3, 4:GND`（严格 DS-009 5V） | `PERIPH` | 外置 I2C 扩展（罗盘 / RGB LED / 空速计） |
| `RC_IN` | JST-GH **5P** | `1:5V, 2:USART6_TX(CRSF), 3:USART6_RX(CRSF/SBUS), 4:FMU_PPM_IN, 5:GND` | `PERIPH` | 专用主遥控（5P 独有防呆！H7 原生反相同吃 ELRS CRSF 双向与 SBUS/PPM） |
| `ADC_AUX` | JST-GH **4P** | `1:5V, 2:ADC1_6V6, 3:ADC1_3V3, 4:GND` | `PERIPH` | 模拟空速计 / 外部 `VSERVO` 或倾转电位计监测 |
| `E-STOP` | **JST-XH 4P (2.5mm)** | `1:GND, 2:ESTOP_LOOP_NC, 3:ESTOP_STAT, 4:3V3_REF` | 逻辑域 | 物理异型 2.5 mm 座，串接乘员/地面急停蘑菇头 |
| `DEBUG` | **JST-SH 10P (`SM10B`)** | 严格 DS-009 Debug Full (`1:3V3, 2:TX3, 3:RX3, 4:SWDIO, 5:SWCLK, ..., 10:GND`) | `FMU_3V3` | 1.0 mm SH 异型座，防与 GH 互插 |
| `FMU_CH1..8` | 2.54mm 3×8 排针 | 上 `GND` / 中独立 `VSERVO` / 下 `SIG` | 独立 `VSERVO` | 6 路 BDShot (`CH1..6`) + 2 路 3.3/5V PWM (`CH7..8`) |

### 5.6 衍生载板裁剪指南（五寸紧凑载板 `CARRIER-V6X-MINI`）
若需将同一颗 `FMUM-H753` 装入现有五寸全驱动六旋翼（25 mm 净高 / 44×44 mm / 30.5×30.5 M3 孔），裁出 4 层轻量载板：
- 保留：PAB X1 100P（可省略 X2 50P）、单 PDB 5V + USB 理想二极管、`TPS259533`、双 `TCAN1044V`（CAN1/2 各 1 个 4P GH）、`GPS1 (6P)`、`TELEM1 (6P)`、`UART4 (4P ELRS/光流)`、6–8 路紧凑 AUX PWM（经 `33 Ω` 直出）、安全开关接 `X1.21/23`。
- 裁剪：省去 `STM32F103` IOMCU、省去 `LAN8742A` ETH、省去 2.54 mm 16 路大排针。总叠高约 **17 mm < 25 mm 净高**。

---

## 6. 板 3：外置 DroneCAN → AI8051U UART 广播转换小板 (`CAN2ESCBUS-G474`) 规格

### 6.1 定位与硬件架构
- **尺寸与工艺**：**28 × 22 mm**，4 层板（L1 元件/信号、L2 GND、L3 电源、L4 信号/连接器），整板质量 < 5 g，四角 Ø2.2 mm 固定孔。
- **主控 MCU**：**`STM32G474CET6`**（LQFP48/UFQFPN48，512 KB Flash，128 KB RAM，170 MHz，原生 FDCAN1 + DMAMUX；与 `TiltX8-Kart` 自制 VESC 电调同系列，支持 ArduPilot `AP_Periph` 与 DroneCAN 在线刷机）。
- **电源保护（已按 5.3 V Pixhawk CAN 轨校准）**：从 CAN 4P 座取 5 V，经 **`SMAJ5.8A` TVS**（$V_{RWM}=5.8\text{ V} > 5.5\text{ V}$ 避免 5.3 V 轨漏电）与 **理想二极管 `LM66100DCKR`**（< 20 mV 压降，彻底消除肖特基 0.4 V 压降导致 `TCAN1044V` 4.5 V UVLO 关断的风险！）后，一路直供 `TCAN1044V` `VCC` 与两颗 `SN74LVC1T45` B 侧，一路经 `AP2112K-3.3` 稳压 3.3 V 供 G474 与 `TCAN1044V` VIO。**不向 3×3P 电调座输出电源（仅信号 + 硬地）**。

### 6.2 `STM32G474CET6` 完整引脚分配表（`chibios_hwdef.py` 实跑零冲突、`SHARED_DMA_MASK = 0`）

| 功能组 | 引脚 | 复用/功能 | 外围电路 |
| :--- | :--- | :--- | :--- |
| **时钟/复位/SWD** | `PF0 / PF1` | OSC_IN / OUT | 8 MHz 晶振（3225，与 `mRoCANPWM-M10126` 模板同源） |
| | `PA13 / PA14 / NRST` | SWD / RST | 6P JST-SH Debug 座（DS-009 Mini：`3V3, TX2, RX2, SWDIO, SWCLK, GND`） |
| **CAN-FD 总线** | `PA11 / PA12` | `CAN1_RX / TX` (FDCAN1) | **`TCAN1044VDRBRQ1`**（VIO=3.3V，5 Mbps）+ `NUP2105` + 可选 120 Ω 焊盘 → **2× 标准 Dronecode 4P JST-GH 菊花链** |
| **AI8051U 串口总线** | `PA9 / PA10` | `USART1_TX / RX` (DMAMUX 独占 DMA) | 500000 baud（0.00% 误差）：<br>• **TX**：`PA9` → `SN74LVC1T45 #1` (3.3V→5V) → `22 Ω` → `PESD5V0S1BA` → 3× `GH1.25-3P` `Pin2`<br>• **RX**：3× `GH1.25-3P` `Pin1` → **2.2 kΩ 上拉至 5V（默认装）/ 2.2 kΩ 下拉（DNP 二选一，严禁双装）** → `SN74LVC1T45 #2` (5V→3.3V) → `PA10`<br>• **GND**：3× `GH1.25-3P` `Pin3` 直连数字地（无软地电阻、无 R30 跨接） |
| **调试串口** | `PA2 / PA3` | `USART2_TX / RX` (NODMA) | 引至 6P JST-SH Debug，115200 baud 诊断日志 |
| **状态与监测** | `PB0 / PB1 / PB2` | LED×2 / 跳线 IN | 双色状态灯；`PB2` 跳线选 UART 校验位（默认高=8-O-1 兼容现固件，接地=8N1） |
| | `PA0` | ADC1 (`SCALE 2`) | 经 `10k/10k` 1:2 分压监测 CAN 5 V 轨电压并经 `NodeStatus` 上报 |

### 6.3 DroneCAN ↔ `ESC Bus v1` 协议桥接与时序预算
- **下行控制**：飞控仅配标准参数 `CAN_P1_DRIVER=1`, `CAN_D1_PROTOCOL=1`, `CAN_D1_UC_ESC_BM=63`（零定制代码）。小板订阅 `uavcan.equipment.esc.RawCommand`（6 路归一化指令映射至 `thr[0..5] = 0..255`），以 **1 kHz** 经 `USART1` DMA 发送 16 B `CTRL (0x01)` 并轮询 1 路节点；超过 **100 ms** 无新 CAN 指令即清零 `ARM` 位与油门（与 AI8051U 100 ms 硬件看门狗双保险）。
- **上行遥测**：每 1 ms 超帧接收 22 B `TEL (0x02)`（8-O-1 总占 836 µs < 1000 µs；8N1 仅 760 µs），6 路全刷新 166 Hz；打包为标准 **`uavcan.equipment.esc.Status`** 按每路 30–50 Hz 回发至 CAN 总线（1 Mbps 总线占用 < 4%），直接驱动 ArduPilot 动态陷波滤波与电池/故障监测。
- **防呆红线**：全套件中**仅 `CAN2ESCBUS-G474` 这一块小板保留 `GH1.25-3P` 座**（载板 `RC_IN` 采用独有 5P GH 座），物理杜绝高压/电调/接收机误插。

---

## 7. ArduPilot `chibios_hwdef.py` 实跑验证记录（Rev 1.2）

使用 `/home/Sighthesia/0_Files/Projects/Drone/ardupilot/libraries/AP_HAL_ChibiOS/hwdef/scripts/chibios_hwdef.py` 对修订后的全套件目标完成实跑验证，全部返回 **exit=0** 且无弃用宏冲突：

| 验证目标 | MCU 模型 | 结果 | 关键产出证据 |
| :--- | :--- | :--- | :--- |
| **`FMUM-H753` App (Rev 1.2 无 IOMCU)** | `STM32H753xx` | **PASS (exit=0)** | `#define HAL_CANFD_SUPPORTED 8`、`env USE_ALT_RAM_MAP 1`、`USART6` 专用 `RC_IN`、`HAL_GPIO_ETH_ENABLE 113`、`HAL_EKF_IMU_MASK_DEFAULT 7`、`#error=0` |
| **`FMUM-H753` BL** | `STM32H753xx` | **PASS (exit=0)** | `SHARED_DMA_MASK = 0`、`#error=0` |
| **`CAN2ESCBUS-G474` App** | `STM32G474xx` | **PASS (exit=0)** | `#define HAL_CANFD_SUPPORTED 5`、`SHARED_DMA_MASK = 0`、无弃用宏 |
| **`CAN2ESCBUS-G474` BL** | `STM32G474xx` | **PASS (exit=0)** | `SHARED_DMA_MASK = 0`、`#error=0` |

---

## 8. 留给实施与投板阶段的事项（What's Left to the Builder）

1. **EasyEDA Pro 分批建工程与原生审计**：按 **Phase 1（`CARRIER-V6X-IND` + `CAN2ESCBUS-G474`）→ Phase 2（`FMUM-H753`）** 独立建工程；投板前必须执行 EasyEDA 原生 DRC 零 error + 自动网表脚本全量复核（特别核查 10k/10k ADC 分压、`TPS259533` 低有效使能、CLIK-Mate 6P `3:SCL/4:SDA`）。
2. **BDShot 模拟开关台架实测**：首板验证 `SN74CB3Q3245` + `33 Ω` + `100 kΩ` 下拉组合在 BDShot600 下的正向/反向 GCR 波形边沿（目标上升时间 < 50 ns）及 `/OE` 急停切断响应时间。
3. **AI8051U 回传二极管极性实测**：投 `CAN2ESCBUS-G474` 前实测现有电调板 `D1/D6 (BAT54WS)` 极性，锁定上拉/下拉二选一贴装 BOM。
4. **`FMUM-H753` 悬浮减震结构 CAD**：完成 31.8×38.8×14.6 mm 铝壳（贴合 H753 散热）+ 硅胶泡棉悬浮腔体设计，避开 `TiltX8-Kart` 36 寸桨叶基频（~40–65 Hz）与五寸机高频。
5. **ArduPilot 代码落地**：在个人 fork 中新增 `FMUM_H753` 与 `CAN2ESCBUS_G474`（`AP_Periph` + `ESC Bus v1` UART 后端）并完成 `waf` 全量编译。
