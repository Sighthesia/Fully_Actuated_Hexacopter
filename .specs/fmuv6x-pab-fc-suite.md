# FMUv6X PAB 通用商业飞控套件硬件规格验收清单

状态：规格书（Rev 1.1）已获批准，已生成实施计划 `docs/superpowers/plans/2026-12-06-fmuv6x-pab-fc-suite-plan.md`。

## 硬约束
1. 三板联动一次成稿：**① PAB 核心板 (`FMUM-H753`)**、**② 通用工业/倾转载板 (`CARRIER-V6X-IND`)**（含五寸轻量载板衍生裁剪规则）、**③ DroneCAN→AI8051U UART 转换小板 (`CAN2ESCBUS-G474`)**。
2. 核心板与载板严格对齐 **Pixhawk DS-010 (PAB X1 100P + X2 50P)**、**DS-012 (FMUv6X)** 与 **DS-009 (Dronecode 连接器标准)**，做到核心板与商业 Holybro Pixhawk 6X / CUAV V6X 物理和电气可互换。
3. 彻底清理非主流遗留接口与旧板硬缺陷（禁用 `TPS259521`/`TPS259531`、禁用 `SIT1050TK`、禁用 `TXS0108E`+10k 下拉组合、零 DVP/裸 SPI 外挂、主板零 3P ESC 串口座）。
4. 目标覆盖六旋翼/X8/倾转/全驱动（AM32 BDShot/DroneCAN + VESC CAN-FD），并满足 `TiltX8-Kart`（98.4 kg、18S 74.7 V、双 CAN-FD、2 路倾转+编码器、硬件急停/安全开关、未来双核心板冗余演进）硬件边界。

## 可验证验收标准（AC）
- [x] **AC-01 PAB 总线与连接器标准合规**：X1 (100P `DF40C-100DP` / `DF40HC(3.0)-100DS`) 与 X2 (50P `DF40C-50DP` / `DF40HC(3.0)-50DS`) 全引脚已严格对照 `DS-010` 逐针给出；载板全部外部座严格遵守 `DS-009`（`POWER1/2` 采用 Molex CLIK-Mate 2.0 mm 6P 且 `3:SCL, 4:SDA`，`DEBUG` 采用 1.0 mm JST-SH 10P，`E-STOP` 采用 2.5 mm JST-XH 4P）。
- [x] **AC-02 核心板 (`FMUM-H753`) `chibios_hwdef.py` 实跑零冲突**：基于 `STM32H753IIK6`（2 MB Flash，UFBGA176）实跑 `FMUM-H753` App & BL 均 `exit=0`，`HAL_CANFD_SUPPORTED=8` 无重复、`#error=0`，且全引脚兼容上游 `Pixhawk6X` / `CUAV-V6X-v2`。
- [x] **AC-03 载板无 IOMCU 精简架构兼容上游标准（Rev 1.2）**：按 `ARKV6X` 路线取消载板 IOMCU，`USART6 (X1.70/72)` 转为专用 `RC_IN`（H7 原生反相同吃 CRSF+SBUS），安全开关直连 `X1.21/23`，保留 FMU 直出 8 路缓冲输出（6 路 BDShot + 2 路 3.3/5V PWM），核心板仍 100% 兼容商业 Pixhawk 6X。
- [x] **AC-04 转换小板 (`CAN2ESCBUS-G474`) `chibios_hwdef.py` 实跑零冲突**：基于 `STM32G474CET6`（512 KB Flash）实跑 App & BL 均 `exit=0`、`SHARED_DMA_MASK=0`、`HAL_CANFD_SUPPORTED=5` 无弃用宏；已给出 DroneCAN ↔ ESC Bus v1 帧映射与 1 kHz 时序预算。
- [x] **AC-05 电源与安全完整性**：双 6P 2.0 mm 电源砖经双 `LM74700-Q1` 10 A 理想二极管 OR-ing；USB-C 经 `LM66100` 仅供电 `VDD_5V_FMU`；三域隔离 5 V 采用低有效 `/EN` + 5.7 V 钳位 `TPS259533DSGR`；核心板全部 `SCALE(2)` ADC 明确 10k/10k 1:2 分压；8 路执行器（6 路 `SN74CB3Q3245` BDShot + 2 路 `SN74LVC8T245`/2T45 PWM）统一低有效 `/OE` 硬件急停封锁，急停状态反馈至商业 6X 兼容脚 `X1.97 (FMU_CAP1)`；转换小板用 `SMAJ5.8A` + `LM66100`。
- [x] **AC-06 BOM 与工艺可执行性**：三板核心 IC、连接器、封装与 PCB 6 层 VIPPO / 4 层工艺约束全部给出具体型号，且 `FMUM-H753` 磁力计已修正为超薄 `BMM150` 规避 `RM3100` 高度冲突。
- [x] **AC-07 独立 Builder 审查闭环**：独立只读评审员（`c8600401-ac1e-4ad8-8fde-fda60cb227a0`）检出的 10 项电气/引脚/协议硬缺陷已 100% 修复闭环，5 项工程裁决已在规格书中明确标注并随汇报交用户确认。
