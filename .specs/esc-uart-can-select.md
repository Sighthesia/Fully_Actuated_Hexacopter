# ESC 插座 UART / CAN1 装配互斥

状态：P3 已保存并重开回读，两档装配的原生网表检查通过。板级验证待样板。

## 接线与装配

J4–J6 的三个插座共用 `ESC_PORT_1` / `ESC_PORT_2`，整组一次选定；每座 3 脚和原接地焊片不改。J4–J6 不提供板载电源。四个选配电阻位于 P3 的 `UART PORTS` 框内，均为 0603、0 Ω（立创 `C21189`）。

| 位号 | 器件两端 | 默认 UART 版 | CAN1 版 |
| --- | --- | --- | --- |
| `R52` | `ESC_PORT_1` ↔ `ESC_RX_5V` | 装 | DNP |
| `R53` | `ESC_PORT_2` ↔ `ESC_TX_5V` | 装 | DNP |
| `R54` | `ESC_PORT_1` ↔ `CAN1_H` | DNP | 装 |
| `R55` | `ESC_PORT_2` ↔ `CAN1_L` | DNP | 装 |

原生导出给四颗电阻均设为进入 PCB 和 BOM。出贴片订单时按上表生成所选档的装配 BOM，DNP 位保留焊盘并从该档贴装清单中排除。原理图注释不会自动生成贴片变体。

默认 UART 版保留旧电调的 `1=回传、2=下发、3=GND` 线序。CAN1 版的三个插座为 `1=CANH、2=CANL、3=GND`，不改 MCU 复用；J7 仍属同一条 CAN1，J8 仍属独立 CAN2。当前 J7 原生网表为 `1=5V_SYS、2=CAN1_L、3=CAN1_H、4=GND`，与旧规格表的 H/L 顺序不同；本次不改 J7，线束按实际脚序制作，不按颜色或排列猜测。

R32 串阻、D32 抑制器、R37/R38 偏置保留在 UART 支路。CAN1 版仅在所选组的 0 Ω 装配后接入现有 CAN 收发器；沿用 SIT1050TK，限经典 CAN，不作为 CAN FD 验收。R30 端接不接到 UART 支路；实际装配是否安装 R30 取决于飞控是否作为总线物理端点，整条 CAN 主干只在两端端接。J4–J6 和 J7 不构成四条独立 CAN 总线；线束走一条主干，支线短，避免长线星形汇接。默认保留 J7 作为独立插座，不改变 J7/J8 图纸本身。

此方案仅允许断电返工，禁止混装两组、只装半组、同一组混插 UART/CAN 设备。需要按模式标识插座及线束；不得把 BOM 装配互斥称为机械联锁。拨档开关方案不采用；不新增控制 GPIO，不做协议网关或自动识别。

## 验收

- [x] **AC-01 范围**：P3 只修改 J4–J6 的信号网并增加四个选配位及必要标注。保存前后按原生网表比较，J7/J8、MCU 100 脚及其余器件不发生非预期变化。原工程备份可回滚。
- [x] **AC-02 两种装配**：BOM 各装两颗对应的 0 Ω，对侧两颗显式 DNP。以 EasyEDA 原生网表和实际 BOM 展开连接路径：UART 版两个插座信号分别只通向各自 UART 支路，CAN1 版分别只通向 H/L；检测并拒绝全空、半装、混装、双装。无串扰连接、供电对地短路或差分对直短。若 EDA 版本不能设两种 BOM，须交付两份明确的装配表并注明内置 BOM 限制，不把文字标注当作 DNP 属性。
- [x] **AC-03 图面**：实际符号、文字、导线均落在 25 单位对齐的所属模块框内；高清局部渲染复核无碰撞。原生 DRC 无新增 error 或 `GLOBALNETSHORTED`，保留并解释其他新增警告。
- [ ] **AC-04 板级门禁**：转板后确认两组 0 Ω 路径和 CAN 差分布线；拿到样板后，先断电量两路选配连通及对侧隔离，再分别验证 UART 和经典 CAN。图纸验收不代表装车可用。

## 复核记录

- 原生网表覆盖 123 → 127 个器件。原有器件仅 J4–J6 各两根信号脚改网。MCU 100 脚、J7/J8、旧偏置和保护电路逐脚一致。前后工程归档的活动图元差异只涉及目标 P3、其预览和新增电阻的归档库定义。
- 四个选配位的 16 种组合仅两种成立。可从仓库根运行 `python3 .specs/verify_esc_uart_can_select.py <before> <after>`，输入工作目录的 `before_native_netlist.txt` 和 `reopen_native_netlist.txt`。
- 重开后原生 DRC 为 0 error、0 `GLOBALNETSHORTED`。新增 8 条 `NETOBJECTONGRID` 对应四个选配位的八段引出线。局部渲染已复核 ESC 框与选配位框内布置。
- 子代理续跑超时前已完成保存、重开和导出。未找到写回前测试副本的原生验收记录。最终验收使用写回后原生网表、在线只读回查与前后归档差异。
- 复核产物位于 `/home/Sighthesia/0_Files/Projects/Drone/esc-uart-can-work/`，包括 `review_assembly_matrix.json`、`reopen_drc_raw.json`、`review_esc.jpg` 和 `review_selector.jpg`。写回后归档位于 `/home/Sighthesia/0_Files/Projects/Drone/h750-after-esc-select-1796460612/智能车无人机_2027.epro2`，ZIP CRC 通过，SHA-256 `c2bdc61563dd24c84300c2a973552910e761d5f897ace2e320f942973a09dcf3`。

## 基线

嘉立创 EDA 工程 `3d32b90762914481af029dc84cc3f26a`，目标页 `6ec363335a7db5cd`。已只读核对目标页 61 器件和相关端子网表。当前备份 `/home/Sighthesia/0_Files/Projects/Drone/h750-before-esc-select.TQcSkq/智能车无人机_2027.epro2`，ZIP CRC 通过，SHA-256 `ec7f2fd28d649660b39f944f2e963446c67348d6fcbf77e4f63064d1c160d151`。项目根 `python3 tools/sync_rules.py` 未能运行，原因是该脚本不存在；不能声明规则已同步。
