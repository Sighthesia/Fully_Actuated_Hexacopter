# 电池托盘打印配置（Bambu Lab X2D / X1C 同档 0.4 喷嘴）

实测：Bambu Studio 02.09.01.70 无头切片，**39.44 g / 260 层 / 1 h 54 m**，PETG Basic（1.25 g/cm³），31.55 cm³。

## 文件

- `BatteryTray_PETG_X2D.3mf` — 已配好参数与模型的工程文件，直接打开→切片→打印（首选）。
- `BatteryTray_PETG_0.20_PETG_X2D.process.json` — 工艺预设，`File → Import → Import Configs` 导入后可复用到其他件。
- 模型：`model/BatteryTray/out/BatteryTray_PETG_print.stl`（已落到 z≥0，支脚贴床，无需旋转）。

## 关键参数

| 项 | 值 | 理由 |
|---|---|---|
| 层高 / 首层 | 0.20 / 0.20 mm | 26 层桥接以上已够，时间与强度平衡 |
| 墙层数 | **3** | 2.4 mm 壁被墙层吃满，承力全靠墙；降到 2 层=34.7 g / 1 h 42 m |
| 顶/底实心层 | 4 / 3 | 沉孔凸台与支脚底面耐磨 |
| 填充 | 40% grid | 实测只占 1.1 g / 148 s，降 20% 仅省 0.5 g |
| 支撑 | **关** | 全部悬垂靠桥接：横梁 46 mm、端窗 32 mm、侧窗 13–22 mm |
| 桥接速度 | 25 mm/s | 46 mm 横梁下垂控制 |
| Brim | outer_only 3 mm | 52 mm 高件、贴床面积 1692 mm² |
| 大象脚补偿 | 0.15 mm | 6 个 Ø6.6 沉孔与飞控孔位配合 |
| 接缝 | aligned | 便于去毛刺 |
| 热床类型 | Textured PEI | PETG 必需；光滑 PEI 需改薄首层/涂胶 |
| 喷嘴/热床温度 | 预设 Bambu PETG Basic | 245/80 °C 首层加 5 °C 慢速 |

## 打印后处理

1. 6 个 Ø3.2 沉孔清毛刺；外侧 2 个（±42,0）孔深 47 mm，用长柄工具试通。
2. 沉孔锥面不得有拉丝堆积，否则螺丝头凸出 0.1 mm 会顶电池。
3. 剪掉 4 个转角支脚底面的 brim，保留 0.8 mm 倒角。

## 复现切片（可选）

```fish
bambu-studio --load-settings "model/BatteryTray/print/BatteryTray_PETG_0.20_PETG_X2D.process.json" --load-filaments "<Bambu PETG Basic @BBL X2D 0.4 nozzle.json>" --slice 0 --outputdir /tmp/slice model/BatteryTray/out/BatteryTray_PETG_print.stl
```
注：CLI 不会解析预设的 `inherits` 链，需补 `--load-settings "...process/fdm_process_dual_0.20_nozzle_0.4.json;...0.20mm Standard @BBL X2D.json;<本预设>;<machine>.json"` 并另备带 `curr_bed_type` 的机器预设。
