# SIU_2025 当前调试结果

## 最新版本：20260518 稳态提取与归一化验收

本版本完成 SIU 稳态提取、输入端电压归一化和板级验收，代码已推送到 GitHub：

| 仓库/分支 | 提交 | 说明 |
|---|---|---|
| SIU 子仓库 `siu-2025-source` | `59c7370 feat: validate SIU steady extraction normalization` | 稳态提取窗口、SEN DMA 起点修正、合成测试和三次板级测量说明 |
| 父仓库 `worktree-siu-raw-adc-422-validation-long` | `dc8432a chore: update SIU steady extraction source pointer` | 外层工程 gitlink 指向最新 SIU 源码 |

### 当前采集与提取参数

| 参数 | 当前值 | 说明 |
|---|---:|---|
| `VM_START_DELAY` | `4000clk` | slot 起点后 40us 开始 VM |
| `VM_SAMPLE_COUNT` | `1` | VM 每 mux 点 1 次基础采样 |
| `VM_OVERSAMPLE_LOG2` | `0` | VM 不做额外过采样 |
| `VM_TO_SEN_GAP` | `4000clk` | VM 到 SEN 间隔 40us |
| `SEN_START_DELAY` | `8200clk` | SEN DMA 数据相对 slot 起点延迟 82us |
| `SEN_ROUND_INTERVAL` | `200clk` | 每 round 扫 4 个 SEN mux 点 |
| `expected_rounds` | `1516` | 每 slot 有效 SEN round 数 |
| DMA bytes/slot | `0xBD80` | `1516 × 8 lane × 4B` |

### 稳态提取口径

```text
L1 = 937us
H1 = 1562us
L2 = 2187us
H2 = 2812us
idx = 437,750,1062,1375
settle_margin = 10 rounds
avg_count = 8 rounds
slot_value = ((H1 - L1) + (H2 - L2)) / 4
```

`plateau_start_us` 按 slot 绝对时间定义，固件先减去 `SEN_START_DELAY=82us`，再换算到 DMA buffer 内的 round 索引。

### 归一化口径

```text
adc_uv   = round(slot_value * 5000000 / 8388608)
input_uv = round(adc_uv * 100 / gain_x100)
q8_24    = round(slot_value * 1000 / gain_x100)
vq8_24_v = q8_24 / 16777216
```

增益表：

```text
gain=0 -> gain_x100=5116 -> 51.16x
gain=1 -> gain_x100=351  -> 3.51x
gain=2 -> gain_x100=23   -> 0.23x
```

### 验收结果

已通过本地测试：

```text
python RX_EM_SIU/SIU_2025/sim/test_siu_acq_cfg_contract.py
PASS 全部 contract 检查

gcc ... test_siu_extract.c ... && /tmp/test_siu_extract
PASS siu_extract synthetic steady extraction cases
```

已通过板级验收：

```text
expected=1516
last=1516
slot_last=1516,1516,1516,1516,1516,1516,1516,1516
cnv=50,50
miss=0
dma=0x00000000/0x0000BD80
DBG EXTRACT / DBG EXTRACTRAW 正常
```

三次测量和完整计算过程见：

```text
siu_steady_extraction_measurements_2026-05-18.md
```

### 下一步计划

下一项建议做 SIU→SCU→上位机的 422 端到端验收：

1. 固定传感器位置，同时抓 SIU `DBG EXTRACT/DBG CYCLE` 和 SCU 422 接收帧。
2. 对比 SIU 输出的 `q8_24` 与 SCU 接收到的 `q8_24`，确认字节序、slot 顺序和 lane 映射。
3. 移动 CH4 传感器，确认 SCU/上位机看到对应 lane 的同方向幅值变化。
4. 端到端链路稳定后，再进入标定数据采集和定位解算模型。

---

## 本次问题

CH1 插入后，lane0 幅值已经很小，但自动增益长期保持在 3.51x，没有继续回升到 51.16x。用户当前阈值保持不变：

```c
SIU_Wr(DATA_PROC_BASE, DP_GAIN_THRESH_HIGH, 0x6B0000);    // 高阈值加回滞后为 0x6E0000
SIU_Wr(DATA_PROC_BASE, DP_GAIN_THRESH_LOW,  0x090000);    // 低阈值减回滞后为 0x060000
SIU_Wr(DATA_PROC_BASE, DP_GAIN_HYST,        0x030000);    // 增益回滞，保护阈值区间稳定
```

## 根因结论

根因不是阈值过低，也不是 lane1 影响 lane0 的成对切档逻辑。实际根因是 coil/slot 切换后的首个 `data_valid_pulse` 样本存在尖峰，该尖峰进入 `peak_abs` 自动增益统计，导致 lane0 最近一次评估 peak 高于 `low_cmp`，所以状态机认为当前 3.51x 档位不满足回升条件。

关键现场现象：

- `gain=0x00000001`：lane0 保持 3.51x。
- `gdbg` 显示 `cur0=01 next0=01 dwell0=0`。
- 最近一次评估 `peak0=0x000DBFC3`，高于 `low_cmp=0x00060000`。
- RAW64 连续抓取显示 slot0 首样本约 `0x0DCD98`，后续稳定样本约 2 万计数。

## 本次修复

`src/pl/axi_data_processing.v` 中只对自动增益 peak 统计增加首样本过滤：

- 记录上一拍 `coil_id_in`。
- 当检测到 slot 切换后，跳过新 slot 的第一个 `data_valid_pulse` 参与 `peak_abs` 统计。
- 不改变 raw 数据输出。
- 不改变归一化主数据路径。
- 不改变用户阈值。
- 不改变 8 lane 独立切档原则。

新增关键逻辑：

```verilog
wire peak_sample_valid = data_valid_pulse && !gain_transition_active_r && (coil_id_in == prev_coil_id);
```

`peak_abs` 只在 `peak_sample_valid` 为真时更新，避免 slot 边界尖峰污染自动增益评估。

## 诊断增强

为避免依赖 JTAG halt 读寄存器，固件 `DBG STATUS` 已增加自动增益现场输出。相关只读 debug 寄存器定义在 `vitis_ws/siu_fw/src/siu_hw.h`：

- `DP_GAIN_DBG_EVAL    0x9C`
- `DP_GAIN_DBG_STATE   0xA0`
- `DP_GAIN_DBG_PEAK0   0xA4`
- `DP_GAIN_DBG_PEAK1   0xA8`
- `DP_GAIN_DBG_LOW     0xAC`
- `DP_GAIN_DBG_HIGH    0xB0`
- `DP_GAIN_DBG_DWELL   0xB4`

固件 `vitis_ws/siu_fw/src/main.c` 的 `print_status()` 会打印：

- 当前阈值 `gain_th`
- 当前增益状态 `gain`
- 最近 peak `peak01`
- 状态/epoch `gst`、`ep`
- 最近一次评估现场 `gdbg`

## 板级验证结果

在保持低阈值 `0x090000`、回滞 `0x030000` 不变的情况下，重新生成 bitstream、重新 build 并下载运行固件后，COM3 `DBG STATUS` 验证：

- lane0 可从 3.51x 回升到 51.16x。
- `gain=0x00000000,0x00000000`。
- 自动增益仍保持 8 lane 独立切档。
- 没有通过改阈值规避问题。

## 工程验证结果

已完成以下验证：

- `axi_data_processing.v` 单文件语法检查通过。
- Vivado full flow 通过：synthesis、implementation、bitstream 全部成功。
- 实现后时序通过：Setup WNS `0.342155 ns`，Hold WHS `0.047943 ns`。
- Vitis `siu_fw.elf` build 成功。
- `tb_axi_data_processing_smoke` 仿真编译通过。
- `tb_axi_data_processing_smoke` 仿真全部 PASS，覆盖 3.51x 回升、持续低峰值恢复、8 lane 独立、dwell 行为和 GPA SPI 写触发。

## 当前提交关系

- SIU 源码子仓库分支：`siu-2025-source`
- 当前源码快照基线：`3ec5663 feat: snapshot SIU source tree`
- 父仓库分支：`worktree-siu-raw-adc-422-validation-long`
- 父仓库 gitlink 已指向 SIU 源码快照。

## 后续注意事项

- 不要把 `DP_GAIN_THRESH_LOW` 调高来掩盖该问题。
- 若再次复现增益不回升，优先看 COM3 `DBG STATUS` 的 `gdbg`：确认 `cur/next/dwell/peak/low_cmp/high_cmp`。
- 若 Vitis MCP 显示下载或运行成功，仍需使用 COM3 启动日志、`DBG STATUS` 或 JTAG 寄存器读数确认板上程序确实运行。
- Vivado/Vitis 生成目录、仿真产物和本地缓存不应纳入源码提交。

---

# 版本说明：20260515-1734

## 版本目标

本版本用于记录 SIU AD4030 连续采集 round 时序修正、VM/SEN 采集窗口重排、PS 侧电压归一化输出和 COM3 调试输出增强。版本号采用本次记录时间：`20260515-1734`。

## 时序参数

当前核心采集参数：

| 参数 | 当前值 | 换算 | 说明 |
|---|---:|---:|---|
| `slot_ticks` | `312500` | `3125 us` | 每个 EN slot 长度 |
| `vm_start_delay` | `5000` | `50 us` | slot 起点后 50us 开始 VM |
| `vm_sample_count` | `1` | - | VM 每点基础采样数 |
| `vm_oversample_log2` | `4` | `16x` | VM 每个 mux 点采 16 次 |
| `vm_total_samples` | `16` | - | `1 << 4` |
| `sen_start_delay` | `8200` | `82 us` | `5000 + 4 × 16 × 50` |
| `sen_stop_margin` | `1000` | `10 us` | slot 结束前保护 |
| `CONT_INTERVAL` | `50` | `500 ns` | PL 连续 CNV 周期参数 |
| `sen_round_interval` | `200` | `2.00 us` | 4 个 SEN mux 点 × 50clk |
| `expected_rounds` | `1516` | - | 当前每 slot 有效 SEN round 数 |
| DMA bytes/slot | `48512` | `0xBD80` | `1516 × 8 lane × 4B` |

## VM 时序

VM 只在 `coil_id == 0` 的 EN1 slot 执行：

```text
slot0 / EN1：VM + SEN
slot1~slot7：只做 SEN，但仍统一等待到 sen_start_delay 后开始
```

当前 VM 起点和预算：

```text
VM start = 5000 clk = 50 us
VM samples per mux = 1 << 4 = 16
VM mux points = S5~S8 = 4
VM budget = 4 × 16 × 50 = 3200 clk = 32 us
SEN start = 5000 + 3200 = 8200 clk = 82 us
```

当前 VM 16x 是 PL 侧重复触发 ADC、累加后平均，不是 AD4030 内部硬件平均后一次输出。

## SEN round 时序

SEN 每个 round 扫描 4 个 mux 点：S1~S4。每个 mux 点同时读取 ADC1/ADC2，所以一个完整 round 得到 8 lane 数据。

本版本已经在 PL 底层修正连续采样周期语义：

```text
CONT_INTERVAL=50 现在对应实际 CNV-to-CNV 50clk
```

因此 round 公式恢复为单一口径：

```text
sen_round_interval = 4 × 50 = 200 clk = 2.00 us
sen_end = slot_ticks - sen_stop_margin = 312500 - 1000 = 311500 clk
usable_ticks = sen_end - sen_start_delay = 311500 - 8200 = 303300 clk
expected_rounds = floor(303300 / 200) = 1516
```

最后一个完整 round 结束时间：

```text
last_round_end = 8200 + 1516 × 200 = 311400 clk = 3114 us
slot_end = 312500 clk = 3125 us
actual_tail_blank = 1100 clk = 11000 ns = 11 us
```

## PL 修正内容

`src/pl/axi_ad4030_24.v` 修正了连续模式的 CNV due 判断和 round 末尾继续采样路径，使寄存器语义与实际硬件行为一致：

- `CONT_INTERVAL=50` 不再实际变成 51clk。
- `cnv=50,50` 诊断值和物理 CNV-to-CNV 周期一致。
- round 末尾不再额外引入导致 round 预算偏差的空拍。
- PS 侧不再需要 `50/51` 两套参数口径。

## PS 固件修正内容

`vitis_ws/siu_fw/src/siu_acq_cfg.c/.h`：

- `vm_start_delay = 5000U`
- `vm_oversample_log2 = 4U`
- `sen_start_delay = vm_start_delay + 4 × VM samples × 50clk`
- `sen_stop_margin = 1000U`
- `SIU_ADC_EFFECTIVE_CNV_CLKS_DEFAULT = 50U`

`vitis_ws/siu_fw/src/siu_422_tx.c/.h`：

- 422 payload 改为统一输入电压 Q8.24。
- 增加 ADC raw code 到差分电压、运放侧绝对电压、输入端电压的整数换算函数。

`vitis_ws/siu_fw/src/main.c` 和 `siu_dbg_stream.c/.h`：

- `DBG EXTRACT [lane]` 支持只打印单 lane 稳态提取结果。
- EXTRACT 输出包含 `slot_value`、`adc_uv`、`input_uv`、`vq8_24_v`、`plateau`、`plateau_v`。
- `plateau_v` 用于观察单个平台原始电压是否在 2.5V 附近。

## 仿真验证

已将 `sim/tb_ad4030_continuous_window.v` 纳入源码提交，并增加/保留以下关键检查：

- `round_limit_50clk_case`：验证 `CONT_INTERVAL=50` 时 round 完成间隔对应 200clk。
- `fixed_cnv_period_case`：验证 `CONT_INTERVAL=100` 的 CNV 周期。
- `fixed_cnv_50_period_case`：验证 `CONT_INTERVAL=50` 的 CNV 周期。
- `fixed_cnv_50_fast_settle_case`：验证快速 mux settle 下 50clk CNV 周期。
- VM window、连续采集、背压、增益状态相关回归全部通过。

仿真回归结果：

```text
tb_ad4030_continuous_window completed
```

## Vivado / Vitis 验证

Vivado full flow 已通过：

```text
Synthesis: synth_design Complete
Implementation: route_design Complete
Bitstream generated
Setup WNS: 1.093221 ns
Hold WHS: 0.044174 ns
```

Vitis `siu_fw.elf` build 成功。

## 板级验证

下载新 bitstream 和新 ELF 后，COM3 `DBG STATUS` 两次验证：

```text
limit=1516 expected=1516 last=1516
slot_last=1516,1516,1516,1516,1516,1516,1516,1516
cnv=50,50 miss=0
bad=0 drops=12
dma=0x00000000/0x0000BD80
```

第二次：

```text
limit=1516 expected=1516 last=1516
slot_last=1516,1516,1516,1516,1516,1516,1516,1516
cnv=50,50 miss=0
bad=0 drops=12
dma=0x00000000/0x0000BD80
```

`drops` 没有继续增加，说明新 PL 下 `1516 rounds/slot` 已稳定。

## 当前提交

SIU 子仓库：

- `4035ed2 fix: align SIU acquisition round timing`
- `08b2bfa test: track AD4030 continuous window simulation`

父仓库：

- `06902e3 chore: update SIU acquisition timing source`
- `1a037bd chore: update SIU simulation source pointer`

## 注意事项

- 不要再用 PS 侧 `51clk` 补偿当前问题；本版本已在 PL 底层修正。
- 后续如果调整 `CONT_INTERVAL`，PS round 预算应直接按该值计算。
- 若再次看到 `ROUND_SHORT`，优先检查 `DBG STATUS` 的 `limit/expected/last/slot_last/cnv/miss`。
- 阈值 `DP_GAIN_THRESH_HIGH/LOW/HYST` 本版本未修改。
