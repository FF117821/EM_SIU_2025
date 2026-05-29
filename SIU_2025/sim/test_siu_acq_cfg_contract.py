from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "vitis_ws" / "siu_fw" / "src" / "siu_acq_cfg.c"
MAIN = ROOT / "vitis_ws" / "siu_fw" / "src" / "main.c"
RTL = ROOT / "src" / "pl" / "axi_ad4030_24.v"
TEST = ROOT / "sim" / "test_siu_acq_cfg.c"
EXTRACT = ROOT / "sim" / "test_siu_extract.c"
EXTRACT_SRC = ROOT / "vitis_ws" / "siu_fw" / "src" / "siu_extract.c"
BD_SYNTH = ROOT / "vivado_prj" / "SIU_2025.gen" / "sources_1" / "bd" / "system" / "synth" / "system.v"


def require(condition: bool, message: str) -> bool:
    if condition:
        print(f"PASS {message}")
        return True
    print(f"FAIL {message}")
    return False


def main() -> int:
    src = SRC.read_text(encoding="utf-8")
    main_c = MAIN.read_text(encoding="utf-8")
    rtl = RTL.read_text(encoding="utf-8")
    test = TEST.read_text(encoding="utf-8")
    extract_test = EXTRACT.read_text(encoding="utf-8")
    extract_src = EXTRACT_SRC.read_text(encoding="utf-8")
    bd_synth = BD_SYNTH.read_text(encoding="utf-8")
    ok = True

    ok &= require("adc_cnv_period_clks" in src and "cfg->adc_cnv_period_clks = SIU_ADC_CNV_PERIOD_CLKS_DEFAULT" in src,
                  "acquisition config owns the 50clk/2MSPS CNV request")
    ok &= require("adc_effective_cnv_clks" in src and "cfg->adc_effective_cnv_clks = SIU_ADC_EFFECTIVE_CNV_CLKS_DEFAULT" in src,
                  "acquisition config separates requested and effective CNV timing")
    ok &= require(re.search(r"AD4030_CONT_INTERVAL\s*,\s*acq_cfg->adc_cnv_period_clks", main_c) is not None,
                  "firmware programs AD4030_CONT_INTERVAL from acquisition config")
    ok &= require(re.search(r"AD4030_MUX_SETTLE_FAST\s*,\s*acq_cfg->sen_mux_settle_fast", main_c) is not None,
                  "firmware programs fast mux settle from acquisition config")
    ok &= require("AD4030_VM_CONFIG, ((uint32_t)acq_cfg->vm_oversample_log2 << 4) | 0x01U" in main_c and
                  "AD4030_VM_CONFIG, 0x41" not in main_c,
                  "firmware programs VM oversample from acquisition config")
    ok &= require("AD4030_ACTUAL_CNV_MIN" in main_c and "AD4030_ACTUAL_CNV_MAX" in main_c and "AD4030_CNV_MISSED_CNT" in main_c,
                  "DBG STATUS reports actual CNV min/max/missed counters")
    ok &= require(re.search(r"ACQ_MUX_SET:[\s\S]*cont_dummy_count\s*<=\s*2'd0\s*;[\s\S]*acq_state\s*<=\s*ACQ_MUX_WAIT", rtl) is not None,
                  "RTL saves the first continuous conversion after each mux switch")
    ok &= require("cfg->sen_round_interval = cfg->adc_effective_cnv_clks * SIU_SEN_MUX_CHANNELS" in src,
                  "SEN round interval derives from effective CNV period and four mux channels")
    ok &= require("siu_extract_init(&ext_cfg, acq_cfg.sen_round_interval, acq_cfg.sen_start_delay)" in main_c,
                  "steady extraction uses the same SEN round interval and SEN start offset as DMA expected rounds")
    ok &= require("slot_us_to_sen_ticks" in extract_src and "slot_ticks - cfg->sen_start_delay_clks" in extract_src,
                  "steady extraction subtracts SEN start delay before indexing DMA data")
    ok &= require("siu_extract_init(&cfg, ROUND_INTERVAL_CLKS, 8200U)" in extract_test,
                  "extract test uses the 82us SEN start offset")
    ok &= require("debug.index[0], 437U" in extract_test and "debug.index[1], 750U" in extract_test and
                  "debug.index[2], 1062U" in extract_test and "debug.index[3], 1375U" in extract_test,
                  "extract test locks late low-high plateau indices after subtracting 82us")
    ok &= require("CONT_INTERVAL_CLKS" not in main_c,
                  "firmware has no separate hard-coded CONT_INTERVAL_CLKS timing source")
    ok &= require("SIU_VM_ADC_FIXED_TICKS 50U" in src,
                  "VM timing budget uses the compressed 50clk sample cadence")
    ok &= require("cfg->vm_sample_interval = 0U" in src and "cfg->vm_mux_settle = SIU_VM_ADC_FIXED_TICKS - 4U" in src,
                  "VM interval is fixed-cadence and S5 pre-settle is calibrated to 50clk")
    ok &= require("cfg->vm_start_delay = 4000U" in src,
                  "VM starts 40us after slot start")
    ok &= require("SIU_VM_TO_SEN_GAP_CLKS 4000U" in src,
                  "VM-to-SEN gap is 40us")
    ok &= require("cfg->vm_oversample_log2 = 0U" in src,
                  "VM uses 1 sample per mux point")
    ok &= require("cfg->sen_stop_margin = 1000U" in src,
                  "SEN stop margin is 10us")
    ok &= require("cfg->sen_start_delay = cfg->vm_start_delay + SIU_VM_CHANNEL_COUNT * vm_samples * SIU_VM_ADC_FIXED_TICKS + SIU_VM_TO_SEN_GAP_CLKS" in src,
                  "SEN start includes 40us VM delay, 1x VM budget, and 40us VM-to-SEN gap")
    ok &= require("cfg->sen_round_interval = cfg->adc_effective_cnv_clks * SIU_SEN_MUX_CHANNELS" in src,
                  "SEN round interval derives from 4 mux points")
    ok &= require("vm_samples * SIU_VM_ADC_FIXED_TICKS" in src and "cfg->vm_sample_interval + SIU_VM_ADC_FIXED_TICKS" not in src,
                  "expected rounds budget VM with one fixed 50clk cadence per sample")
    ok &= require("sen_start += vm_ticks" not in src,
                  "expected rounds do not double-count VM after SEN start is unified")
    ok &= require("siu_acq_expected_rounds(&cfg, 0), 1516U" in test,
                  "test expects 1516 rounds for slot0")
    ok &= require("siu_acq_expected_rounds(&cfg, 7), 1516U" in test,
                  "test expects 1516 rounds for slot7")
    ok &= require("siu_acq_dma_bytes(1516U), 0xBD80U" in test,
                  "test expects 0xBD80 DMA bytes")
    ok &= require("(void)coil_id" in src and "if (coil_id" not in src,
                  "expected rounds use one common VM-safe length for every slot")
    ok &= require("slot_expected_rounds[next_slot]" not in main_c and
                  "slot_expected_rounds[cur_slot]" not in main_c,
                  "firmware does not update AD4030_CONT_LIMIT dynamically per slot")
    ok &= require(re.search(r"AD4030_CONT_LIMIT\s*,\s*slot_expected_rounds\[0\]", main_c) is not None,
                  "firmware uses one fixed VM-safe AD4030_CONT_LIMIT")
    ok &= require("uint8_t current_slot = (uint8_t)(cur_coil & 0x07U);" in main_c,
                  "firmware derives the current slot at each coil edge")
    ok &= require(re.search(r"dma_arm_slot\s*=\s*current_slot\s*;", main_c) is not None,
                  "firmware pre-arms DMA for the current slot, not the completed slot")
    ok &= require("dma_arm_slot = completed_slot;" not in main_c,
                  "firmware never arms DMA late for the completed slot")
    ok &= require("siu_arm_next_slot_dma" in main_c,
                  "firmware has a next-slot DMA pre-arm helper")
    ok &= require(re.search(r"siu_dma_s2mm_done\(\)[\s\S]*completed_slot_ready\s*=\s*1[\s\S]*siu_arm_next_slot_dma", main_c) is not None,
                  "firmware pre-arms the next slot immediately after DMA completion")
    ok &= require(re.search(r"siu_arm_next_slot_dma[\s\S]*siu_extract_slot", main_c) is not None,
                  "firmware starts next-slot DMA before running steady-state extraction")
    ok &= require("siu_wait_pending_dma_done" not in main_c,
                  "firmware does not wait at coil edge and delay current-slot DMA arming")
    ok &= require("wire fixed_rate_phase = cont_mode || (vm_phase && reg_cont_enable)" in rtl,
                  "RTL treats continuous-slot VM as fixed-rate acquisition")
    ok &= require("wire [15:0] fixed_due_threshold = cont_due_threshold" in rtl and "vm_due_threshold" not in rtl,
                  "RTL uses the same fixed-rate CNV scheduler threshold for VM and SEN")
    ok &= require("wire cnv_wait_done = fixed_rate_phase ? cont_cnv_wait_done : single_cnv_wait_done" in rtl,
                  "RTL VM fixed-rate acquisition does not wait on BUSY timeout")
    ok &= require("wire fixed_vm_sample_due = (reg_vm_sample_interval == 16'd0) ? fixed_cnv_due : vm_interval_due" in rtl and
                  "wire legacy_vm_sample_due = (reg_vm_sample_interval == 16'd0) || vm_interval_due" in rtl and
                  "wire vm_sample_due = fixed_rate_phase ? fixed_vm_sample_due : legacy_vm_sample_due" in rtl,
                  "RTL folds continuous-slot zero VM interval into fixed cadence while preserving legacy VM timing")
    ok &= require(re.search(r"ACQ_MUX_WAIT:[\s\S]*!fixed_rate_phase \|\| fixed_cnv_due", rtl) is not None,
                  "RTL gates VM mux transitions by the fixed-rate CNV scheduler")
    ok &= require("vm_phase && fixed_rate_phase && (vm_total_samples == 16'd1)" in rtl and
                  "adc1_vm[ch_count] <= adc_correct_code(shift_a)" in rtl and
                  "adc2_vm[ch_count] <= adc_correct_code(shift_b)" in rtl and
                  "vm_debug_pair" not in rtl,
                  "RTL routes continuous-slot single-sample VM through the corrected direct SEN-like store path without debug probes")
    ok &= require("!close_slot_now && cnv_period_cnt > cont_period_target && !cont_cnv_launch" in rtl,
                  "RTL CNV missed counter ignores exact-boundary launches and normal slot close")
    ok &= require(".M_AXIS_TDATA(axi_ad4030_24_0_M_AXIS_TDATA)" in bd_synth and
                  ".M_AXIS_TVALID(axi_ad4030_24_0_M_AXIS_TVALID)" in bd_synth and
                  ".M_AXIS_TLAST(axi_ad4030_24_0_M_AXIS_TLAST)" in bd_synth and
                  ".M_AXIS_TREADY(axis_ad4030_dma_fifo_s_axis_tready)" in bd_synth and
                  ".s_axis_tdata(axi_ad4030_24_0_M_AXIS_TDATA)" in bd_synth and
                  ".s_axis_tvalid(axi_ad4030_24_0_M_AXIS_TVALID)" in bd_synth and
                  ".s_axis_tlast(axi_ad4030_24_0_M_AXIS_TLAST)" in bd_synth,
                  "BD synth netlist connects AD4030 AXIS into DMA FIFO")

    return 0 if ok else 1


def test_contract() -> None:
    assert main() == 0


if __name__ == "__main__":
    sys.exit(main())
