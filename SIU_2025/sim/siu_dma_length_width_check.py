from pathlib import Path
import json
import re
import sys

root = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025")
xci = root / "vivado_prj/SIU_2025.srcs/sources_1/bd/system/ip/system_axi_dma_0_0/system_axi_dma_0_0.xci"
src = root / "vitis_ws/siu_fw/src"


def parse_define(text, name):
    match = re.search(rf"#define\s+{re.escape(name)}\s+([^\r\n/]+)", text)
    if not match:
        print(f"FAIL: could not parse {name}")
        sys.exit(1)
    expr = match.group(1).strip().replace("U", "")
    if not re.fullmatch(r"[0-9xXa-fA-F\s()+\-*/]+", expr):
        print(f"FAIL: unsupported expression for {name}: {expr}")
        sys.exit(1)
    return int(eval(expr, {"__builtins__": {}}, {}))


def parse_cfg_assignment(text, name):
    match = re.search(rf"cfg->{re.escape(name)}\s*=\s*([0-9]+)U?\s*;", text)
    if not match:
        print(f"FAIL: could not parse cfg->{name}")
        sys.exit(1)
    return int(match.group(1))


xci_data = json.loads(xci.read_text(encoding="utf-8", errors="ignore"))
width = int(xci_data["ip_inst"]["parameters"]["component_parameters"]["c_sg_length_width"][0]["value"])

cfg_h = (src / "siu_acq_cfg.h").read_text(encoding="utf-8", errors="ignore")
cfg_c = (src / "siu_acq_cfg.c").read_text(encoding="utf-8", errors="ignore")

slot_ticks = parse_define(cfg_h, "SIU_SLOT_TICKS_DEFAULT")
effective_cnv = parse_define(cfg_h, "SIU_ADC_EFFECTIVE_CNV_CLKS_DEFAULT")
mux_channels = parse_define(cfg_h, "SIU_SEN_MUX_CHANNELS")
lanes = parse_define(cfg_h, "SIU_NUM_SEN_LANES")
word_bytes = parse_define(cfg_h, "SIU_SEN_WORD_BYTES")
vm_channels = parse_define(cfg_c, "SIU_VM_CHANNEL_COUNT")
vm_adc_ticks = parse_define(cfg_c, "SIU_VM_ADC_FIXED_TICKS")
vm_to_sen_gap = parse_define(cfg_c, "SIU_VM_TO_SEN_GAP_CLKS")

vm_start_delay = parse_cfg_assignment(cfg_c, "vm_start_delay")
vm_sample_count = parse_cfg_assignment(cfg_c, "vm_sample_count")
vm_oversample_log2 = parse_cfg_assignment(cfg_c, "vm_oversample_log2")
sen_stop_margin = parse_cfg_assignment(cfg_c, "sen_stop_margin")

vm_samples = vm_sample_count << vm_oversample_log2
sen_start = vm_start_delay + vm_channels * vm_samples * vm_adc_ticks + vm_to_sen_gap
sen_end = slot_ticks - sen_stop_margin if slot_ticks > sen_stop_margin else 0
round_interval = effective_cnv * mux_channels
rounds = 0 if sen_end <= sen_start or round_interval == 0 else (sen_end - sen_start) // round_interval
expected_dma_bytes = rounds * lanes * word_bytes
max_len = (1 << width) - 1

print(f"c_sg_length_width={width}")
print(f"expected_rounds={rounds}")
print(f"expected_dma_bytes={expected_dma_bytes}")
print(f"max_len={max_len}")
if expected_dma_bytes > max_len:
    print("FAIL: DMA length width is too small for requested per-slot transfer size")
    sys.exit(1)
print("PASS")
