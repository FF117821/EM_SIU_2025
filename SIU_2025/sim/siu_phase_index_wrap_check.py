from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/main.c")
text = p.read_text(encoding='utf-8', errors='ignore')
old = "slot_idx = (prev_slot_idx > 0) ? (uint8_t)(prev_slot_idx - 1) : 0;"
if old in text:
    print("FAIL: previous-slot index still uses non-wrapping subtraction")
    sys.exit(1)
if "(prev_slot_idx + 7) & 0x07" not in text:
    print("FAIL: no wrapping previous-slot index calculation found")
    sys.exit(1)
print("PASS")
