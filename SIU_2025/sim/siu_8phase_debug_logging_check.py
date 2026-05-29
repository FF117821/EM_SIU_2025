from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/main.c")
text = p.read_text(encoding='utf-8', errors='ignore')
missing = []
for token in [
    "ch4_g1_cycle",
    "ch4_g2_cycle",
    "CH4_8PH",
    "GAIN23=0x%08x",
]:
    if token not in text:
        missing.append(token)
if missing:
    print("FAIL: missing 8-phase debug instrumentation tokens:", ", ".join(missing))
    sys.exit(1)
print("PASS")
