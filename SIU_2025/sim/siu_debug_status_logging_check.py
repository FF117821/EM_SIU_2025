from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/main.c")
text = p.read_text(encoding='utf-8', errors='ignore')
missing = []
for token in ["GAIN23", "RAW3", "RAW7", "NORM3", "NORM7"]:
    if token not in text:
        missing.append(token)
if missing:
    print("FAIL: debug status logging missing tokens:", ", ".join(missing))
    sys.exit(1)
print("PASS")
