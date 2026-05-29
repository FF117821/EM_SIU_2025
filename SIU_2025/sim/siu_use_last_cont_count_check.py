from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/main.c")
text = p.read_text(encoding="utf-8", errors="ignore")
needle = "uint16_t hw_rounds = (uint16_t)SIU_Rd(AD4030_BASE, AD4030_CONT_COUNT);"
if needle in text:
    print("FAIL: firmware still sources hw_rounds from live CONT_COUNT")
    sys.exit(1)
print("PASS")
