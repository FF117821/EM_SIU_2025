from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/main.c")
text = p.read_text(encoding="utf-8", errors="ignore")
needle = "prev_round_count = hw_rounds;"
if needle in text:
    print("FAIL: previous-slot extraction still uses live hw_rounds directly")
    sys.exit(1)
print("PASS")
