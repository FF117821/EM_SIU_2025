from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_uart_485_siu.v")
text = p.read_text(encoding="utf-8", errors="ignore")
if "parsed_coil_id_3b == expected_next_coil" in text:
    print("FAIL: trigger gating still depends on strict coil sequence, which can deadlock after missed frames")
    sys.exit(1)
if "trigger_holdoff" not in text and "holdoff_cnt" not in text:
    print("FAIL: no time-window trigger holdoff present")
    sys.exit(1)
print("PASS")
