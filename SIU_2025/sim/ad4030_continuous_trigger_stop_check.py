from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v")
text = p.read_text(encoding="utf-8", errors="ignore")
trigger_stop = "if (new_trigger || trigger_pending || (reg_cont_limit != 16'd0 && cont_count >= reg_cont_limit)) begin"
if trigger_stop in text:
    print("FAIL: continuous mode still stops on every new trigger/trigger_pending")
    sys.exit(1)
print("PASS")
