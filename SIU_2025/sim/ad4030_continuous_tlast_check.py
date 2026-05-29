from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v")
text = p.read_text(encoding="utf-8", errors="ignore")
if "axis_tlast_r  <= (stream_idx == 3'd7);" in text:
    print("FAIL: continuous mode still asserts TLAST on every round")
    sys.exit(1)
if "axis_tlast_r  <= 1'b0;" in text and "trigger_pending ||" not in text:
    print("FAIL: continuous mode never asserts TLAST")
    sys.exit(1)
if "trigger_pending ||" not in text:
    print("FAIL: final-round TLAST condition missing trigger_pending gate")
    sys.exit(1)
if "(reg_cont_limit != 16'd0 && (cont_count + 16'd1) >= reg_cont_limit)" not in text:
    print("FAIL: final-round TLAST condition missing cont_limit gate")
    sys.exit(1)
print("PASS")
