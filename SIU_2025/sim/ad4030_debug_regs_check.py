from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v")
text = p.read_text(encoding='utf-8', errors='ignore')
missing = []
for token in [
    "6'd33:",  # debug status word
    "6'd34:",  # debug shift_a
    "6'd35:",  # debug shift_b
    "A_BUSY_SCKOUT",
    "B_BUSY_SCKOUT",
    "acq_state",
    "mux_ch",
    "bit_cnt",
    "shift_a",
    "shift_b",
]:
    if token not in text:
        missing.append(token)
if missing:
    print("FAIL: missing AD4030 debug register instrumentation tokens:", ", ".join(missing))
    sys.exit(1)
print("PASS")
