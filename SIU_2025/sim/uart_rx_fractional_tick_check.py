from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/uart_rx.v")
text = p.read_text(encoding="utf-8", errors="ignore")
if "wire [15:0] tick_div = {4'd0, baud_div[15:4]};" in text:
    print("FAIL: uart_rx still truncates baud_div>>4 without fractional compensation")
    sys.exit(1)
if "baud_div[3:0]" not in text:
    print("FAIL: uart_rx has no fractional remainder handling")
    sys.exit(1)
print("PASS")
