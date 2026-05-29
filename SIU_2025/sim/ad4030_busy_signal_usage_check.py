from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v")
text = p.read_text(encoding='utf-8', errors='ignore')
# Require BUSY signals to appear somewhere beyond module port declaration.
body = text.split('always @(posedge clk or negedge rst_n) begin', 1)[1] if 'always @(posedge clk or negedge rst_n) begin' in text else text
used_a = 'A_BUSY_SCKOUT' in body
used_b = 'B_BUSY_SCKOUT' in body
if not (used_a or used_b):
    print('FAIL: axi_ad4030_24 state machine does not use A_BUSY_SCKOUT/B_BUSY_SCKOUT')
    sys.exit(1)
print('PASS')
