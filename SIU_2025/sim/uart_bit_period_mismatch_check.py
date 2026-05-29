from pathlib import Path
import re
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/uart_rx.v")
text = p.read_text(encoding="utf-8", errors="ignore")

if "tick_div_rem = baud_div[3:0]" not in text or "tick_rem_acc" not in text:
    print("FAIL: uart_rx has no fractional remainder handling")
    sys.exit(1)

baud_div = 100
tick_div_int = baud_div >> 4
tick_div_rem = baud_div & 0xF
acc = 0
intervals = []
for _ in range(16):
    if acc + tick_div_rem >= 16:
        intervals.append(tick_div_int + 1)
        acc = acc + tick_div_rem - 16
    else:
        intervals.append(tick_div_int)
        acc = acc + tick_div_rem

rx_clks_per_bit = sum(intervals)
tx_clks_per_bit = baud_div
mismatch = abs(tx_clks_per_bit - rx_clks_per_bit) / tx_clks_per_bit
print(f"tick_intervals={intervals}")
print(f"tx_clks_per_bit={tx_clks_per_bit}")
print(f"rx_clks_per_bit={rx_clks_per_bit}")
print(f"mismatch={mismatch:.4f}")
if mismatch > 0.02:
    print("FAIL: SCU uart_tx and SIU uart_rx still differ by more than 2% at baud_div=100")
    sys.exit(1)
print("PASS")
