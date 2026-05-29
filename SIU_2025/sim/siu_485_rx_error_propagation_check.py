from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_uart_485_siu.v")
text = p.read_text(encoding="utf-8", errors="ignore")
if ".rx_error ()" in text:
    print("FAIL: axi_uart_485_siu drops uart_rx rx_error instead of handling it")
    sys.exit(1)
print("PASS")
