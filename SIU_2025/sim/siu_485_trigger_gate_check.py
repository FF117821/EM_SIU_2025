from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_uart_485_siu.v")
text = p.read_text(encoding="utf-8", errors="ignore")
if "assign adc_trigger = trigger_pulse & reg_enable;" in text:
    print("FAIL: adc_trigger still directly follows raw parser trigger without sequence validation")
    sys.exit(1)
print("PASS")
