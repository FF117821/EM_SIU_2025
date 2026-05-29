from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_uart_485_siu.v")
text = p.read_text(encoding="utf-8", errors="ignore")
if "wire       trigger_accept = trigger_pulse;" not in text:
    print("FAIL: trigger_accept is not a direct alias of CRC-validated trigger_pulse")
    sys.exit(1)
if "assign adc_trigger = trigger_accept & reg_enable;" not in text:
    print("FAIL: adc_trigger is not directly driven by trigger_accept & reg_enable")
    sys.exit(1)
for forbidden in ["trigger_holdoff_cnt", "last_accepted_coil", "expected_next_coil"]:
    if forbidden in text:
        print(f"FAIL: stale trigger gating logic remains: {forbidden}")
        sys.exit(1)
print("PASS")
