from pathlib import Path
import sys

rtl = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v").read_text(encoding='utf-8', errors='ignore')
fw = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/main.c").read_text(encoding='utf-8', errors='ignore')
missing = []
for token in ['cfg_done', "6'd33:"]:
    if token not in rtl:
        missing.append(token)
for token in ['CFGDONE', 'adc_dbg_status']:
    if token not in fw:
        missing.append(token)
if missing:
    print('FAIL: missing config-done instrumentation:', ', '.join(missing))
    sys.exit(1)
print('PASS')
