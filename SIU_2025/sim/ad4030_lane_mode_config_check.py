from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v")
text = p.read_text(encoding='utf-8', errors='ignore')
missing = []
# Current design reads 4-lane data; require explicit SDI-based mode config sequence markers.
for token in [
    'MODES',
    '0x20',
    '8\'h80',
    'SDI_ADC',
    'cfg_',
]:
    if token not in text:
        missing.append(token)
if missing:
    print('FAIL: missing AD4030 4-lane mode configuration tokens:', ', '.join(missing))
    sys.exit(1)
print('PASS')
