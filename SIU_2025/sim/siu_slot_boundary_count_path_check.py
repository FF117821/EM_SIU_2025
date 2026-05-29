from pathlib import Path
import sys

main_c = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/main.c").read_text(encoding="utf-8", errors="ignore")
siu_hw = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/vitis_ws/siu_fw/src/siu_hw.h").read_text(encoding="utf-8", errors="ignore")
rtl = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v").read_text(encoding="utf-8", errors="ignore")

checks = [
    ("AD4030_LAST_CONT_COUNT", "missing latched previous-slot count register define"),
    ("prev_slot_pending", "missing one-shot previous-slot processing guard"),
    ("last_cont_count", "missing RTL latched previous-slot count register"),
]

failed = False
for token, msg in checks:
    haystack = main_c + siu_hw + rtl
    if token not in haystack:
        print(f"FAIL: {msg}")
        failed = True

if "prev_round_count = hw_rounds;" in main_c:
    print("FAIL: still using live hw_rounds as previous-slot round count")
    failed = True

if failed:
    sys.exit(1)

print("PASS")
