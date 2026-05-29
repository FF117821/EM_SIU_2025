from pathlib import Path
import sys

p = Path(r"E:/MyData/XILINX/RX_EM/RX_EM_SIU/SIU_2025/src/pl/axi_ad4030_24.v")
text = p.read_text(encoding="utf-8", errors="ignore")
missing = []
checks = [
    ("reg [15:0] last_cont_count;", "missing register declaration"),
    ("6'd31: r_data <= {16'd0, last_cont_count};", "missing AXI read mux exposure"),
    ("last_cont_count <= cont_count;", "missing latch update"),
]
for token, msg in checks:
    if token not in text:
        missing.append(msg)
if missing:
    print("FAIL:")
    for msg in missing:
        print(msg)
    sys.exit(1)
print("PASS")
