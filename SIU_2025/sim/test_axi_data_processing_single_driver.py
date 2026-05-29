from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "src" / "pl" / "axi_data_processing.v"


def main() -> int:
    source = RTL.read_text(encoding="utf-8")
    blocks = re.split(r"\balways\s*@", source)
    signals = ["reg_thresh_high", "reg_thresh_low", "reg_hyst"]

    failed = False
    for signal in signals:
        driven_blocks = [index for index, block in enumerate(blocks[1:], start=1)
                         if re.search(rf"\b{signal}\s*<=", block)]
        if len(driven_blocks) != 1:
            print(f"FAIL {signal} driven by always blocks {driven_blocks}")
            failed = True

    if failed:
        return 1

    print("PASS axi_data_processing threshold registers are single-driver")
    return 0


if __name__ == "__main__":
    sys.exit(main())
