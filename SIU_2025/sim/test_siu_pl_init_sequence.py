from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
MAIN_C = ROOT / "vitis_ws" / "siu_fw" / "src" / "main.c"


def extract_function(source: str, name: str) -> str:
    match = re.search(rf"static\s+void\s+{name}\s*\([^)]*\)\s*\{{", source)
    if not match:
        raise AssertionError(f"missing function {name}")

    depth = 0
    for index in range(match.end() - 1, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[match.end():index]
    raise AssertionError(f"unterminated function {name}")


def main() -> int:
    body = extract_function(MAIN_C.read_text(encoding="utf-8"), "pl_init")
    dp_section = body.split("/* --- Data Processing --- */", 1)[1].split("/* --- DAC Cal --- */", 1)[0]

    dp_ctrl_writes = re.findall(
        r"SIU_Wr\s*\(\s*DATA_PROC_BASE\s*,\s*DP_CTRL\s*,\s*(0x[0-9A-Fa-f]+|\d+)\s*\)",
        dp_section,
    )

    expected = ["0x00", "0x05", "0x00", "0x05"]
    if dp_ctrl_writes != expected:
        print(f"FAIL DP_CTRL init sequence actual={dp_ctrl_writes} expected={expected}")
        return 1

    first_enable = dp_section.find("SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x05)")
    retrigger_disable = dp_section.find("SIU_Wr(DATA_PROC_BASE, DP_CTRL, 0x00)", first_enable + 1)
    wait_between = dp_section.find("usleep", first_enable, retrigger_disable)
    if wait_between < 0:
        print("FAIL missing wait before DataProcessing enable re-trigger")
        return 1

    print("PASS DataProcessing init re-triggers MCP23S17 setup")
    return 0


if __name__ == "__main__":
    sys.exit(main())
