from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
MAIN = ROOT / "vitis_ws" / "siu_fw" / "src" / "main.c"
RTL = ROOT / "src" / "pl" / "axi_data_processing.v"
NORMALIZER = ROOT / "src" / "pl" / "normalizer.v"
NORMALIZER_TB = ROOT / "src" / "pl" / "tb_normalizer.v"
GAIN_CTRL = ROOT / "src" / "pl" / "gain_ctrl.v"
SIU_HW = ROOT / "vitis_ws" / "siu_fw" / "src" / "siu_hw.h"
SIU_422_TX = ROOT / "vitis_ws" / "siu_fw" / "src" / "siu_422_tx.h"


def require(condition: bool, message: str) -> bool:
    if condition:
        print(f"PASS {message}")
        return True
    print(f"FAIL {message}")
    return False


def extract_hex_write(main_c: str, reg: str) -> int | None:
    match = re.search(rf"{reg}\s*,\s*0x([0-9A-Fa-f]+)\)", main_c)
    return int(match.group(1), 16) if match else None


def main() -> int:
    main_c = MAIN.read_text(encoding="utf-8")
    rtl = RTL.read_text(encoding="utf-8")
    normalizer = NORMALIZER.read_text(encoding="utf-8")
    normalizer_tb = NORMALIZER_TB.read_text(encoding="utf-8")
    gain_ctrl = GAIN_CTRL.read_text(encoding="utf-8")
    siu_hw = SIU_HW.read_text(encoding="utf-8")
    siu_422_tx = SIU_422_TX.read_text(encoding="utf-8")
    high = extract_hex_write(main_c, "DP_GAIN_THRESH_HIGH")
    low = extract_hex_write(main_c, "DP_GAIN_THRESH_LOW")
    hyst = extract_hex_write(main_c, "DP_GAIN_HYST")
    ok = True

    ok &= require(high == 0x6B0000,
                  "firmware sets auto-gain high threshold to 0x6B0000")
    ok &= require(low == 0x090000,
                  "firmware sets auto-gain low threshold to 0x090000")
    ok &= require(hyst == 0x030000,
                  "firmware sets auto-gain hysteresis to 0x030000")
    if high is not None and hyst is not None:
        ok &= require(high + hyst == 0x6E0000,
                      "effective downshift threshold is 0x6E0000")
        ok &= require(high - hyst == 0x680000,
                      "effective safe upshift threshold is 0x680000")
    if low is not None and hyst is not None:
        ok &= require(low >= hyst and low - hyst == 0x060000,
                      "effective low-amplitude threshold is 0x060000")

    ok &= require("K_GAIN_5116" in rtl and "32'sd327936" in rtl,
                  "RTL normalizes 51.16x gain with corrected reciprocal")
    ok &= require("K_GAIN_351" in rtl and "32'sd4779834" in rtl,
                  "RTL normalizes 3.51x gain with corrected reciprocal")
    ok &= require("K_GAIN_023" in rtl and "32'sd72944417" in rtl,
                  "RTL normalizes 0.23x gain with corrected reciprocal")
    ok &= require("32'd5116" in rtl and "32'd351" in rtl and "32'd23" in rtl,
                  "RTL upshift prediction uses actual gain ratios 51.16/3.51/0.23")
    stale_ratio = re.search(r"32'd(51|15)(?![0-9])", rtl) is not None
    ok &= require(not stale_ratio,
                  "RTL no longer uses stale 51/15/1 gain ratios")
    ok &= require("low_cmp >> 4" not in rtl,
                  "up_block releases at low_cmp instead of low_cmp/16")

    ok &= require("K_GAIN_5116" in normalizer and "32'sd327936" in normalizer,
                  "standalone normalizer uses 51.16x reciprocal")
    ok &= require("K_GAIN_351" in normalizer and "32'sd4779834" in normalizer,
                  "standalone normalizer uses 3.51x reciprocal")
    ok &= require("K_GAIN_023" in normalizer and "32'sd72944417" in normalizer,
                  "standalone normalizer uses 0.23x reciprocal")
    ok &= require("K51" not in normalizer and "K15" not in normalizer,
                  "standalone normalizer no longer uses stale 51/15 constants")
    ok &= require("51.16x" in normalizer_tb and "3.51x" in normalizer_tb and "0.23x" in normalizer_tb,
                  "normalizer testbench documents actual gain states")
    ok &= require("51.16x" in gain_ctrl and "3.51x" in gain_ctrl and "0.23x" in gain_ctrl,
                  "legacy gain_ctrl documents actual gain states")
    ok &= require("GAIN_5116X" in siu_hw and "GAIN_351X" in siu_hw and "GAIN_023X" in siu_hw,
                  "firmware gain macros use actual gain names")
    ok &= require("00=51.16x" in siu_422_tx and "01=3.51x" in siu_422_tx and "10=0.23x" in siu_422_tx,
                  "422 gain metadata comment uses actual gain states")

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
