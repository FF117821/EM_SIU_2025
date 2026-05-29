from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
HW = ROOT / "vitis_ws" / "siu_fw" / "src" / "siu_hw.h"
MAIN = ROOT / "vitis_ws" / "siu_fw" / "src" / "main.c"


def require(condition: bool, message: str) -> bool:
    if condition:
        print(f"PASS {message}")
        return True
    print(f"FAIL {message}")
    return False


def main() -> int:
    hw = HW.read_text(encoding="utf-8")
    main_c = MAIN.read_text(encoding="utf-8")
    ok = True

    ok &= require("AD4030_SLOT_GAIN_INVALID" in hw,
                  "siu_hw.h defines AD4030_SLOT_GAIN_INVALID")
    ok &= require(re.search(r"AD4030_SLOT_INVALID_MASK[\s\S]*AD4030_SLOT_GAIN_INVALID", hw) is not None,
                  "AD4030_SLOT_INVALID_MASK includes gain invalid")
    ok &= require("AD4030_VM_STATUS_GAIN_INVALID" in hw,
                  "siu_hw.h defines AD4030_VM_STATUS_GAIN_INVALID")
    ok &= require("AD4030_SLOT_DONE_STATUS" in hw,
                  "siu_hw.h defines per-slot completed status registers")
    ok &= require(re.search(r"SIU_Rd\s*\(\s*AD4030_BASE\s*,\s*AD4030_SLOT_DONE_STATUS\s*\(\s*slot_idx\s*\)\s*\)", main_c) is not None,
                  "main.c reads completed status for the completed slot index")
    ok &= require(re.search(r"SIU_Wr\s*\(\s*AD4030_BASE\s*,\s*AD4030_VM_CONFIG\s*,\s*0x41\s*\)", main_c) is not None,
                  "main.c enables VM monitoring in AD4030_VM_CONFIG")
    ok &= require("DP_GAIN_SNAPSHOT_01" in hw and "DP_GAIN_SNAPSHOT_23" in hw,
                  "siu_hw.h defines stable DP gain snapshot registers")

    invalid_branch = re.search(
        r"if\s*\(\s*slot_status\s*&\s*AD4030_SLOT_INVALID_MASK\s*\)[\s\S]*?continue\s*;",
        main_c,
    )
    extract_call = main_c.find("siu_extract_slot")
    invalid_pos = invalid_branch.start() if invalid_branch else -1
    ok &= require(invalid_branch is not None and invalid_pos != -1 and invalid_pos < extract_call,
                  "main.c drops invalid slots before siu_extract_slot")

    vm_guard = re.search(
        r"AD4030_VM_STATUS[\s\S]{0,500}AD4030_VM_STATUS_GAIN_INVALID[\s\S]{0,500}DAC_VM_LATEST",
        main_c,
    )
    ok &= require(vm_guard is not None,
                  "main.c checks VM gain invalid before DAC_VM_LATEST update")
    ok &= require("vm_st=0x%08x" in main_c and "vm0=0x%08x" in main_c and "dac_vm=0x%08x" in main_c,
                  "DBG STATUS exposes VM status, VM0, and DAC_VM_LATEST for serial-only validation")

    snapshot_use = re.search(
        r"DP_GAIN_SNAPSHOT_01[\s\S]{0,300}DP_GAIN_SNAPSHOT_23[\s\S]{0,3000}siu_422_build_frame",
        main_c,
    )
    ok &= require(snapshot_use is not None,
                  "main.c uses stable gain snapshots for 422 gain metadata")

    dbg_h = (ROOT / "vitis_ws" / "siu_fw" / "src" / "siu_dbg_stream.h").read_text(encoding="utf-8")
    dbg_c = (ROOT / "vitis_ws" / "siu_fw" / "src" / "siu_dbg_stream.c").read_text(encoding="utf-8")
    ok &= require("DBG EXTRACTRAW [lane]" in dbg_h,
                  "siu_dbg_stream.h documents DBG EXTRACTRAW")
    ok &= require("dbg_stream_extract_raw_requested" in dbg_h and "dbg_stream_extract_raw_lane" in dbg_h,
                  "siu_dbg_stream.h exposes extract raw request accessors")
    ok &= require("dbg_extract_raw_request" in dbg_c and "dbg_extract_raw_lane_request" in dbg_c,
                  "siu_dbg_stream.c stores extract raw request state")
    ok &= require("cmd_buf[11] == 'R'" in dbg_c and "cmd_buf[13] == 'W'" in dbg_c,
                  "siu_dbg_stream.c parses EXTRACTRAW before EXTRACT")

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
