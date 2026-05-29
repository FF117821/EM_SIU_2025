import subprocess
import sys
from pathlib import Path

import pytest

from check_extractraw_line import c_div, div_round, normalize_q8_24, parse_line, verify_record

SCRIPT_PATH = Path(__file__).with_name("check_extractraw_line.py")


LINE = (
    "EXTRACTRAW cyc=7 slot=2 lane=6 rounds=1516 "
    "idx=166,478,791,1103 "
    "h1_raw=1000,1002,998,1004,996,1001,999,1000 "
    "l1_raw=100,102,98,104,96,101,99,100 "
    "h2_raw=1500,1502,1498,1504,1496,1501,1499,1500 "
    "l2_raw=300,302,298,304,296,301,299,300 "
    "avg=1000,100,1500,300 "
    "diff=900,1200 "
    "formula=525,1050,900,1200 "
    "span=8,8,8,8 "
    "slope=0,0,0,0 "
    "gain=0 q8_24=00000067"
)


def _run_cli(input_text: str = "") -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(SCRIPT_PATH)],
        input=input_text,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )


def test_parse_extractraw_line():
    record = parse_line(LINE)

    assert record["cycle"] == 7
    assert record["slot"] == 2
    assert record["lane"] == 6
    assert record["rounds"] == 1516
    assert record["avg"] == [1000, 100, 1500, 300]
    assert record["diff"] == [900, 1200]
    assert record["formula"] == [525, 1050, 900, 1200]
    assert record["gain"] == 0
    assert record["q8_24"] == 0x00000067


def test_verify_extractraw_line():
    record = parse_line(LINE)
    result = verify_record(record)

    assert result["old_formula"] == 525
    assert result["avg_diff"] == 1050
    assert result["q8_24"] == 0x00000067
    assert result["ok"] is True


def test_verify_record_handles_negative_signed_formula_and_q8_representation():
    line = (
        "EXTRACTRAW cyc=42 slot=1 lane=0 rounds=8 "
        "idx=1,2,3,4 "
        "h1_raw=0,0,0,0,0,0,0,0 "
        "l1_raw=12,12,12,12,12,12,12,12 "
        "h2_raw=0,0,0,0,0,0,0,0 "
        "l2_raw=0,0,0,0,0,0,0,0 "
        "avg=0,12,0,0 "
        "diff=-12,0 "
        "formula=-3,-6,-12,0 "
        "span=0,0,0,0 "
        "slope=0,0,0,0 "
        "gain=0 q8_24=FFFFFFFF"
    )
    record = parse_line(line)
    result = verify_record(record)

    assert result["old_formula"] == -3
    assert result["q8_24"] == 0xFFFFFFFF
    assert result["q8_24"] == ((-1) & 0xFFFFFFFF)
    assert result["ok"] is True


def test_normalize_q8_24_saturates_positive():
    # 10,986,526,338.05 is the transition point for gain 0x00.
    assert normalize_q8_24(10_986_526_339, 0) == 0x7FFFFFFF


def test_normalize_q8_24_saturates_negative():
    assert normalize_q8_24(-10_986_526_350, 0) == 0x80000000


def test_div_round_negative_matches_firmware_c_truncating_expression():
    product = -7000 * 1000
    gain_x100 = 5116

    assert div_round(product, gain_x100) == c_div(product - gain_x100 // 2, gain_x100)
    assert normalize_q8_24(-7000, 0) == (c_div(product - gain_x100 // 2, gain_x100) & 0xFFFFFFFF)


def test_parse_line_accepts_0x_prefixed_q8_hex():
    record = parse_line(LINE.replace("q8_24=00000067", "q8_24=0x00000067"))

    assert record["q8_24"] == 0x00000067


def test_parse_line_rejects_missing_field():
    bad_line = "EXTRACTRAW cyc=1 slot=0 lane=0 rounds=8 idx=1,2,3,4"

    with pytest.raises(ValueError, match="missing required field"):
        parse_line(bad_line)


def test_parse_line_rejects_bad_integer():
    bad_line = LINE.replace("slot=2", "slot=abc")

    with pytest.raises(ValueError, match="invalid value"):
        parse_line(bad_line)


def test_parse_line_rejects_bad_raw_length():
    bad_line = (
        "EXTRACTRAW cyc=7 slot=2 lane=6 rounds=1516 "
        "idx=166,478,791,1103 "
        "h1_raw=1000,1002,998,1004,996,1001,999 "
        "l1_raw=100,102,98,104,96,101,99,100 "
        "h2_raw=1500,1502,1498,1504,1496,1501,1499,1500 "
        "l2_raw=300,302,298,304,296,301,299,300 "
        "avg=1000,100,1500,300 "
        "diff=900,1200 "
        "formula=525,1050,900,1200 "
        "span=8,8,8,8 "
        "slope=0,0,0,0 "
        "gain=0 q8_24=00000067"
    )

    with pytest.raises(ValueError, match="h1_raw must contain exactly 8 values"):
        parse_line(bad_line)


def test_parse_line_rejects_empty_comma_token():
    bad_line = LINE.replace(
        "h1_raw=1000,1002,998,1004,996,1001,999,1000",
        "h1_raw=1000,,998,1004,996,1001,999,1000",
    )

    with pytest.raises(ValueError, match="empty value in h1_raw"):
        parse_line(bad_line)


def test_parse_line_rejects_invalid_gain():
    bad_line = LINE.replace("gain=0", "gain=4")

    with pytest.raises(ValueError, match="gain must be 0, 1, 2, or 3"):
        parse_line(bad_line)


def test_parse_line_rejects_bad_q8_hex():
    bad_line = LINE.replace("q8_24=00000067", "q8_24=ZZZZZZZZ")

    with pytest.raises(ValueError, match="invalid q8_24"):
        parse_line(bad_line)


def test_parse_line_rejects_out_of_range_q8_hex():
    bad_line = LINE.replace("q8_24=00000067", "q8_24=0x100000000")

    with pytest.raises(ValueError, match="q8_24 out of range"):
        parse_line(bad_line)


def test_cli_pass_and_fail_for_malformed_line():
    ok = _run_cli(LINE + "\n")
    assert ok.returncode == 0
    assert "PASS" in ok.stdout

    bad = _run_cli(LINE.replace("q8_24=00000067", "q8_24=ZZZZZZZZ") + "\n")
    assert bad.returncode != 0
    assert "FAIL" in bad.stdout

    missing_file = subprocess.run(
        [sys.executable, str(SCRIPT_PATH), "__does_not_exist__.log"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )
    assert missing_file.returncode != 0
    assert "FAIL" in missing_file.stdout
