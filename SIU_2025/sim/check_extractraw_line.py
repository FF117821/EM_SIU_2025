import argparse
import re
import sys

GAIN_X100 = {0: 5116, 1: 351, 2: 23, 3: 5116}
ADC_FULL_SCALE_CODE = 8388608
ADC_DIFF_UV_FULL_SCALE = 5000000


def c_div(value: int, divisor: int) -> int:
    if value >= 0:
        return value // divisor
    return -((-value) // divisor)


def div_round(value: int, divisor: int) -> int:
    if value >= 0:
        return c_div(value + divisor // 2, divisor)
    return c_div(value - divisor // 2, divisor)


def parse_int_list(value: str, *, required_len: int | None = None, name: str) -> list[int]:
    if not value:
        raise ValueError(f"{name} is empty")

    parts = value.split(",")
    if not parts:
        raise ValueError(f"{name} is empty")
    if any(part == "" for part in parts):
        raise ValueError(f"empty value in {name}")

    try:
        values = [int(part, 0) for part in parts]
    except ValueError as exc:
        raise ValueError(f"invalid integer in {name}") from exc

    if required_len is not None and len(values) != required_len:
        raise ValueError(f"{name} must contain exactly {required_len} values")

    return values


def parse_q8_24(raw: str) -> int:
    text = raw[2:] if raw.lower().startswith("0x") else raw
    if not text or not re.fullmatch(r"[0-9a-fA-F]+", text):
        raise ValueError(f"invalid q8_24: {raw}")

    value = int(text, 16)
    if value > 0xFFFFFFFF:
        raise ValueError(f"q8_24 out of range: {raw}")
    return value


def parse_line(line: str) -> dict:
    if not line.startswith("EXTRACTRAW "):
        raise ValueError("line does not start with EXTRACTRAW")

    fields = {}
    for key, value in re.findall(r"([a-z0-9_]+)=([^ ]+)", line):
        fields[key] = value

    required_fields = [
        "cyc",
        "slot",
        "lane",
        "rounds",
        "idx",
        "h1_raw",
        "l1_raw",
        "h2_raw",
        "l2_raw",
        "avg",
        "diff",
        "formula",
        "span",
        "slope",
        "gain",
        "q8_24",
    ]
    missing = [field for field in required_fields if field not in fields]
    if missing:
        raise ValueError(f"missing required field(s): {', '.join(sorted(missing))}")

    try:
        cycle = int(fields["cyc"], 0)
        slot = int(fields["slot"], 0)
        lane = int(fields["lane"], 0)
        rounds = int(fields["rounds"], 0)
        gain = int(fields["gain"], 0)
    except ValueError as exc:
        raise ValueError(f"invalid value in scalar field: {exc}") from exc

    if gain not in GAIN_X100:
        raise ValueError("gain must be 0, 1, 2, or 3")

    record = {
        "cycle": cycle,
        "slot": slot,
        "lane": lane,
        "rounds": rounds,
        "idx": parse_int_list(fields["idx"], name="idx"),
        "h1_raw": parse_int_list(fields["h1_raw"], required_len=8, name="h1_raw"),
        "l1_raw": parse_int_list(fields["l1_raw"], required_len=8, name="l1_raw"),
        "h2_raw": parse_int_list(fields["h2_raw"], required_len=8, name="h2_raw"),
        "l2_raw": parse_int_list(fields["l2_raw"], required_len=8, name="l2_raw"),
        "avg": parse_int_list(fields["avg"], name="avg"),
        "diff": parse_int_list(fields["diff"], name="diff"),
        "formula": parse_int_list(fields["formula"], name="formula"),
        "span": parse_int_list(fields["span"], name="span"),
        "slope": parse_int_list(fields["slope"], name="slope"),
        "gain": gain,
        "q8_24": parse_q8_24(fields["q8_24"]),
    }
    return record


def avg(values: list[int]) -> int:
    return c_div(sum(values), len(values))


def span(values: list[int]) -> int:
    return max(values) - min(values)


def normalize_q8_24(slot_value: int, gain_state: int) -> int:
    gain_x100 = GAIN_X100[gain_state & 0x03]
    product = slot_value * 1000
    if product > gain_x100 * 0x7FFFFFFF:
        return 0x7FFFFFFF
    if product < gain_x100 * -0x80000000:
        return 0x80000000
    value = div_round(product, gain_x100)
    return value & 0xFFFFFFFF


def verify_record(record: dict) -> dict:
    avgs = [
        avg(record["h1_raw"]),
        avg(record["l1_raw"]),
        avg(record["h2_raw"]),
        avg(record["l2_raw"]),
    ]
    d1 = avgs[0] - avgs[1]
    d2 = avgs[2] - avgs[3]
    old_formula = c_div(d1 + d2, 4)
    avg_diff = c_div(d1 + d2, 2)
    q8_24 = normalize_q8_24(old_formula, record["gain"])
    spans = [span(record["h1_raw"]), span(record["l1_raw"]), span(record["h2_raw"]), span(record["l2_raw"])]
    slopes = [
        record["h1_raw"][-1] - record["h1_raw"][0],
        record["l1_raw"][-1] - record["l1_raw"][0],
        record["h2_raw"][-1] - record["h2_raw"][0],
        record["l2_raw"][-1] - record["l2_raw"][0],
    ]
    ok = (
        avgs == record["avg"] and
        [d1, d2] == record["diff"] and
        [old_formula, avg_diff, d1, d2] == record["formula"] and
        spans == record["span"] and
        slopes == record["slope"] and
        q8_24 == record["q8_24"]
    )
    return {
        "ok": ok,
        "avg": avgs,
        "diff": [d1, d2],
        "old_formula": old_formula,
        "avg_diff": avg_diff,
        "q8_24": q8_24,
        "span": spans,
        "slope": slopes,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("path", nargs="?", help="file containing EXTRACTRAW lines; stdin is used when omitted")
    args = parser.parse_args()

    try:
        if args.path:
            with open(args.path, encoding="utf-8") as fp:
                lines = fp.read().splitlines()
        else:
            lines = sys.stdin.read().splitlines()
    except OSError as exc:
        print(f"FAIL {exc}")
        return 1

    checked = 0
    failed = 0
    for line_no, line in enumerate(lines, start=1):
        if not line.startswith("EXTRACTRAW "):
            continue

        try:
            record = parse_line(line)
            result = verify_record(record)
            checked += 1
            status = "PASS" if result["ok"] else "FAIL"
            print(f"{status} cycle={record['cycle']} slot={record['slot']} lane={record['lane']} q8_24=0x{result['q8_24']:08X}")
            if not result["ok"]:
                failed += 1
        except ValueError as exc:
            failed += 1
            print(f"FAIL line {line_no}: {exc}")

    if checked == 0:
        if failed == 0:
            print("FAIL no EXTRACTRAW lines found")
        return 1
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
