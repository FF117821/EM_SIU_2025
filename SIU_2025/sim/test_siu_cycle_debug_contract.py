from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "vitis_ws" / "siu_fw" / "src"


def read(name):
    return (SRC / name).read_text(encoding="utf-8")


def test_dbg_cycle_command_is_parsed():
    header = read("siu_dbg_stream.h")
    source = read("siu_dbg_stream.c")

    assert "DBG CYCLE" in header
    assert "dbg_stream_cycle_requested" in header
    assert "dbg_cycle_request" in source
    assert "dbg_stream_cycle_requested" in source


def test_main_buffers_full_8_phase_cycle():
    main = read("main.c")

    assert "cycle_value[8][NUM_SEN_LANES]" in main
    assert "cycle_valid_mask" in main
    assert "print_cycle_mirror" in main
    assert "domain=slot_value" not in main
    assert "domain=norm_q8_24" not in main
    assert "domain=voltage_q8_24" in main
    assert "CYCLE" in main
    assert "0x%02x" in main


def test_cycle_output_contains_64_values():
    main = read("main.c")

    assert "for (int slot = 0; slot < 8; slot++)" in main
    assert "for (int lane = 0; lane < NUM_SEN_LANES; lane++)" in main
    assert "cycle_value[slot][lane]" in main


def test_invalid_slot_clears_cycle_validity():
    main = read("main.c")

    assert "cycle_valid_mask &= ~(1U << slot_idx)" in main
    assert "cycle_valid_mask |= (1U << slot_idx)" in main


def test_cycle_mask_resets_when_cycle_counter_changes():
    main = read("main.c")

    assert "cycle_snapshot_initialized" in main
    assert "cycle_snapshot_id" in main
    assert "cycle != cycle_snapshot_id" in main
    assert "cycle_valid_mask = 0" in main


def test_cycle_frame_payload_uses_q8_24_values():
    main = read("main.c")

    assert "cycle_norm_value[8][NUM_SEN_LANES]" in main
    assert "siu_normalize_q8_24" in main
    assert "domain=slot_value" not in main
    assert "domain=norm_q8_24" not in main
    assert "domain=voltage_q8_24" in main


def test_main_prints_extractraw_from_shared_debug_capture():
    main = read("main.c")

    assert "extract_raw_request_pending" in main
    assert "dbg_stream_extract_raw_requested" in main
    assert "extract_debug_result_t" in main
    assert "siu_extract_debug_capture" in main
    assert "EXTRACTRAW cyc=" in main
    assert "formula=" in main
    assert "span=" in main
    assert "slope=" in main


def test_main_sends_complete_cycle_frame_once_valid():
    main = read("main.c")

    assert "SIU_CYCLE_FRAME_SIZE" in main
    assert "siu_422_build_cycle_frame" in main
    assert "cycle_frame_sent" in main
    assert "cycle_valid_mask == 0xFFU" in main
    assert "siu_422_send(uart1.Config.BaseAddress, frame_buf, len)" in main
