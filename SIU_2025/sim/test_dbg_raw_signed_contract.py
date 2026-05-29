from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "vitis_ws" / "siu_fw" / "src"
DBG = SRC / "siu_dbg_stream.c"
MAIN = SRC / "main.c"
DMA = SRC / "siu_dma.c"


def test_raw_debug_prints_signed_24bit_values_as_one_64_point_row():
    source = DBG.read_text(encoding="utf-8")
    header = (SRC / "siu_dbg_stream.h").read_text(encoding="utf-8")

    assert "sign_extend_24" in source
    assert 'uart0_puts_raw("RAW64,")' in source
    assert "dbg_stream_print_raw64_line" in source
    assert "uart0_put_int_raw(val)" in source
    assert "format=RAW64,cycle,slot,lane,count,first_round,last_round,signed..." in source
    assert "dbg_stream_feed_slot" in header
    assert "uint8_t cycle" in header
    assert "uint8_t slot" in header


def test_dbg_on_continuous_mode_outputs_64_point_rows():
    dbg = DBG.read_text(encoding="utf-8")
    header = (SRC / "siu_dbg_stream.h").read_text(encoding="utf-8")
    main = MAIN.read_text(encoding="utf-8")

    assert "#define DBG_CONT_SAMPLES_PER_SLOT 64" in dbg
    assert "dbg_stream_print_raw64_line" in dbg
    assert "xil_printf(\"RAW" not in dbg
    assert "DBG RAW" not in dbg
    assert "DBG_RAW_" not in dbg
    assert "dbg_slots_remaining" not in dbg
    assert "DBG ON <lane> [N]" in header
    assert "DBG ON <lane> [N] [samples]" not in header
    assert "DBG RAW" not in header
    assert "dbg_samples_per_slot = samples_arg" not in dbg
    assert "dbg_stream_feed_slot" in main
    assert "dbg_stream_slot_done();" not in main
    assert "sample_idx" not in main


def test_late_dma_is_reset_at_next_coil_edge():
    main = MAIN.read_text(encoding="utf-8")

    assert "[DROP] late DMA" in main
    assert "prev_slot_pending && prev_slot_valid && ((uint8_t)prev_slot_idx != current_slot) && !siu_dma_s2mm_done()" in main
    assert "SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, 0x00);" in main
    assert "siu_dma_reset_s2mm();" in main
    assert "SIU_Wr(AD4030_BASE, AD4030_CONT_CTRL, late_cont_ctrl);" in main
    assert "dma_arm_slot = current_slot;" in main


def test_dma_reset_cannot_spin_forever():
    dma = DMA.read_text(encoding="utf-8")

    assert "SIU_DMA_RESET_TIMEOUT" in dma
    assert "reset timeout" in dma
    assert "while (SIU_Rd(AXI_DMA_BASE, DMA_S2MM_DMACR) & 0x04)\n        ;" not in dma
