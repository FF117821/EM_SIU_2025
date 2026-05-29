#include <stdint.h>
#include <stdio.h>

#define SIU_422_TX_HOST_TEST 1
#include "../vitis_ws/siu_fw/src/siu_422_tx.c"

static int expect_i32(int32_t actual, int32_t expected, const char *name)
{
    if (actual != expected) {
        printf("FAIL %s actual=%ld expected=%ld\n", name, (long)actual, (long)expected);
        return 1;
    }
    return 0;
}

static int expect_u8(uint8_t actual, uint8_t expected, const char *name)
{
    if (actual != expected) {
        printf("FAIL %s actual=0x%02X expected=0x%02X\n", name, actual, expected);
        return 1;
    }
    return 0;
}

static int expect_u16(uint16_t actual, uint16_t expected, const char *name)
{
    if (actual != expected) {
        printf("FAIL %s actual=0x%04X expected=0x%04X\n", name, actual, expected);
        return 1;
    }
    return 0;
}

static int expect_u32(uint32_t actual, uint32_t expected, const char *name)
{
    if (actual != expected) {
        printf("FAIL %s actual=0x%08lX expected=0x%08lX\n", name, (unsigned long)actual, (unsigned long)expected);
        return 1;
    }
    return 0;
}

static uint32_t read_be32(const uint8_t *buf, int off)
{
    return ((uint32_t)buf[off] << 24) |
           ((uint32_t)buf[off + 1] << 16) |
           ((uint32_t)buf[off + 2] << 8) |
           ((uint32_t)buf[off + 3]);
}

static uint16_t read_be16(const uint8_t *buf, int off)
{
    return (uint16_t)(((uint16_t)buf[off] << 8) | (uint16_t)buf[off + 1]);
}

static int test_legacy_slot_frame(void)
{
    uint8_t frame[FRAME_SIZE];
    uint32_t slot_value[NUM_SEN_LANES] = {
        0x00000001U,
        0x00000002U,
        0x00000003U,
        0x00000004U,
        0x00000005U,
        0x00000006U,
        0xFF8840FAU,
        0x0077C2A8U,
    };

    int len = siu_422_build_frame(frame, 0x01U, 0x23U, 0x06U,
                                  0x00000000U, 0x00000200U,
                                  slot_value);

    int fails = 0;
    fails += expect_i32(len, FRAME_SIZE, "legacy frame length");
    fails += expect_u8(frame[0], FRAME_HEADER_HI, "legacy frame header high");
    fails += expect_u8(frame[1], FRAME_HEADER_LO, "legacy frame header low");
    fails += expect_i32(siu_422_frame_lane_i32(frame, 6), (int32_t)0xFF8840FAU, "legacy lane6 offset signed value");
    fails += expect_i32(siu_422_frame_lane_i32(frame, 7), (int32_t)0x0077C2A8U, "legacy lane7 offset signed value");

    uint16_t crc = crc16_ccitt(frame, FRAME_SIZE - 2);
    fails += expect_u8(frame[FRAME_SIZE - 2], (uint8_t)(crc >> 8), "legacy crc high");
    fails += expect_u8(frame[FRAME_SIZE - 1], (uint8_t)crc, "legacy crc low");
    return fails;
}

static int test_normalize_q8_24(void)
{
    int fails = 0;

    fails += expect_i32(siu_normalize_q8_24(1000, 0), 195, "51.16x positive normalization");
    fails += expect_i32(siu_normalize_q8_24(-1000, 0), -195, "51.16x negative normalization");
    fails += expect_i32(siu_normalize_q8_24(100, 1), 285, "3.51x normalization");
    fails += expect_i32(siu_normalize_q8_24(10, 2), 435, "0.23x normalization");
    fails += expect_i32(siu_normalize_q8_24(0x7FFFFF, 2), 364722043, "positive normalization high range");
    fails += expect_i32(siu_normalize_q8_24(-0x800000, 2), -364722087, "negative normalization high range");
    fails += expect_i32(siu_normalize_q8_24(1000, 3), 195, "invalid gain defaults to 51.16x");

    return fails;
}

static int test_cycle_frame(void)
{
    uint8_t frame[SIU_CYCLE_FRAME_SIZE];
    uint32_t norm_value[8][NUM_SEN_LANES];
    uint32_t gain01[8];
    uint32_t gain23[8];

    for (int slot = 0; slot < 8; slot++) {
        gain01[slot] = 0x00001000U | (uint32_t)slot;
        gain23[slot] = 0x00002000U | (uint32_t)slot;
        for (int lane = 0; lane < NUM_SEN_LANES; lane++)
            norm_value[slot][lane] = 0x10000000U | ((uint32_t)slot << 8) | (uint32_t)lane;
    }

    int len = siu_422_build_cycle_frame(frame, 0x01U, 0x34U, 0xFFU, 0x0000030DU,
                                        gain01, gain23, norm_value);

    int fails = 0;
    fails += expect_i32(len, SIU_CYCLE_FRAME_SIZE, "cycle frame length");
    fails += expect_i32(SIU_CYCLE_FRAME_SIZE, 300, "cycle frame size constant");
    fails += expect_u8(frame[0], FRAME_HEADER_HI, "cycle frame header high");
    fails += expect_u8(frame[1], FRAME_HEADER_LO, "cycle frame header low");
    fails += expect_u8(frame[2], SIU_CYCLE_FRAME_TYPE, "cycle frame type");
    fails += expect_u8(frame[3], 0x01U, "cycle frame siu id");
    fails += expect_u8(frame[4], 0x34U, "cycle frame cycle id");
    fails += expect_u8(frame[5], 0xFFU, "cycle frame valid mask");
    fails += expect_u32(read_be32(frame, 6), 0x0000030DU, "cycle frame dp_valid");

    fails += expect_u16(read_be16(frame, 10), 0x1000U, "cycle frame gain01 slot0");
    fails += expect_u16(read_be16(frame, 24), 0x1007U, "cycle frame gain01 slot7");
    fails += expect_u16(read_be16(frame, 26), 0x2000U, "cycle frame gain23 slot0");
    fails += expect_u16(read_be16(frame, 40), 0x2007U, "cycle frame gain23 slot7");
    fails += expect_u32(read_be32(frame, 42 + ((2 * NUM_SEN_LANES + 3) * 4)), 0x10000203U,
                        "cycle frame slot2 lane3 payload");
    fails += expect_u32(read_be32(frame, 42 + ((7 * NUM_SEN_LANES + 7) * 4)), 0x10000707U,
                        "cycle frame slot7 lane7 payload");

    uint16_t crc = crc16_ccitt(frame, SIU_CYCLE_FRAME_SIZE - 2);
    fails += expect_u8(frame[SIU_CYCLE_FRAME_SIZE - 2], (uint8_t)(crc >> 8), "cycle frame crc high");
    fails += expect_u8(frame[SIU_CYCLE_FRAME_SIZE - 1], (uint8_t)crc, "cycle frame crc low");
    return fails;
}

static int test_realtime_frame(void)
{
    uint8_t frame[SIU_REALTIME_FRAME_SIZE];
    uint32_t norm_value[8][NUM_SEN_LANES];
    uint32_t gain01[8];
    uint32_t gain23[8];

    for (int slot = 0; slot < 8; slot++) {
        gain01[slot] = 0x00003000U | (uint32_t)slot;
        gain23[slot] = 0x00004000U | (uint32_t)slot;
        for (int lane = 0; lane < NUM_SEN_LANES; lane++)
            norm_value[slot][lane] = 0x20000000U | ((uint32_t)slot << 8) | (uint32_t)lane;
    }

    int len = siu_422_build_realtime_frame(frame, 0x02U, 0x35U, 0xFFU, 0xFFU,
                                           0x0000030DU, 0x11223344U,
                                           EM_SIU_BLOCK_CRC_DOMAIN_OK,
                                           0U, gain01, gain23, norm_value);

    int fails = 0;
    fails += expect_i32(len, SIU_REALTIME_FRAME_SIZE, "realtime frame length");
    fails += expect_i32(SIU_REALTIME_FRAME_SIZE, 328, "realtime frame size constant");
    fails += expect_u8(frame[0], FRAME_HEADER_HI, "realtime header high");
    fails += expect_u8(frame[1], FRAME_HEADER_LO, "realtime header low");
    fails += expect_u8(frame[2], SIU_REALTIME_FRAME_TYPE, "realtime type");
    fails += expect_u8(frame[3], EM_PROTO_VERSION, "realtime version");
    fails += expect_u16(read_be16(frame, 4), SIU_REALTIME_FRAME_SIZE, "realtime total length");
    fails += expect_u8(frame[6], EM_SIU_REALTIME_HEADER_LEN, "realtime header length");
    fails += expect_u8(frame[7], EM_SIU_FLAG_SNAPSHOT_COMPLETE, "realtime frame flags");
    fails += expect_u8(frame[8], 0x02U, "realtime siu id");
    fails += expect_u8(frame[9], 0x35U, "realtime seq");
    fails += expect_u8(frame[10], 0xFFU, "realtime slot mask");
    fails += expect_u8(frame[11], 0xFFU, "realtime lane mask");
    fails += expect_u32(read_be32(frame, 12), 0x0000030DU, "realtime dp_valid");
    fails += expect_u32(read_be32(frame, 16), 0x11223344U, "realtime siu tick");
    fails += expect_u16(read_be16(frame, 20), EM_SIU_BLOCK_CRC_DOMAIN_OK, "realtime block flags");
    fails += expect_u16(read_be16(frame, 22), EM_DATA_FORMAT_Q8_24_SLOT_MAJOR, "realtime data format");
    fails += expect_u16(read_be16(frame, 24), EM_SIU_REALTIME_GAIN01_OFFSET, "realtime gain01 offset");
    fails += expect_u16(read_be16(frame, 26), EM_SIU_REALTIME_GAIN23_OFFSET, "realtime gain23 offset");
    fails += expect_u16(read_be16(frame, 28), EM_SIU_REALTIME_VALUE_OFFSET, "realtime value offset");
    fails += expect_u16(read_be16(frame, 30), EM_RT_VALUE_COUNT, "realtime value count");
    fails += expect_u16(read_be16(frame, EM_SIU_REALTIME_GAIN01_OFFSET), 0x3000U, "realtime gain01 slot0");
    fails += expect_u16(read_be16(frame, EM_SIU_REALTIME_GAIN23_OFFSET + 14), 0x4007U, "realtime gain23 slot7");
    fails += expect_u32(read_be32(frame, EM_SIU_REALTIME_VALUE_OFFSET + ((2 * NUM_SEN_LANES + 3) * 4)), 0x20000203U,
                        "realtime slot2 lane3 payload");
    fails += expect_u32(read_be32(frame, EM_SIU_REALTIME_VALUE_OFFSET + ((7 * NUM_SEN_LANES + 7) * 4)), 0x20000707U,
                        "realtime slot7 lane7 payload");
    fails += expect_u32(read_be32(frame, EM_SIU_REALTIME_SOURCE_DROP_OFFSET), 0U, "realtime source drop");
    fails += expect_u16(read_be16(frame, EM_SIU_REALTIME_SOURCE_DROP_OFFSET + 4), 0U, "realtime reserved");

    uint16_t crc = crc16_ccitt(frame, SIU_REALTIME_FRAME_SIZE - 2);
    fails += expect_u16(read_be16(frame, EM_SIU_REALTIME_CRC_OFFSET), crc, "realtime crc");
    return fails;
}

int main(void)
{
    int fails = 0;

    fails += test_legacy_slot_frame();
    fails += test_normalize_q8_24();
    fails += test_cycle_frame();
    fails += test_realtime_frame();

    if (fails != 0)
        return 1;

    printf("PASS siu_422_frame normalization and cycle protocol\n");
    return 0;
}
