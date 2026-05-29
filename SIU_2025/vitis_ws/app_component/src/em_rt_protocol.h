#ifndef EM_RT_PROTOCOL_H
#define EM_RT_PROTOCOL_H

#include <stdint.h>

#define EM_FRAME_HEADER_HI 0x55U
#define EM_FRAME_HEADER_LO 0xAAU
#define EM_PROTO_VERSION 1U
#define EM_RT_LANES 8U
#define EM_RT_SLOTS 8U
#define EM_RT_VALUE_COUNT (EM_RT_SLOTS * EM_RT_LANES)

#define EM_SIU_LEGACY_CYCLE_TYPE 0x31U
#define EM_SIU_LEGACY_CYCLE_LEN 300U
#define EM_SIU_REALTIME_TYPE 0x32U
#define EM_SIU_REALTIME_LEN 328U
#define EM_SIU_REALTIME_HEADER_LEN 32U

#define EM_SIU_REALTIME_GAIN01_OFFSET 32U
#define EM_SIU_REALTIME_GAIN23_OFFSET 48U
#define EM_SIU_REALTIME_VALUE_OFFSET 64U
#define EM_SIU_REALTIME_SOURCE_DROP_OFFSET 320U
#define EM_SIU_REALTIME_CRC_OFFSET 326U

#define EM_DATA_FORMAT_Q8_24_SLOT_MAJOR 1U

#define EM_SIU_FLAG_SNAPSHOT_COMPLETE (1U << 0)
#define EM_SIU_FLAG_SLOT_PARTIAL      (1U << 1)
#define EM_SIU_FLAG_DP_INVALID        (1U << 2)
#define EM_SIU_FLAG_GAIN_TRANSITION   (1U << 3)
#define EM_SIU_FLAG_SOURCE_DROPPED    (1U << 4)

#define EM_SIU_BLOCK_CRC_DOMAIN_OK    (1U << 0)
#define EM_SIU_BLOCK_SEQ_RESET        (1U << 1)
#define EM_SIU_BLOCK_VM_GAIN_INVALID  (1U << 2)

static inline void em_put_be16(uint8_t *buf, int *idx, uint16_t value)
{
    buf[(*idx)++] = (uint8_t)(value >> 8);
    buf[(*idx)++] = (uint8_t)value;
}

static inline void em_put_be32(uint8_t *buf, int *idx, uint32_t value)
{
    buf[(*idx)++] = (uint8_t)(value >> 24);
    buf[(*idx)++] = (uint8_t)(value >> 16);
    buf[(*idx)++] = (uint8_t)(value >> 8);
    buf[(*idx)++] = (uint8_t)value;
}

static inline uint16_t em_crc16_ccitt(const uint8_t *data, int len)
{
    uint16_t crc = 0xFFFFU;

    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            if ((crc & 0x8000U) != 0U)
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            else
                crc = (uint16_t)(crc << 1);
        }
    }

    return crc;
}

#endif
