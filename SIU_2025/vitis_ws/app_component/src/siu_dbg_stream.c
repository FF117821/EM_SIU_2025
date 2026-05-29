#include "siu_dbg_stream.h"
#include "siu_hw.h"
#include "siu_422_tx.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "xparameters.h"

/* UART0 base for direct TX */
#define UART0_BASE    XPAR_XUARTPS_0_BASEADDR
#define UART_SR_OFF   0x2C    /* Channel Status Register */
#define UART_FIFO_OFF 0x30    /* TX/RX FIFO */
#define UART_SR_TXFULL  0x10  /* TX FIFO full flag */
#define UART_SR_RXEMPTY 0x02
#define DBG_CONT_SAMPLES_PER_SLOT 64

static int    dbg_enabled;
static int    dbg_channel;     /* raw lane 0-7 */
static int    dbg_decimate;    /* 每N个slot输出一次 */
static int    dbg_samples_per_slot;
static uint32_t dbg_feed_count;
static uint32_t dbg_send_count;
static int dbg_status_request;
static int dbg_frame_request;
static int dbg_cycle_request;
static int dbg_extract_request;
static int dbg_extract_lane_request;
static int dbg_extract_raw_request;
static int dbg_extract_raw_lane_request;
static int dbg_sdo_order_request;
static int dbg_dac_auto_request;

/* Simple command parser */
#define CMD_BUF_LEN  32
static char   cmd_buf[CMD_BUF_LEN];
static int    cmd_pos;

static int32_t sign_extend_24(uint32_t raw);

static void uart0_putbyte(uint8_t b)
{
    while (Xil_In32(UART0_BASE + UART_SR_OFF) & UART_SR_TXFULL)
        ;
    Xil_Out32(UART0_BASE + UART_FIFO_OFF, b);
}

static void uart0_puts_raw(const char *s)
{
    while (*s)
        uart0_putbyte((uint8_t)*s++);
}

static void uart0_put_uint_raw(uint32_t value)
{
    char buf[10];
    int pos = 0;

    if (value == 0U) {
        uart0_putbyte('0');
        return;
    }

    while (value > 0U) {
        buf[pos++] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    while (pos > 0)
        uart0_putbyte((uint8_t)buf[--pos]);
}

static void uart0_put_int_raw(int32_t value)
{
    if (value < 0) {
        uart0_putbyte('-');
        value = -value;
    }
    uart0_put_uint_raw((uint32_t)value);
}

static uint16_t dbg_sample_round(uint16_t round_count, uint16_t sample_idx, uint16_t samples)
{
    if (samples <= 1U)
        return (uint16_t)(round_count / 2U);
    return (uint16_t)(((uint32_t)sample_idx * (uint32_t)(round_count - 1U)) / (uint32_t)(samples - 1U));
}

static void dbg_stream_print_raw64_line(uint8_t cycle, uint8_t slot, int lane,
                                        const volatile uint32_t *slot_data,
                                        uint16_t round_count,
                                        uint16_t samples)
{
    uint16_t first_round = dbg_sample_round(round_count, 0U, samples);
    uint16_t last_round = dbg_sample_round(round_count, (uint16_t)(samples - 1U), samples);

    uart0_puts_raw("RAW64,");
    uart0_put_uint_raw((uint32_t)cycle);
    uart0_putbyte(',');
    uart0_put_uint_raw((uint32_t)slot);
    uart0_putbyte(',');
    uart0_put_int_raw((int32_t)lane);
    uart0_putbyte(',');
    uart0_put_uint_raw((uint32_t)samples);
    uart0_putbyte(',');
    uart0_put_uint_raw((uint32_t)first_round);
    uart0_putbyte(',');
    uart0_put_uint_raw((uint32_t)last_round);

    for (uint16_t sample_idx = 0U; sample_idx < samples; sample_idx++) {
        uint16_t round_idx = dbg_sample_round(round_count, sample_idx, samples);
        int32_t val = sign_extend_24(slot_data[(uint32_t)round_idx * 8U + (uint32_t)lane]);
        uart0_putbyte(',');
        uart0_put_int_raw(val);
    }
    uart0_puts_raw("\r\n");
}

static void dbg_stream_print_vm8_line(uint8_t cycle, uint8_t slot)
{
    uint32_t status = SIU_Rd(AD4030_BASE, AD4030_VM_STATUS);

    uart0_puts_raw("VM8,");
    uart0_put_uint_raw((uint32_t)cycle);
    uart0_putbyte(',');
    uart0_put_uint_raw((uint32_t)slot);
    uart0_putbyte(',');
    uart0_put_uint_raw(status);

    for (uint32_t i = 0U; i < 8U; i++) {
        int32_t signed_code = sign_extend_24(SIU_Rd(AD4030_BASE, AD4030_VM_DATA(i)));
        int32_t vm_uv = siu_adc_opamp_uv(signed_code);
        uart0_putbyte(',');
        uart0_put_int_raw(vm_uv);
    }
    uart0_puts_raw("\r\n");
}

void dbg_stream_poll_rx(void)
{
    while (!(Xil_In32(UART0_BASE + UART_SR_OFF) & UART_SR_RXEMPTY)) {
        dbg_stream_rx_char((char)Xil_In32(UART0_BASE + UART_FIFO_OFF));
    }
}

void dbg_stream_init(void)
{
    dbg_enabled    = 0;
    dbg_channel    = 0;
    dbg_decimate   = 64;
    dbg_samples_per_slot = DBG_CONT_SAMPLES_PER_SLOT;
    dbg_feed_count    = 0;
    dbg_send_count    = 0;
    dbg_status_request = 0;
    dbg_frame_request = 0;
    dbg_cycle_request = 0;
    dbg_extract_request = 0;
    dbg_extract_lane_request = -1;
    dbg_extract_raw_request = 0;
    dbg_extract_raw_lane_request = 0;
    dbg_sdo_order_request = -1;
    dbg_dac_auto_request = -1;
    cmd_pos           = 0;
}

static int32_t sign_extend_24(uint32_t raw)
{
    raw &= 0x00FFFFFFU;
    return (raw & 0x00800000U) ? (int32_t)(raw | 0xFF000000U) : (int32_t)raw;
}

static int parse_uint_arg(int pos, int *value, int *next_pos)
{
    int n = 0;
    int i = pos;

    if (i >= cmd_pos || cmd_buf[i] < '0' || cmd_buf[i] > '9')
        return 0;

    while (i < cmd_pos && cmd_buf[i] >= '0' && cmd_buf[i] <= '9') {
        n = n * 10 + (cmd_buf[i] - '0');
        i++;
    }

    *value = n;
    if (next_pos)
        *next_pos = i;
    return 1;
}

static void process_cmd(void)
{
    cmd_buf[cmd_pos] = '\0';

    if (cmd_pos >= 7 &&
        cmd_buf[0] == 'D' && cmd_buf[1] == 'B' && cmd_buf[2] == 'G' && cmd_buf[3] == ' ') {

        if (cmd_pos >= 8 && cmd_buf[4] == 'O' && cmd_buf[5] == 'N' && cmd_buf[6] == ' ') {
            int ch = cmd_buf[7] - '0';
            if (ch >= 0 && ch <= 7) {
                int dec_arg = 64;
                dbg_channel = ch;
                if (cmd_pos > 9 && cmd_buf[8] == ' ') {
                    int n = 0;
                    if (parse_uint_arg(9, &n, 0) && n > 0)
                        dec_arg = n;
                }
                dbg_decimate = dec_arg;
                dbg_samples_per_slot = DBG_CONT_SAMPLES_PER_SLOT;
                dbg_feed_count = 0;
                dbg_send_count = 0;
                dbg_enabled = 1;
                xil_printf("[DBG] RAW ON lane=%d %s dec=%d samples=%d slots=continuous format=RAW64+VM8\r\n",
                           dbg_channel,
                           SIU_LaneName((unsigned)dbg_channel),
                           dbg_decimate,
                           dbg_samples_per_slot);
            }
        } else if (cmd_pos >= 7 && cmd_buf[4] == 'O' && cmd_buf[5] == 'F' && cmd_buf[6] == 'F') {
            dbg_enabled = 0;
            xil_printf("[DBG] RAW OFF\r\n");
        } else if (cmd_pos >= 10 &&
                   cmd_buf[4] == 'S' && cmd_buf[5] == 'T' && cmd_buf[6] == 'A') {
            dbg_status_request = 1;
        } else if (cmd_pos >= 9 &&
                   cmd_buf[4] == 'F' && cmd_buf[5] == 'R' && cmd_buf[6] == 'A' &&
                   cmd_buf[7] == 'M' && cmd_buf[8] == 'E') {
            dbg_frame_request = 1;
        } else if (cmd_pos >= 9 &&
                   cmd_buf[4] == 'C' && cmd_buf[5] == 'Y' && cmd_buf[6] == 'C' &&
                   cmd_buf[7] == 'L' && cmd_buf[8] == 'E') {
            dbg_cycle_request = 1;
        } else if (cmd_pos >= 14 &&
                   cmd_buf[4] == 'E' && cmd_buf[5] == 'X' && cmd_buf[6] == 'T' &&
                   cmd_buf[7] == 'R' && cmd_buf[8] == 'A' && cmd_buf[9] == 'C' &&
                   cmd_buf[10] == 'T' && cmd_buf[11] == 'R' && cmd_buf[12] == 'A' &&
                   cmd_buf[13] == 'W') {
            int lane = 0;
            if (cmd_pos > 15 && cmd_buf[14] == ' ') {
                int n = 0;
                if (parse_uint_arg(15, &n, 0) && n >= 0 && n <= 7)
                    lane = n;
            }
            dbg_extract_raw_lane_request = lane;
            dbg_extract_raw_request = 1;
        } else if (cmd_pos >= 11 &&
                   cmd_buf[4] == 'E' && cmd_buf[5] == 'X' && cmd_buf[6] == 'T' &&
                   cmd_buf[7] == 'R' && cmd_buf[8] == 'A' && cmd_buf[9] == 'C' &&
                   cmd_buf[10] == 'T') {
            int lane = -1;
            if (cmd_pos > 12 && cmd_buf[11] == ' ') {
                int n = 0;
                if (parse_uint_arg(12, &n, 0) && n >= 0 && n <= 7)
                    lane = n;
            }
            dbg_extract_lane_request = lane;
            dbg_extract_request = 1;
        } else if (cmd_pos >= 10 &&
                   cmd_buf[4] == 'D' && cmd_buf[5] == 'A' && cmd_buf[6] == 'C' && cmd_buf[7] == ' ') {
            if (cmd_buf[8] == 'O' && cmd_buf[9] == 'N')
                dbg_dac_auto_request = 1;
            else if (cmd_pos >= 11 && cmd_buf[8] == 'O' && cmd_buf[9] == 'F' && cmd_buf[10] == 'F')
                dbg_dac_auto_request = 0;
            else if (cmd_pos >= 14 && cmd_buf[8] == 'S' && cmd_buf[9] == 'T' && cmd_buf[10] == 'A')
                dbg_dac_auto_request = 2;
        } else if (cmd_pos >= 9 &&
                   cmd_buf[4] == 'S' && cmd_buf[5] == 'D' && cmd_buf[6] == 'O' && cmd_buf[7] == ' ') {
            if (cmd_buf[8] >= '0' && cmd_buf[8] <= '2') {
                dbg_sdo_order_request = cmd_buf[8] - '0';
            }
        }
    }
    cmd_pos = 0;
}

void dbg_stream_rx_char(char c)
{
    if (c == '\r' || c == '\n') {
        if (cmd_pos > 0) process_cmd();
    } else {
        if (cmd_pos < CMD_BUF_LEN - 1)
            cmd_buf[cmd_pos++] = c;
    }
}

void dbg_stream_feed_slot(uint8_t cycle, uint8_t slot, const volatile uint32_t *slot_data, uint16_t round_count)
{
    if (!dbg_enabled || round_count == 0U)
        return;

    dbg_feed_count++;
    if ((dbg_feed_count % (uint32_t)dbg_decimate) != 0U)
        return;

    uint16_t samples = (uint16_t)dbg_samples_per_slot;
    if (samples == 0U)
        samples = 1U;
    if (samples > round_count)
        samples = round_count;

    dbg_stream_print_raw64_line(cycle, slot, dbg_channel, slot_data, round_count, samples);
    dbg_stream_print_vm8_line(cycle, slot);
    dbg_send_count += samples;
    dbg_stream_poll_rx();
}

int dbg_stream_active(void)
{
    return dbg_enabled;
}

int dbg_stream_status_requested(void)
{
    int requested = dbg_status_request;
    dbg_status_request = 0;
    return requested;
}

int dbg_stream_frame_requested(void)
{
    int requested = dbg_frame_request;
    dbg_frame_request = 0;
    return requested;
}

int dbg_stream_cycle_requested(void)
{
    int requested = dbg_cycle_request;
    dbg_cycle_request = 0;
    return requested;
}

int dbg_stream_extract_requested(void)
{
    int requested = dbg_extract_request;
    dbg_extract_request = 0;
    return requested;
}

int dbg_stream_extract_lane(void)
{
    return dbg_extract_lane_request;
}

int dbg_stream_extract_raw_requested(void)
{
    int requested = dbg_extract_raw_request;
    dbg_extract_raw_request = 0;
    return requested;
}

int dbg_stream_extract_raw_lane(void)
{
    return dbg_extract_raw_lane_request;
}

int dbg_stream_take_sdo_order_request(void)
{
    int requested = dbg_sdo_order_request;
    dbg_sdo_order_request = -1;
    return requested;
}

int dbg_stream_take_dac_auto_request(void)
{
    int requested = dbg_dac_auto_request;
    dbg_dac_auto_request = -1;
    return requested;
}
