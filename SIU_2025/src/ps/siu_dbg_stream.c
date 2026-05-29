#include "siu_dbg_stream.h"
#include "xil_io.h"
#include "xil_printf.h"
#include "xparameters.h"

/* UART0 base for direct TX */
#define UART0_BASE    XPAR_XUARTPS_0_BASEADDR
#define UART_SR_OFF   0x2C    /* Channel Status Register */
#define UART_FIFO_OFF 0x30    /* TX/RX FIFO */
#define UART_SR_TXFULL  0x10  /* TX FIFO full flag */

static int    dbg_enabled;
static int    dbg_channel;     /* 0-7 */
static int    dbg_decimate;    /* output every N rounds */

/* Simple command parser */
#define CMD_BUF_LEN  32
static char   cmd_buf[CMD_BUF_LEN];
static int    cmd_pos;

static void uart0_putbyte(uint8_t b)
{
    while (Xil_In32(UART0_BASE + UART_SR_OFF) & UART_SR_TXFULL)
        ;
    Xil_Out32(UART0_BASE + UART_FIFO_OFF, b);
}

void dbg_stream_init(void)
{
    dbg_enabled  = 0;
    dbg_channel  = 0;
    dbg_decimate = 8;
    cmd_pos      = 0;
}

static void process_cmd(void)
{
    cmd_buf[cmd_pos] = '\0';

    /* Minimum: "DBG ON 0" = 8 chars */
    if (cmd_pos >= 8 &&
        cmd_buf[0] == 'D' && cmd_buf[1] == 'B' && cmd_buf[2] == 'G' && cmd_buf[3] == ' ') {

        if (cmd_buf[4] == 'O' && cmd_buf[5] == 'N' && cmd_buf[6] == ' ') {
            /* DBG ON <ch> [decimate] */
            int ch = cmd_buf[7] - '0';
            if (ch >= 0 && ch <= 7) {
                dbg_channel = ch;
                dbg_decimate = 8;  /* default */
                /* Parse optional decimate after space */
                if (cmd_pos > 9 && cmd_buf[8] == ' ') {
                    int n = 0, i;
                    for (i = 9; i < cmd_pos && cmd_buf[i] >= '0' && cmd_buf[i] <= '9'; i++)
                        n = n * 10 + (cmd_buf[i] - '0');
                    if (n > 0) dbg_decimate = n;
                }
                dbg_enabled = 1;
                xil_printf("[DBG] ON ch=%d dec=%d\r\n", dbg_channel, dbg_decimate);
            }
        } else if (cmd_pos >= 7 && cmd_buf[4] == 'O' && cmd_buf[5] == 'F' && cmd_buf[6] == 'F') {
            dbg_enabled = 0;
            xil_printf("[DBG] OFF\r\n");
        } else if (cmd_pos >= 10 &&
                   cmd_buf[4] == 'S' && cmd_buf[5] == 'T' && cmd_buf[6] == 'A') {
            xil_printf("[DBG] en=%d ch=%d dec=%d\r\n",
                       dbg_enabled, dbg_channel, dbg_decimate);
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

void dbg_stream_feed(const volatile uint32_t *data, uint16_t round_idx)
{
    if (!dbg_enabled) return;
    if ((round_idx % dbg_decimate) != 0) return;

    uint32_t val = data[dbg_channel] & 0x00FFFFFF;
    uart0_putbyte(0xAA);
    uart0_putbyte((uint8_t)(val >> 16));
    uart0_putbyte((uint8_t)(val >> 8));
    uart0_putbyte((uint8_t)(val));
}

int dbg_stream_active(void)
{
    return dbg_enabled;
}
