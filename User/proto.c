#include "proto.h"
#include "serial.h"
#include "bldc.h"

#define RX_FRAME_MAX 24

typedef enum {
    PS_WAIT_AA = 0,
    PS_WAIT_55,
    PS_LEN,
    PS_BODY
} parse_state_t;

static parse_state_t g_state = PS_WAIT_AA;
static uint8_t g_len = 0;          /* CMD + DATA 字节数 */
static uint8_t g_idx = 0;
static uint8_t g_buf[RX_FRAME_MAX];

static uint8_t crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00;
    uint8_t i;

    while (len--) {
        crc ^= *data++;
        for (i = 0; i < 8; i++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static void send_frame(uint8_t cmd, const uint8_t *data, uint8_t n)
{
    uint8_t frame[RX_FRAME_MAX];
    uint8_t i;

    if ((uint8_t)(n + 1) > (RX_FRAME_MAX - 5)) return;

    frame[0] = 0xAA;
    frame[1] = 0x55;
    frame[2] = (uint8_t)(n + 1);
    frame[3] = cmd;
    for (i = 0; i < n; i++) frame[4 + i] = data[i];
    frame[4 + n] = crc8(&frame[2], (uint8_t)(n + 2));

    serial_write(frame, (uint16_t)(5 + n));
}

static void handle_cmd(uint8_t cmd, const uint8_t *data, uint8_t n)
{
    switch (cmd) {
    case CMD_START:
        bldc_clear_fault();
        bldc_start();
        break;

    case CMD_STOP:
        bldc_stop();
        break;

    case CMD_SET_DUTY:
        if (n >= 2) {
            uint16_t duty = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
            if (bldc_fault()) bldc_clear_fault();
            bldc_start();
            bldc_set_duty(duty);
        }
        break;

    case CMD_SET_RPM:
        if (n >= 2) {
            int16_t rpm = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
            if (bldc_fault()) bldc_clear_fault();
            bldc_start();
            bldc_set_speed(rpm);
        }
        break;

    case CMD_SET_DIR:
        if (n >= 1) bldc_set_dir(data[0]);
        break;

    case CMD_CLEAR_FAULT:
        bldc_clear_fault();
        break;

    default:
        break;
    }
}

void proto_poll(void)
{
    uint8_t b;

    while (serial_read_byte(&b)) {
        switch (g_state) {
        case PS_WAIT_AA:
            if (b == 0xAA) g_state = PS_WAIT_55;
            break;

        case PS_WAIT_55:
            if (b == 0x55)      g_state = PS_LEN;
            else if (b != 0xAA) g_state = PS_WAIT_AA;
            break;

        case PS_LEN:
            if (b >= 1 && b <= (RX_FRAME_MAX - 2)) {
                g_len = b;
                g_idx = 0;
                g_state = PS_BODY;
            } else {
                g_state = PS_WAIT_AA;
            }
            break;

        case PS_BODY:
            g_buf[g_idx++] = b;
            if (g_idx >= (uint8_t)(g_len + 1)) {   /* 含 CRC */
                uint8_t crc;
                uint8_t tmp[RX_FRAME_MAX];
                uint8_t i;

                tmp[0] = g_len;
                for (i = 0; i < g_len; i++) tmp[1 + i] = g_buf[i];
                crc = crc8(tmp, (uint8_t)(g_len + 1));

                if (crc == g_buf[g_len]) {
                    handle_cmd(g_buf[0], &g_buf[1], (uint8_t)(g_len - 1));
                }
                g_state = PS_WAIT_AA;
            }
            break;

        default:
            g_state = PS_WAIT_AA;
            break;
        }
    }
}

void proto_send_telemetry(uint16_t vbus_mv, uint16_t curr_ma, int16_t rpm,
                          uint16_t duty, uint8_t hall, uint8_t fault)
{
    uint8_t d[10];

    d[0] = (uint8_t)(vbus_mv & 0xFF);
    d[1] = (uint8_t)(vbus_mv >> 8);
    d[2] = (uint8_t)(curr_ma & 0xFF);
    d[3] = (uint8_t)(curr_ma >> 8);
    d[4] = (uint8_t)((uint16_t)rpm & 0xFF);
    d[5] = (uint8_t)((uint16_t)rpm >> 8);
    d[6] = (uint8_t)(duty & 0xFF);
    d[7] = (uint8_t)(duty >> 8);
    d[8] = hall;
    d[9] = fault;

    send_frame(CMD_TELEMETRY, d, 10);
}

void proto_send_text(const char *s)
{
    serial_write_str(s);
}
