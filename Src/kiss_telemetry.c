#include "kiss_telemetry.h"
#include "eeprom.h"
#include "serial_telemetry.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>

extern uint8_t get_crc8(uint8_t* Buf, uint8_t BufLen);

uint8_t aTxBuffer[49] __attribute__((aligned(4)));
uint8_t nbDataToTransmit = sizeof(aTxBuffer);

void makeTelemPackage(int8_t temp, uint16_t voltage, uint16_t current, uint16_t consumption, uint16_t e_rpm)
{
    kiss_telem_pkt_t* telem_pkt = (kiss_telem_pkt_t*)aTxBuffer;

    telem_pkt->temperature = temp; // temperature in Celcius

    // voltage in centivolts
    telem_pkt->voltage_h = (voltage >> 8) & 0xFF;
    telem_pkt->voltage_l = voltage & 0xFF;

    // current in centiamps
    telem_pkt->current_h = (current >> 8) & 0xFF;
    telem_pkt->current_l = current & 0xFF;

    // accumulated current consumption in mAH
    telem_pkt->consumption_h = (consumption >> 8) & 0xFF;
    telem_pkt->consumption_l = consumption & 0xFF;

    // eRPM * 100, so 1 in the packet means 100 eRPM
    telem_pkt->erpm_h = (e_rpm >> 8) & 0xFF;
    telem_pkt->erpm_l = e_rpm & 0xFF;

    telem_pkt->crc = get_crc8((uint8_t*)telem_pkt, sizeof(kiss_telem_pkt_t) - 1);
}

void makeInfoPacket()
{
    for(int i = 0; i < 48; i++) {
        aTxBuffer[i] = eepromBuffer.buffer[i];
    }
    aTxBuffer[48] = get_crc8(aTxBuffer, 48);
}

/*
  Lightweight printf-style formatter used by send_log_message().
  Kept small on purpose: pulling in library vsnprintf() would cost several
  KB of flash on the smallest targets.
*/

static const char log_digits_lower[] = "0123456789abcdef";
static const char log_digits_upper[] = "0123456789ABCDEF";

/* format a number into out, returns length written (max 11 for 32-bit) */
static uint8_t log_format_num(char *out, uint32_t val, uint8_t radix,
                              const char *digits, bool neg)
{
    char tmp[10];
    uint8_t nd = 0;
    do {
        tmp[nd++] = digits[val % radix];
        val /= radix;
    } while (val != 0);
    uint8_t len = 0;
    if (neg) {
        out[len++] = '-';
    }
    while (nd > 0) {
        out[len++] = tmp[--nd];
    }
    return len;
}

static void log_put_pad(char *buf, uint8_t *len, uint8_t max, char c, uint8_t n)
{
    for (uint8_t i = 0; i < n && *len < max; i++) {
        buf[(*len)++] = c;
    }
}

/*
  Format a log message into aTxBuffer and send it over the telemetry UART.
  Supports %c %s %d %u %x %X %% with optional '-'/'0' flags, width and
  'l'/'h'/'z'/'j'/'t' integer length modifiers.
  The message is bounded by the 49 byte telemetry buffer (48 chars + '\n').

  Do not call this while a telemetry DMA transfer is in flight (the shared
  aTxBuffer and UART are reused). The main control loop only sends telemetry
  when send_telemetry is set, so calling this from the main loop context is
  safe.
*/
void send_log_message(const char *fmt, ...)
{
    char *buf = (char *)aTxBuffer;
    const uint8_t maxlen = sizeof(aTxBuffer) - 1; /* leave room for '\n' */
    uint8_t len = 0;
    va_list ap;
    va_start(ap, fmt);

    for (const char *p = fmt; *p && len < maxlen; p++) {
        if (*p != '%') {
            buf[len++] = *p;
            continue;
        }
        p++; /* skip '%' */
        /* skip integer length modifiers */
        while (*p == 'l' || *p == 'h' || *p == 'z' || *p == 'j' || *p == 't') {
            p++;
        }
        bool left = false;
        bool zero = false;
        uint8_t width = 0;
        if (*p == '-') {
            left = true;
            p++;
        }
        if (*p == '0') {
            zero = true;
            p++;
        }
        while (*p >= '0' && *p <= '9') {
            width = width * 10 + (uint8_t)(*p - '0');
            p++;
        }
        char num[11];
        uint8_t nlen = 0;
        char padc = zero ? '0' : ' ';
        switch (*p) {
        case 'c':
            buf[len++] = (char)va_arg(ap, int);
            break;
        case 's': {
            const char *s = va_arg(ap, const char *);
            if (s == NULL) {
                s = "(null)";
            }
            while (*s && len < maxlen) {
                buf[len++] = *s++;
            }
            break;
        }
        case 'd': {
            int32_t v = va_arg(ap, int32_t);
            bool neg = (v < 0);
            /* avoid undefined behaviour negating INT32_MIN */
            uint32_t uv = neg ? (uint32_t)(-(v + 1)) + 1 : (uint32_t)v;
            nlen = log_format_num(num, uv, 10, log_digits_lower, neg);
            break;
        }
        case 'u':
            nlen = log_format_num(num, (uint32_t)va_arg(ap, uint32_t), 10,
                                  log_digits_lower, false);
            break;
        case 'x':
            nlen = log_format_num(num, (uint32_t)va_arg(ap, uint32_t), 16,
                                  log_digits_lower, false);
            break;
        case 'X':
            nlen = log_format_num(num, (uint32_t)va_arg(ap, uint32_t), 16,
                                  log_digits_upper, false);
            break;
        case '%':
            buf[len++] = '%';
            break;
        default:
            /* unknown conversion: emit '%' and the character */
            if (len < maxlen) {
                buf[len++] = '%';
            }
            if (*p && len < maxlen) {
                buf[len++] = *p;
            }
            break;
        }
        if (nlen > 0) {
            if (!left && nlen < width) {
                log_put_pad(buf, &len, maxlen, padc, (uint8_t)(width - nlen));
            }
            for (uint8_t i = 0; i < nlen; i++) {
                if (len < maxlen) {
                    buf[len++] = num[i];
                }
            }
            if (left && nlen < width) {
                log_put_pad(buf, &len, maxlen, ' ', (uint8_t)(width - nlen));
            }
        }
    }
    va_end(ap);

    buf[len] = '\n';
    send_telem_DMA((uint8_t)(len + 1));
}
