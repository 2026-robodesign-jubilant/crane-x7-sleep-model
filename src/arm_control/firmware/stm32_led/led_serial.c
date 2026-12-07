#include "led_serial.h"

static void reset_line(LedSerial *led)
{
    led->value = 0;
    led->digits = 0;
    led->invalid = 0;
}

void led_serial_init(LedSerial *led)
{
    reset_line(led);
    led->target = 0;
    led->has_data = 0;
    led->last_ms = 0;
}

int led_serial_feed(LedSerial *led, uint8_t byte, uint32_t now_ms)
{
    if (byte == '\r') {
        return 0;
    }
    if (byte == '\n') {
        int ok = !led->invalid && led->digits > 0 && led->value <= LED_SERIAL_DUTY_MAX;
        if (ok) {
            led->target = (uint16_t)led->value;
            led->last_ms = now_ms;
            led->has_data = 1;
        }
        reset_line(led);
        return ok;
    }
    if (byte >= '0' && byte <= '9' && led->digits < 4) {
        led->value = led->value * 10u + (uint32_t)(byte - '0');
        led->digits++;
    } else {
        /* 数字以外・5桁以上の行は、次の改行まで読み捨てる */
        led->invalid = 1;
    }
    return 0;
}

uint16_t led_serial_duty(const LedSerial *led, uint32_t now_ms)
{
    uint32_t silent, faded;
    if (!led->has_data) {
        return 0;
    }
    silent = now_ms - led->last_ms; /* unsigned の引き算なので HAL_GetTick() が一周しても正しい */
    if (silent <= LED_SERIAL_TIMEOUT_MS) {
        return led->target;
    }
    faded = silent - LED_SERIAL_TIMEOUT_MS;
    if (faded >= LED_SERIAL_FADE_MS) {
        return 0;
    }
    return (uint16_t)((uint32_t)led->target * (LED_SERIAL_FADE_MS - faded) / LED_SERIAL_FADE_MS);
}
