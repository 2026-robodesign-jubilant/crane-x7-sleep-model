/* led_serial.c をPCで確かめる。
 *   gcc -std=c99 -Wall -Wextra -o /tmp/test_led_serial test_led_serial.c led_serial.c && /tmp/test_led_serial
 * 成功すると OK と出る。 */
#include <stdio.h>
#include <stdlib.h>
#include "led_serial.h"

static int failures = 0;

#define CHECK_EQ(actual, expected)                                                   \
    do {                                                                             \
        long a_ = (long)(actual), e_ = (long)(expected);                             \
        if (a_ != e_) {                                                              \
            printf("%s:%d: %s = %ld, expected %ld\n", __FILE__, __LINE__, #actual, a_, e_); \
            failures++;                                                              \
        }                                                                            \
    } while (0)

static int feed_text(LedSerial *led, const char *text, uint32_t now_ms)
{
    int lines = 0;
    for (; *text; text++) {
        lines += led_serial_feed(led, (uint8_t)*text, now_ms);
    }
    return lines;
}

static void test_starts_off(void)
{
    LedSerial led;
    led_serial_init(&led);
    CHECK_EQ(led_serial_duty(&led, 0), 0);
    CHECK_EQ(led_serial_duty(&led, 5000), 0);
}

static void test_accepts_lines(void)
{
    LedSerial led;
    led_serial_init(&led);
    CHECK_EQ(feed_text(&led, "1000\n", 10), 1);
    CHECK_EQ(led_serial_duty(&led, 10), 1000);
    CHECK_EQ(feed_text(&led, "53\r\n", 20), 1); /* 手で打つ端末の CR LF も読める */
    CHECK_EQ(led_serial_duty(&led, 20), 53);
    CHECK_EQ(feed_text(&led, "0\n", 30), 1);
    CHECK_EQ(led_serial_duty(&led, 30), 0);
}

static void test_rejects_bad_lines(void)
{
    LedSerial led;
    led_serial_init(&led);
    feed_text(&led, "400\n", 0);
    CHECK_EQ(feed_text(&led, "1001\n", 10), 0);  /* 範囲外 */
    CHECK_EQ(feed_text(&led, "12345\n", 20), 0); /* 5桁 */
    CHECK_EQ(feed_text(&led, "-5\n", 30), 0);
    CHECK_EQ(feed_text(&led, "0.5\n", 40), 0);
    CHECK_EQ(feed_text(&led, "\n", 50), 0);      /* 空の行 */
    CHECK_EQ(feed_text(&led, "4x0\n", 60), 0);
    CHECK_EQ(led_serial_duty(&led, 60), 400);    /* 前の値のまま */
    /* 捨てた行のあとも、次の正しい行は読める */
    CHECK_EQ(feed_text(&led, "abc\n700\n", 70), 1);
    CHECK_EQ(led_serial_duty(&led, 70), 700);
}

static void test_bad_lines_do_not_keep_led_alive(void)
{
    LedSerial led;
    led_serial_init(&led);
    feed_text(&led, "800\n", 0);
    feed_text(&led, "garbage\n", 900); /* 正しくない行は「届いた」に数えない */
    CHECK_EQ(led_serial_duty(&led, 2000), 400);
}

static void test_fades_out_when_silent(void)
{
    LedSerial led;
    led_serial_init(&led);
    feed_text(&led, "800\n", 0);
    CHECK_EQ(led_serial_duty(&led, 1000), 800); /* 1秒までは保つ */
    CHECK_EQ(led_serial_duty(&led, 1500), 600); /* そこから2秒で直線に0へ */
    CHECK_EQ(led_serial_duty(&led, 2000), 400);
    CHECK_EQ(led_serial_duty(&led, 2999), 0);
    CHECK_EQ(led_serial_duty(&led, 3000), 0);
    CHECK_EQ(led_serial_duty(&led, 60000), 0);
    feed_text(&led, "300\n", 60010); /* 届き直したらすぐ戻る */
    CHECK_EQ(led_serial_duty(&led, 60010), 300);
}

static void test_tick_wraparound(void)
{
    LedSerial led;
    uint32_t start = 0xFFFFFF00u; /* HAL_GetTick() が一周する直前 */
    led_serial_init(&led);
    feed_text(&led, "1000\n", start);
    CHECK_EQ(led_serial_duty(&led, start + 500u), 1000);  /* 一周して小さな値になっても */
    CHECK_EQ(led_serial_duty(&led, start + 2000u), 500);
}

int main(void)
{
    test_starts_off();
    test_accepts_lines();
    test_rejects_bad_lines();
    test_bad_lines_do_not_keep_led_alive();
    test_fades_out_when_silent();
    test_tick_wraparound();
    if (failures) {
        printf("FAILED (%d)\n", failures);
        return EXIT_FAILURE;
    }
    printf("OK\n");
    return EXIT_SUCCESS;
}
