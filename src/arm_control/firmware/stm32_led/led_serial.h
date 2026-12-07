/*
 * PCの led_serial_node.py から届く1行（PWMのデューティ 0〜1000 + '\n'）を読み、
 * LEDに出すデューティを返す。HALに依存しないので、どのSTM32でもPCのgccでも使える。
 *
 * - 0〜1000の整数1つと改行だけの行を受け付ける（'\r' は無視）。それ以外の行は捨てる。
 * - 最後に正しい行が届いてから LED_SERIAL_TIMEOUT_MS 届かなければ、
 *   LED_SERIAL_FADE_MS かけて0まで直線で下げる。届き直したらその値にすぐ戻る。
 * - 起動してから一度も届いていなければ0（消灯）。
 *
 * 使い方：受信した1バイトごとに led_serial_feed()、PWMを更新するたびに led_serial_duty()。
 * 時刻はミリ秒（HAL_GetTick() の値をそのまま渡せる。約49日で一周しても差の計算は正しい）。
 */
#ifndef LED_SERIAL_H
#define LED_SERIAL_H

#include <stdint.h>

#define LED_SERIAL_DUTY_MAX 1000u
#define LED_SERIAL_TIMEOUT_MS 1000u
#define LED_SERIAL_FADE_MS 2000u

typedef struct {
    /* 読みかけの行 */
    uint32_t value;
    uint8_t digits;
    uint8_t invalid;
    /* 最後に届いた正しい値 */
    uint16_t target;
    uint8_t has_data;
    uint32_t last_ms;
} LedSerial;

void led_serial_init(LedSerial *led);
/* 1バイト読む。正しい1行がそろったら1を返す（確認用）。 */
int led_serial_feed(LedSerial *led, uint8_t byte, uint32_t now_ms);
/* 今LEDに出すデューティ（0〜LED_SERIAL_DUTY_MAX）。 */
uint16_t led_serial_duty(const LedSerial *led, uint32_t now_ms);

#endif
