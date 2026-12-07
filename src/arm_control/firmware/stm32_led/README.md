# STM32 で LED を光らせる（シリアルで明るさを受け取る）

PC の `led_serial_node.py` から届くデューティ（0〜1000）を PWM にして、単色 LED を光らせます。
光り方（減光・まばたき・呼吸）の計算は PC の `led_node.py` で行い、マイコンは値を PWM にするだけです。

```text
led_node.py ─/led_brightness（0〜1）→ led_serial_node.py ─USBシリアル「530\n」→ STM32 ─PWM→ LED
                                       （明るさ^2.2 × 1000）                    （1秒届かなければ2秒で消灯）
```

2026-12-07 時点で**ボードは未定**、開発環境は Keil（µVision）。以下は STM32CubeMX で HAL のプロジェクトを作る前提です。
このフォルダのコードは PC の gcc でだけ確かめています。STM32 への書き込み・実際の LED での確認はまだです。

## ファイル

| ファイル | 内容 |
|---|---|
| `led_serial.h` / `led_serial.c` | 1行の読み取りと、届かないときの消灯。HAL に依存しないので、ボードが決まっても変えずに使える |
| `test_led_serial.c` | PC で上の2つを確かめるテスト |

PC で確かめる（`OK` が成功）:

```bash
cd src/arm_control/firmware/stm32_led && gcc -std=c99 -Wall -Wextra -o /tmp/test_led_serial test_led_serial.c led_serial.c && /tmp/test_led_serial
```

## 送られてくる形式

- 1行に整数1つ（0〜1000）と改行。例：`530\n`。`\r` は無視するので、シリアル端末で手打ちして試せる。
- 115200 bps、8ビット・パリティなし・ストップ1（8N1）。
- PC は1秒に約50行送る。範囲外・数字以外の行は捨て、「届いた」に数えない。
- 最後の正しい行から1秒届かなければ、2秒かけて0まで下げる。起動後まだ届いていないときは消灯。

## CubeMX の設定（ボードが決まったら）

1. **Project Manager → Toolchain / IDE を `MDK-ARM`** にしてコードを生成すると、Keil のプロジェクトができる。
2. **USART**：PC とつながっている USART を Asynchronous、115200 bps、8N1 にし、**NVIC で割り込みを有効**にする。
   Nucleo ボードなら基板の ST-LINK 経由で USB シリアルになる（多くの Nucleo-64 は USART2・PA2/PA3）。PC からは `/dev/ttyACM0` などに見える。
3. **タイマーの PWM**：LED をつなぐピンのタイマーのチャンネルを `PWM Generation CHx` にする。
   約1 kHz にするなら、タイマーのクロックが 84 MHz のとき Prescaler = 83（→1 MHz）、**Counter Period（ARR）= 999**。
   比較値（CCR）にデューティ0〜1000をそのまま入れる（1000 は ARR より大きいので常に点灯）。
   - F4・L4 系の Nucleo-64（F401RE・F446RE・L476RG など）は、基板の緑の LED（LD2）が **PA5 = TIM2_CH1** なので、配線なしで試せる。
     F103RB など PA5 がタイマーにつながっていないボードもあるので、ボードが決まったらデータシートで確認する。
4. 外付けの LED は、PWM のピン → 抵抗（330 Ω〜1 kΩ）→ LED → GND。明るいライトでピンの電流（数 mA〜十数 mA）を超えるときは MOSFET を挟む。

## main.c に書き足すところ

`led_serial.c` を `Core/Src`、`led_serial.h` を `Core/Inc` に置き、Keil のプロジェクトに `led_serial.c` を追加する。
CubeMX で再生成しても消えないよう、`USER CODE BEGIN` 〜 `END` の中に書く。
下は USART2・TIM2 のチャンネル1の例（ボードに合わせて `huart2`・`htim2`・`TIM_CHANNEL_1` を変える）。

```c
/* USER CODE BEGIN Includes */
#include "led_serial.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
static LedSerial led;
static uint8_t rx_byte;
/* USER CODE END PV */

  /* USER CODE BEGIN 2 */
  led_serial_init(&led);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_UART_Receive_IT(&huart2, &rx_byte, 1);   /* 1バイト届くたびに下のコールバックが呼ばれる */
  /* USER CODE END 2 */

    /* USER CODE BEGIN 3 */   /* while (1) の中 */
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, led_serial_duty(&led, HAL_GetTick()));
    HAL_Delay(5);
    /* USER CODE END 3 */

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2) {
    led_serial_feed(&led, rx_byte, HAL_GetTick());
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1); /* 次の1バイトを待つ */
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2) {
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1); /* 取りこぼし（オーバーラン）などのあとも受信を続ける */
  }
}
/* USER CODE END 4 */
```

受信は割り込み（1バイトごと）、PWM の更新は `while (1)` の中（5 ms ごと）で行う。
割り込みが値を書き換えている途中で読むと1回分ずれることがあるが、次の5 ms で直るので扱っていない。

## PC 側

```bash
python3 src/arm_control/led_serial_node.py --ros-args -p port:=/dev/ttyACM0
```

launch では `led_port:=/dev/ttyACM0` を付けると一緒に起動する（`manual_activity`・`led_demo`・`hardware_activity`）。
CRANE-X7 の U2D2（FTDI `0403:6014`）は、指定しても開かない。
暗い光り方の見え方は `gamma`（既定2.2）で変えられ、実行中に `ros2 param set /led_serial_node gamma 1.8` のように調整できる。
