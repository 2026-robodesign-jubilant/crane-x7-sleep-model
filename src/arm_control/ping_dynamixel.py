#!/usr/bin/env python3
"""アームのモーターが返事をするかだけを調べる（DYNAMIXEL SDK を使わない）。

Protocol 2.0 の ping（機種番号を尋ねるだけ）を ID 2〜9 に送る。トルク・位置・設定には一切書き込まない。
実機の launch を止めてから使う（ポートを同時に開けないため）。

    python3 src/arm_control/ping_dynamixel.py /dev/ttyUSB0
"""

import sys
import time

import serial


def crc16(data):
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def ping_packet(servo_id):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, servo_id, 0x03, 0x00, 0x01])
    crc = crc16(body)
    return body + bytes([crc & 0xFF, crc >> 8])


def ping(port, servo_id):
    port.reset_input_buffer()
    port.write(ping_packet(servo_id))
    port.flush()
    deadline = time.monotonic() + 0.1
    reply = b''
    while time.monotonic() < deadline and len(reply) < 14:
        reply += port.read(14 - len(reply))
    start = reply.find(b'\xff\xff\xfd\x00')
    if start < 0 or len(reply) - start < 14:
        return None
    reply = reply[start:start + 14]
    if reply[4] != servo_id or reply[7] != 0x55:
        return None
    if crc16(reply[:12]) != reply[12] | reply[13] << 8:
        return None
    return reply[9] | reply[10] << 8, reply[8]      # 機種番号、エラー


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
    for baud in (3000000, 1000000, 57600):
        with serial.Serial(name, baud, timeout=0.02, exclusive=True) as port:
            time.sleep(0.05)
            found = {i: ping(port, i) for i in range(2, 10)}
        answered = {i: r for i, r in found.items() if r}
        print(f'{baud} bps: 返事 {len(answered)}/8 台',
              ' '.join(f'ID{i}=機種{r[0]}' + (f'(エラー0x{r[1]:02x})' if r[1] else '')
                       for i, r in answered.items()) or '（なし）')
        if answered:
            break


if __name__ == '__main__':
    main()
