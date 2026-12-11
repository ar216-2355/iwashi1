#ifndef APP_INDICATOR_BOARDID_H
#define APP_INDICATOR_BOARDID_H

#include <stdint.h>

/*
 * 基板番号(1〜16)。基板上の抵抗ラダー(自作DAC)の電圧をPA6で読んで決める。
 *
 *   3V3 ─ R31 10k ─┬─ PA6(C37 0.1µFでGNDへ)
 *                  ├─ R30 10k ─ JP5 ─ GND   bit0(最下位)
 *                  ├─ R29 20k ─ JP4 ─ GND   bit1
 *                  ├─ R28 39k ─ JP3 ─ GND   bit2
 *                  └─ R27 82k ─ JP2 ─ GND   bit3
 *
 *   基板番号 = (JP2 JP3 JP4 JP5 を盛ったところを1とした4bitの数) + 1
 *   例: 盛らない → 1、JP5だけ → 2、JP4だけ → 3、全部 → 16
 *
 * 黄LEDが基板番号の回数だけ点滅し、少し消えて繰り返す。読めない電圧なら速く点滅し続ける。
 */

/* 1: 黄LEDの点滅回数を今読んでいる電圧で決める(ジャンパを付け外しするとすぐ変わる)
 * 0: 起動時に決めた番号を表示し続ける */
#define BOARDID_LED_LIVE 1

/** @brief  起動時の番号を決める(CurrentSensor_Init()の後、CanBus_Init()の前に呼ぶ。約50ms) */
void BoardId_Init(void);

/** @brief  起動時に読んだ基板番号(1〜16)。読めなかったら0 */
uint8_t BoardId_GetBoot(void);

/** @brief  今の電圧から求めた基板番号(1〜16)。読めなければ0 */
uint8_t BoardId_ReadNow(void);

/** @brief  黄LEDの点滅を進める。mainループから毎回呼ぶ */
void BoardId_UpdateLed(void);

#endif /* APP_INDICATOR_BOARDID_H */
