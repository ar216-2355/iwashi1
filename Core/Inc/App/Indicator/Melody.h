#ifndef APP_INDICATOR_MELODY_H
#define APP_INDICATOR_MELODY_H

#include <stdint.h>

/** 音を出す関数(freq_hz=0で無音) */
typedef void (*MelodyToneOutput_t)(uint32_t freq_hz);

/**
  * @brief  音の出力先を変える(デフォルトはBuzzer_SetTone)。NULLでブザーに戻す。
  *         例: モータで鳴らす場合はBldcMotor_SetTone()を呼ぶ関数を渡す
  */
void Melody_SetToneOutput(MelodyToneOutput_t output);

/**
  * @brief  メロディーを先頭から再生し始める。終わったら自動で最初から繰り返す。
  * @note   ブザーで鳴らす場合はBuzzer_Init()の後に呼ぶこと。
  */
void Melody_Start(void);

/**
  * @brief  再生を止めて無音にする
  */
void Melody_Stop(void);

/**
  * @brief  曲の盛り上がり(0〜100)。音量の演出に使う(山の魔王: 加速するほど大きくなる)
  */
uint8_t Melody_GetIntensity(void);

/**
  * @brief  メロディーの進行を管理する(非ブロッキング)。mainループから毎回呼ぶこと。
  */
void Melody_Update(void);

#endif /* APP_INDICATOR_MELODY_H */
