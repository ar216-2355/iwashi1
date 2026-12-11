#include "App/Indicator/Melody.h"
#include "App/Indicator/Buzzer.h"
#include "main.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * 曲の選択
 *   MELODY_SONG_MOUNTAIN_KING: グリーグ「山の魔王の宮殿にて」(ペール・ギュント、1875年)。
 *       同じフレーズを繰り返すたびにテンポを上げ、途中で1オクターブ上がり、音量も上げていく。
 *       最高速に達したらフィナーレの連打で締め、間を置いて最初から
 *   MELODY_SONG_ODE_TO_JOY: ベートーヴェン「歓喜の歌」主題(一定テンポでループ)
 */
#define MELODY_SONG_MOUNTAIN_KING 1
#define MELODY_SONG_ODE_TO_JOY    2
#define MELODY_SONG               MELODY_SONG_MOUNTAIN_KING

/* 音名 -> 周波数[Hz](A4=440Hz基準の平均律) */
#define REST 0u
#define B3   247u
#define C4   262u
#define CS4  277u
#define D4   294u
#define E4   330u
#define F4   349u
#define FS4  370u
#define G4   392u
#define GS4  415u
#define A4   440u
#define B4   494u
#define C5   523u
#define CS5  554u
#define D5   587u
#define E5   659u
#define F5   698u
#define FS5  740u
#define G5   784u
#define B5   988u

/* 音符の終わりの無音[ms]の上限。同じ高さの音が続いても区切って聞こえるようにする。
 * 速いテンポでは音符の長さの1/5にする */
#define NOTE_GAP_MAX_MS 40u

typedef struct
{
  uint16_t freq_hz; /* 0は休符 */
  uint8_t  units;   /* 長さ(8分音符=1) */
} Note_t;

#if MELODY_SONG == MELODY_SONG_MOUNTAIN_KING
/* ロ短調の主題(4小節)と、それを5度上げた形(4小節)。8分音符=1 */
static const Note_t s_song[] =
{
  /* 主題 */
  { B3, 1 },  { CS4, 1 }, { D4, 1 },  { E4, 1 },  { FS4, 1 }, { D4, 1 },  { FS4, 2 },
  { F4, 1 },  { CS4, 1 }, { F4, 2 },  { E4, 1 },  { C4, 1 },  { E4, 2 },
  { B3, 1 },  { CS4, 1 }, { D4, 1 },  { E4, 1 },  { FS4, 1 }, { D4, 1 },  { FS4, 1 }, { B4, 1 },
  { A4, 1 },  { FS4, 1 }, { D4, 1 },  { FS4, 1 }, { A4, 4 },
  /* 5度上 */
  { FS4, 1 }, { GS4, 1 }, { A4, 1 },  { B4, 1 },  { CS5, 1 }, { A4, 1 },  { CS5, 2 },
  { C5, 1 },  { GS4, 1 }, { C5, 2 },  { B4, 1 },  { G4, 1 },  { B4, 2 },
  { FS4, 1 }, { GS4, 1 }, { A4, 1 },  { B4, 1 },  { CS5, 1 }, { A4, 1 },  { CS5, 1 }, { FS5, 1 },
  { E5, 1 },  { CS5, 1 }, { A4, 1 },  { CS5, 1 }, { E5, 4 },
};

/* フィナーレ: 主音への駆け下りと連打、最後に高いBを伸ばす */
static const Note_t s_finale[] =
{
  { B4, 1 }, { FS4, 1 }, { D4, 1 }, { B3, 1 },
  { B3, 2 }, { REST, 2 }, { B3, 2 }, { REST, 2 },
  { B4, 1 }, { FS4, 1 }, { D4, 1 }, { B3, 1 },
  { B5, 8 },
};

#define PASS_START_UNIT_MS  200u  /* 1周目の8分音符の長さ(♩=150) */
#define PASS_SPEEDUP_PCT    82u   /* 1周ごとに長さをこの割合にする(=約22%速くなる) */
#define PASS_FASTEST_UNIT_MS 55u  /* 最高速(♩≒545) */
#define PASS_OCTAVE_UNIT_MS 90u   /* これより速くなったら1オクターブ上げる */
#define PASS_EXTRA_AT_FASTEST 1u  /* 最高速に達してから何周弾くか */
#define FINALE_UNIT_MS      80u
#define FINALE_REST_MS      2500u /* フィナーレの後、最初に戻るまでの間 */
#else
/* ベートーヴェン「歓喜の歌」主題(8小節)。8分音符=1 */
static const Note_t s_song[] =
{
  { E5, 2 }, { E5, 2 }, { F5, 2 }, { G5, 2 }, { G5, 2 }, { F5, 2 }, { E5, 2 }, { D5, 2 },
  { C5, 2 }, { C5, 2 }, { D5, 2 }, { E5, 2 }, { E5, 3 }, { D5, 1 }, { D5, 4 },
  { E5, 2 }, { E5, 2 }, { F5, 2 }, { G5, 2 }, { G5, 2 }, { F5, 2 }, { E5, 2 }, { D5, 2 },
  { C5, 2 }, { C5, 2 }, { D5, 2 }, { E5, 2 }, { D5, 3 }, { C5, 1 }, { C5, 4 },
  { REST, 4 }, /* ループする前の間 */
};
#define SONG_UNIT_MS 200u /* 8分音符=200ms(♩=150) */
#endif

#define SONG_COUNT   (sizeof(s_song) / sizeof(s_song[0]))

/* 音の出力先(デフォルトはブザー)。Melody_SetToneOutput()で差し替えられる */
static void BuzzerOutput(uint32_t freq_hz)
{
  Buzzer_SetTone(freq_hz);
}
static MelodyToneOutput_t s_output = BuzzerOutput;

static bool     s_playing = false;
static uint32_t s_index = 0u;
static bool     s_in_gap = false;
static uint32_t s_note_gap_ms = 0u;
static uint32_t s_note_end = 0u;  /* 現在の音符の終了時刻[ms] */
static uint32_t s_deadline = 0u;  /* 現在の区間(発音 or 無音)の終了時刻[ms] */
static uint32_t s_unit_ms = 200u; /* 今の8分音符の長さ[ms] */
static uint32_t s_freq_mul = 1u;  /* 移調(1=そのまま, 2=1オクターブ上) */
static uint8_t  s_intensity = 0u; /* 盛り上がり(0〜100) */

#if MELODY_SONG == MELODY_SONG_MOUNTAIN_KING
typedef enum
{
  PART_THEME = 0, /* 主題の繰り返し(加速していく) */
  PART_FINALE,
  PART_REST,      /* フィナーレ後の間 */
} Part_t;

static Part_t   s_part = PART_THEME;
static uint32_t s_extra_passes = 0u;

static void SetPassTempo(uint32_t unit_ms)
{
  s_unit_ms = (unit_ms < PASS_FASTEST_UNIT_MS) ? PASS_FASTEST_UNIT_MS : unit_ms;
  s_freq_mul = (s_unit_ms < PASS_OCTAVE_UNIT_MS) ? 2u : 1u;
  /* 1周目=0、最高速=100 */
  s_intensity = (uint8_t)(((PASS_START_UNIT_MS - s_unit_ms) * 100u) / (PASS_START_UNIT_MS - PASS_FASTEST_UNIT_MS));
}
#endif

/* 今鳴らす音符 */
static Note_t CurrentNote(void)
{
#if MELODY_SONG == MELODY_SONG_MOUNTAIN_KING
  if (s_part == PART_FINALE)
  {
    return s_finale[s_index];
  }
  if (s_part == PART_REST)
  {
    Note_t rest = { REST, 1 };
    return rest;
  }
#endif
  return s_song[s_index];
}

/* 次の音符は理論上の開始時刻(前の音符の終了時刻)から数える。
 * 呼び出しが遅れても、テンポが少しずつ遅くならないようにするため */
static void StartNote(uint32_t start_tick)
{
  Note_t note = CurrentNote();
  uint32_t duration = (uint32_t)note.units * s_unit_ms;
#if MELODY_SONG == MELODY_SONG_MOUNTAIN_KING
  if (s_part == PART_REST)
  {
    duration = FINALE_REST_MS;
  }
#endif
  uint32_t gap = duration / 5u;
  s_note_gap_ms = (gap > NOTE_GAP_MAX_MS) ? NOTE_GAP_MAX_MS : gap;
  s_note_end = start_tick + duration;
  s_deadline = s_note_end - s_note_gap_ms;
  s_in_gap = false;
  s_output((uint32_t)note.freq_hz * s_freq_mul);
}

/* 次の音符へ進める(曲の構成・テンポの変化もここで決める) */
static void Advance(void)
{
#if MELODY_SONG == MELODY_SONG_MOUNTAIN_KING
  s_index++;
  if (s_part == PART_THEME)
  {
    if (s_index >= SONG_COUNT)
    {
      s_index = 0u;
      if (s_unit_ms <= PASS_FASTEST_UNIT_MS)
      {
        if (s_extra_passes >= PASS_EXTRA_AT_FASTEST)
        {
          s_part = PART_FINALE;
          s_unit_ms = FINALE_UNIT_MS;
          s_freq_mul = 1u;
          s_intensity = 100u;
          return;
        }
        s_extra_passes++;
      }
      SetPassTempo((s_unit_ms * PASS_SPEEDUP_PCT) / 100u); /* 次の周はさらに速く */
    }
  }
  else if (s_part == PART_FINALE)
  {
    if (s_index >= (sizeof(s_finale) / sizeof(s_finale[0])))
    {
      s_index = 0u;
      s_part = PART_REST;
    }
  }
  else
  {
    /* 間が終わったら最初のゆっくりしたテンポから */
    s_index = 0u;
    s_part = PART_THEME;
    s_extra_passes = 0u;
    SetPassTempo(PASS_START_UNIT_MS);
  }
#else
  s_index = (s_index + 1u) % SONG_COUNT;
#endif
}

void Melody_SetToneOutput(MelodyToneOutput_t output)
{
  s_output = (output != NULL) ? output : BuzzerOutput;
}

void Melody_Start(void)
{
  s_index = 0u;
#if MELODY_SONG == MELODY_SONG_MOUNTAIN_KING
  s_part = PART_THEME;
  s_extra_passes = 0u;
  SetPassTempo(PASS_START_UNIT_MS);
#else
  s_unit_ms = SONG_UNIT_MS;
  s_freq_mul = 1u;
  s_intensity = 50u;
#endif
  s_playing = true;
  StartNote(HAL_GetTick());
}

void Melody_Stop(void)
{
  s_playing = false;
  s_output(0u);
}

uint8_t Melody_GetIntensity(void)
{
  return s_intensity;
}

void Melody_Update(void)
{
  if (!s_playing)
  {
    return;
  }

  if ((int32_t)(HAL_GetTick() - s_deadline) < 0)
  {
    return;
  }

  if (!s_in_gap && (s_note_gap_ms > 0u))
  {
    s_output(0u);
    s_in_gap = true;
    s_deadline = s_note_end;
    return;
  }

  Advance();
  StartNote(s_note_end);
}
