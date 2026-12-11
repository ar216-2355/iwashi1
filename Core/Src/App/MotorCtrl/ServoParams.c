/* 時間に厳しくないのでサイズ最適化する */
#pragma GCC optimize ("Os")
#include "App/MotorCtrl/ServoParams.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

/*
 * 保存先: Flashのバンク2(デュアルバンク構成、0x08040000〜)の最終ページ(2KB)。
 * プログラムはバンク1(64KB)だけに置いているので、ここは空いている。
 * バンク1から実行したままバンク2を消去・書き込みできる(Read-While-Write)。
 */
#define PARAM_FLASH_ADDR  0x0804F800u
#define PARAM_FLASH_PAGE  31u
#define PARAM_MAGIC       0x53525650u /* "PVRS" */
#define PARAM_VERSION     1u

typedef struct
{
  uint8_t id;
  uint8_t reboot; /* 1: 起動時の値を使う(書き換えは再起動で反映) */
  float   def;
  float   min;
  float   max;
} ParamDef_t;

/* 初期値は A2212 1000KV(7極対)+ 100P/R エンコーダ(モータ:エンコーダ = 2:1 → モータ1回転200カウント)、12V */
static const ParamDef_t s_defs[] =
{
  { SCP_P_BOARD_ID,        1, 1.0f,     1.0f,     16.0f     },
  { SCP_P_MOTOR_TYPE,      1, 0.0f,     0.0f,     1.0f      },
  { SCP_P_ENC_CPR,         1, 200.0f,   4.0f,     1.0e6f    },
  { SCP_P_ENC_DIR,         1, -1.0f,    -1.0f,    1.0f      },
  { SCP_P_POLE_PAIRS,      1, 7.0f,     1.0f,     50.0f     },
  { SCP_P_MOTOR_KV,        1, 1000.0f,  0.0f,     100000.0f },
  { SCP_P_GEAR,            1, 1.0f,     0.001f,   100000.0f },
  { SCP_P_OUT_DIR,         1, 1.0f,     -1.0f,    1.0f      },
  { SCP_P_CUR_LIMIT,       0, 3.0f,     0.0f,     15.0f     },
  { SCP_P_CUR_KP,          0, 0.12f,    0.0f,     1000.0f   },
  { SCP_P_CUR_KI,          0, 120.0f,   0.0f,     1.0e6f    },
  { SCP_P_VOLT_MAX,        0, 12.0f,    0.0f,     60.0f     },
  { SCP_P_SPD_KP,          0, 0.002f,   0.0f,     1000.0f   },
  { SCP_P_SPD_KI,          0, 0.02f,    0.0f,     1.0e6f    },
  { SCP_P_VEL_MAX,         0, 500.0f,   0.0f,     100000.0f },
  { SCP_P_ACC_MAX,         0, 5000.0f,  1.0f,     1.0e7f    },
  { SCP_P_POS_KP,          0, 3.0f,     0.0f,     1.0e5f    },
  { SCP_P_POS_KI,          0, 0.0f,     0.0f,     1.0e5f    },
  { SCP_P_POS_LIMIT_EN,    0, 0.0f,     0.0f,     1.0f      },
  { SCP_P_POS_MIN,         0, -360.0f,  -1.0e7f,  1.0e7f    },
  { SCP_P_POS_MAX,         0, 360.0f,   -1.0e7f,  1.0e7f    },
  { SCP_P_CMD_TIMEOUT_MS,  0, 0.0f,     0.0f,     60000.0f  },
  { SCP_P_STATE_PERIOD_MS, 0, 10.0f,    0.0f,     10000.0f  },
  { SCP_P_ESTOP_WATCH,     0, 1.0f,     0.0f,     1.0f      },
  { SCP_P_HOME_CURRENT,    0, 1.0f,     0.0f,     15.0f     },
  { SCP_P_HOME_OFFSET,     0, 0.0f,     -1.0e7f,  1.0e7f    },
  { SCP_P_FLY_INERTIA,     0, 0.005f,   1.0e-6f,  10.0f     },
  { SCP_P_FLY_TAU,         0, 5.0f,     0.01f,    1000.0f   },
  { SCP_P_SPRING_K,        0, 0.015f,    0.0f,     100.0f    },
  { SCP_P_DAMPER_C,        0, 0.004f,   0.0f,     100.0f    },
  { SCP_P_CLICK_N,         0, 12.0f,    1.0f,     360.0f    },
  { SCP_P_CLICK_A,         0, 0.5f,      0.0f,     15.0f     },
  { SCP_P_MAGNET_POS,      0, 0.0f,     -1.0e7f,  1.0e7f    },
  { SCP_P_MAGNET_A,        0, 0.8f,     0.0f,     15.0f     },
  { SCP_P_MAGNET_W,        0, 30.0f,    0.1f,     1.0e5f    },
  { SCP_P_TRANSP_FRIC,     0, 0.15f,     0.0f,     15.0f     },
  { SCP_P_FLY_K,           0, 0.006f,    0.0f,     10.0f     },
};
#define DEF_COUNT (sizeof(s_defs) / sizeof(s_defs[0]))

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t count;
  float    values[SCP_P_COUNT];
  uint32_t crc;
} ParamImage_t;
_Static_assert((sizeof(ParamImage_t) % 8u) == 0u, "Flashは8バイト単位で書くため");

static float   s_values[SCP_P_COUNT];
static float   s_boot_values[SCP_P_COUNT]; /* 起動時(再起動で反映する設定の比較用) */
static bool    s_unsaved = false;

static const ParamDef_t *FindDef(uint8_t id)
{
  for (uint32_t i = 0u; i < DEF_COUNT; i++)
  {
    if (s_defs[i].id == id)
    {
      return &s_defs[i];
    }
  }
  return NULL;
}

static uint32_t Crc32(const uint8_t *p, uint32_t n)
{
  uint32_t crc = 0xFFFFFFFFu;
  while (n-- > 0u)
  {
    crc ^= *p++;
    for (uint8_t k = 0u; k < 8u; k++)
    {
      crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
  }
  return ~crc;
}

void ServoParams_SetDefaults(void)
{
  memset(s_values, 0, sizeof(s_values));
  for (uint32_t i = 0u; i < DEF_COUNT; i++)
  {
    s_values[s_defs[i].id] = s_defs[i].def;
  }
  s_unsaved = true;
}

void ServoParams_Load(void)
{
  const ParamImage_t *img = (const ParamImage_t *)PARAM_FLASH_ADDR;
  ServoParams_SetDefaults();
  s_unsaved = false;
  /* 古い版(設定値の数が少ない)で保存したものも読めるよう、CRCの位置は保存した数から求める */
  uint32_t n = img->count;
  uint32_t len = offsetof(ParamImage_t, values) + (n * sizeof(float));
  if ((img->magic == PARAM_MAGIC) && (img->version == PARAM_VERSION) && (n <= SCP_P_COUNT)
      && (*(const uint32_t *)(PARAM_FLASH_ADDR + len) == Crc32((const uint8_t *)img, len)))
  {
    /* 範囲外の値(古い版の保存など)は初期値のまま */
    for (uint32_t i = 0u; (i < DEF_COUNT); i++)
    {
      uint8_t id = s_defs[i].id;
      if (id < img->count)
      {
        float v = img->values[id];
        if ((v >= s_defs[i].min) && (v <= s_defs[i].max))
        {
          s_values[id] = v;
        }
      }
    }
  }
  memcpy(s_boot_values, s_values, sizeof(s_values));
}

float ServoParams_Get(uint8_t id)
{
  if (id >= SCP_P_COUNT)
  {
    return 0.0f;
  }
  const ParamDef_t *d = FindDef(id);
  return ((d != NULL) && d->reboot) ? s_boot_values[id] : s_values[id];
}

float ServoParams_GetWritten(uint8_t id)
{
  return (id < SCP_P_COUNT) ? s_values[id] : 0.0f;
}

bool ServoParams_IsValid(uint8_t id)
{
  return FindDef(id) != NULL;
}

uint8_t ServoParams_Set(uint8_t id, float value)
{
  const ParamDef_t *d = FindDef(id);
  if (d == NULL)
  {
    return SCP_RES_BAD_ID;
  }
  if (!(value >= d->min) || !(value <= d->max)) /* NaNも弾く */
  {
    return SCP_RES_BAD_VALUE;
  }
  if ((id == SCP_P_ENC_DIR) || (id == SCP_P_OUT_DIR))
  {
    if ((value != 1.0f) && (value != -1.0f))
    {
      return SCP_RES_BAD_VALUE;
    }
  }
  else if ((id == SCP_P_BOARD_ID) || (id == SCP_P_MOTOR_TYPE) || (id == SCP_P_POLE_PAIRS))
  {
    if (value != (float)(int32_t)value)
    {
      return SCP_RES_BAD_VALUE;
    }
  }
  if (s_values[id] != value)
  {
    s_values[id] = value;
    s_unsaved = true;
  }
  return SCP_RES_OK;
}

uint8_t ServoParams_GetFlags(void)
{
  uint8_t flags = s_unsaved ? SCP_PF_UNSAVED : 0u;
  for (uint32_t i = 0u; i < DEF_COUNT; i++)
  {
    uint8_t id = s_defs[i].id;
    if (s_defs[i].reboot && (s_values[id] != s_boot_values[id]))
    {
      flags |= SCP_PF_NEED_REBOOT;
    }
  }
  return flags;
}

uint8_t ServoParams_Save(void)
{
  static ParamImage_t img; /* スタックを使いすぎないようstatic */
  memset(&img, 0xFF, sizeof(img));
  img.magic = PARAM_MAGIC;
  img.version = PARAM_VERSION;
  img.count = SCP_P_COUNT;
  memcpy(img.values, s_values, sizeof(s_values));
  img.crc = Crc32((const uint8_t *)&img, offsetof(ParamImage_t, crc));

  uint8_t result = SCP_RES_OK;
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
  FLASH_EraseInitTypeDef erase = {0};
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = FLASH_BANK_2;
  erase.Page = PARAM_FLASH_PAGE;
  erase.NbPages = 1u;
  uint32_t page_error = 0u;
  if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK)
  {
    result = SCP_RES_FLASH;
  }
  const uint64_t *src = (const uint64_t *)&img;
  for (uint32_t off = 0u; (result == SCP_RES_OK) && (off < sizeof(img)); off += 8u)
  {
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, PARAM_FLASH_ADDR + off, src[off / 8u]) != HAL_OK)
    {
      result = SCP_RES_FLASH;
    }
  }
  HAL_FLASH_Lock();
  if ((result == SCP_RES_OK) && (memcmp((const void *)PARAM_FLASH_ADDR, &img, sizeof(img)) != 0))
  {
    result = SCP_RES_FLASH;
  }
  if (result == SCP_RES_OK)
  {
    s_unsaved = false;
  }
  return result;
}
