#include "App/MotorCtrl/GateDriver.h"
#include "main.h"

void GateDriver_Init(void)
{
  /* CALは電流センスアンプのオフセットキャリブレーション用。通常動作時はLow */
  HAL_GPIO_WritePin(CAL_GPIO_Port, CAL_Pin, GPIO_PIN_RESET);
  GateDriver_Disable();
}

void GateDriver_Enable(void)
{
  HAL_GPIO_WritePin(ENABLE_GPIO_Port, ENABLE_Pin, GPIO_PIN_SET);
}

void GateDriver_Disable(void)
{
  HAL_GPIO_WritePin(ENABLE_GPIO_Port, ENABLE_Pin, GPIO_PIN_RESET);
}

bool GateDriver_IsFaulted(void)
{
  return (HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_RESET);
}

void GateDriver_SetCalibrationMode(bool enable)
{
  HAL_GPIO_WritePin(CAL_GPIO_Port, CAL_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
