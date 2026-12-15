/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    cordic.c
 * @brief   This file provides code for the configuration
 *          of the CORDIC instances.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "cordic.h"
#include "umh_utils.h"
#include <math.h>
#include <stdint.h>

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

CORDIC_HandleTypeDef hcordic;
/* CORDIC init function */
void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */
}

void HAL_CORDIC_MspInit(CORDIC_HandleTypeDef *h)
{
  if (h->Instance == CORDIC)
    __HAL_RCC_CORDIC_CLK_ENABLE();
}

// With DMA disabled the G4 stalls an RDATA read until that result is
// ready. Rendering overlaps this latency with the next vector sum.
void polar_begin(void)
{
  CORDIC->CSR =
      CORDIC_FUNCTION_PHASE | CORDIC_PRECISION_6CYCLES | CORDIC_NBWRITE_2 | CORDIC_NBREAD_2;
}
int umh_cordic_sincos_batch(const float *angles, float *sn, float *cs, uint32_t count)
{
  CORDIC->CSR =
      CORDIC_FUNCTION_SINE | CORDIC_PRECISION_6CYCLES | CORDIC_NBWRITE_2 | CORDIC_NBREAD_2;
  for (unsigned i = 0; i < count; i++) {
    float turns = angles[i] * (1.f / UMH_TWO_PI);
    // Q1.31 in units of pi. Double in unsigned arithmetic so the two
    // representations of a half turn map to the same -pi endpoint.
    int32_t angle = (int32_t)((turns - roundf(turns)) * 0x1p31f);
    CORDIC->WDATA = (uint32_t)angle * 2u;
    CORDIC->WDATA = INT32_MAX;
    sn[i] = (int32_t)CORDIC->RDATA * 0x1p-31f;
    cs[i] = (int32_t)CORDIC->RDATA * 0x1p-31f;
  }
  return 0;
}
int umh_cordic_phase_batch(const float *re, const float *im, float *phase, uint32_t count)
{
  CORDIC->CSR = CORDIC_FUNCTION_PHASE | CORDIC_PRECISION_6CYCLES | CORDIC_NBWRITE_2;
  for (unsigned i = 0; i < count; i++) {
    float scale = fmaxf(fabsf(re[i]), fabsf(im[i]));
    if (scale <= 1.e-12f) {
      phase[i] = 0;
      continue;
    }
    scale = 0x1p30f / scale;
    CORDIC->WDATA = (int32_t)(re[i] * scale);
    CORDIC->WDATA = (int32_t)(im[i] * scale);
    phase[i] = (int32_t)CORDIC->RDATA * (UMH_PI * 0x1p-31f);
  }
  return 0;
}
