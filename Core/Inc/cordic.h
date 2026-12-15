/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    cordic.h
 * @brief   This file contains all the function prototypes for
 *          the cordic.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CORDIC_H__
#define __CORDIC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern CORDIC_HandleTypeDef hcordic;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_CORDIC_Init(void);
void polar_begin(void);
static inline void polar_write(int32_t x, int32_t y)
{
  CORDIC->WDATA = (uint32_t)x << 5;
  CORDIC->WDATA = (uint32_t)y << 5;
}
static inline uint32_t polar_read(uint8_t *phase)
{
  *phase = (CORDIC->RDATA + (1u << 23)) >> 24;
  return CORDIC->RDATA;
}
int umh_cordic_sincos_batch(const float *angles, float *sin_out, float *cos_out, uint32_t count);
int umh_cordic_phase_batch(const float *real, const float *imag, float *phase_rad, uint32_t count);

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CORDIC_H__ */
