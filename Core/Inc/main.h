/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  * UKS - Uzaktan Kontrol Sistemi pin tanimlari
  *
  * Pin haritasi (STM32F103):
  * PA0         -> AC_L_STOP    (Acil stop butonu, EXTI falling, pull-up)
  * PA2 / PA3   -> USART2 TX/RX -> LoRa E32 modulu           (9600 baud)
  * PA9 / PA10  -> USART1 TX/RX -> Ekran / Seri monitor      (115200 baud)
  * PB6         -> E32_M0       (Config mode pin 0)
  * PB7         -> E32_M1       (Config mode pin 1)
  * PB10        -> LORA_AUX     (E32 busy/ready, input pull-up)
  * PB11        -> MOTOR_EN     (Durum cikisi: HIGH=nominal, LOW=E-STOP)
  *
  * NOT: E32 M0/M1 pinleri artik PB6/PB7'ye baglidir.
  *      Boot'ta yazilim tarafindan config moduna alinip maksimum
  *      menzil ayarlari flash'a kalici olarak yazilir.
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

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

void Error_Handler(void);

/* Private defines -----------------------------------------------------------*/
#define AC_L_STOP_Pin           GPIO_PIN_0
#define AC_L_STOP_GPIO_Port     GPIOA
#define AC_L_STOP_EXTI_IRQn     EXTI0_IRQn

#define LORA_TX_Pin             GPIO_PIN_2
#define LORA_TX_GPIO_Port       GPIOA

#define LORA_RX_Pin             GPIO_PIN_3
#define LORA_RX_GPIO_Port       GPIOA

#define EKRAN_TX_Pin            GPIO_PIN_9
#define EKRAN_TX_GPIO_Port      GPIOA

#define EKRAN_RX_Pin            GPIO_PIN_10
#define EKRAN_RX_GPIO_Port      GPIOA

/* USER CODE BEGIN Private defines */

/* E32 Config Mode Pinleri — PB6 (M0), PB7 (M1)
 * Boot'ta yazilim tarafindan kontrol edilir:
 *   M0=LOW,  M1=LOW  → Normal mod  (veri gonder/al)
 *   M0=HIGH, M1=HIGH → Config modu (AT komutu yaz)
 * Kalici ayar yazildiktan sonra normal moda donulur. */
#define E32_M0_Pin              GPIO_PIN_6
#define E32_M0_GPIO_Port        GPIOB

#define E32_M1_Pin              GPIO_PIN_7
#define E32_M1_GPIO_Port        GPIOB

/* E32 AUX: modul hazir iken HIGH, TX/boot sirasinda LOW. Input + pull-up. */
#define LORA_AUX_Pin            GPIO_PIN_10
#define LORA_AUX_GPIO_Port      GPIOB

/* Durum cikisi (role / LED): HIGH=nominal, LOW=E-STOP aktif */
#define MOTOR_EN_Pin            GPIO_PIN_11
#define MOTOR_EN_GPIO_Port      GPIOB

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */