#ifndef LORA_H
#define LORA_H

#include "main.h"
#include <stdint.h>

/* ====================================================================
 * LoRa E32-433T30D — Durum kodlari
 * ==================================================================== */
typedef enum {
    LORA_OK = 0,
    LORA_ERR,
    LORA_ERR_TIMEOUT,
    LORA_ERR_BUSY
} LoraStatus_t;

/* ====================================================================
 * RX callback tipi — ISR context'te cagirilir
 * ==================================================================== */
typedef void (*LoraRxCb_t)(uint8_t rx_byte, uint32_t now_ms, void *user);

/* ====================================================================
 * LoRa baglam yapisi
 * ==================================================================== */
typedef struct {
    UART_HandleTypeDef *huart;
    LoraRxCb_t          rx_cb;
    void               *rx_user;
    uint8_t             rx_byte_buf;  /* 1-byte IT alim tamponu */
} LoraCtx_t;

/* ====================================================================
 * Public API
 * ==================================================================== */

/* Lora_Init:
 *   - PB6 (M0) ve PB7 (M1) pinlerini cikis olarak yapilandirir.
 *   - E32'yi config moduna alir, maksimum menzil ayarlarini flash'a
 *     kalici olarak yazar, ardindan normal moda doner.
 *   - Bu islem her boot'ta tekrarlanir; E32 flash'a yazildigi icin
 *     ayarlar gucten sonra da korunur (idempotent). */
LoraStatus_t Lora_Init(LoraCtx_t *ctx, UART_HandleTypeDef *huart);

void         Lora_SetRxByteHandler(LoraCtx_t *ctx, LoraRxCb_t cb, void *user);
LoraStatus_t Lora_StartReceive(LoraCtx_t *ctx);
LoraStatus_t Lora_Send(LoraCtx_t *ctx, const uint8_t *data, uint16_t len);

/* HAL kesme kancalari — ilgili HAL callback'lerinden cagirilmalidir */
void         Lora_OnUartRxCplt(LoraCtx_t *ctx, UART_HandleTypeDef *huart);
void         Lora_OnUartError(LoraCtx_t *ctx, UART_HandleTypeDef *huart);

#endif /* LORA_H */