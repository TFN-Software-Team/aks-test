#include "lora.h"

/* ====================================================================
 * E32-433T30D Maksimum Menzil Konfigurasyonu — Sabit Parametreler
 *
 * Komut: 0xC0 = kalici yaz (E32 flash'a islenir, gucten sonra korunur)
 *
 * ADDH / ADDL: 0x00 / 0x01 → UKS adresi = 1
 *
 * SPED byte (0x1C = 0b00011100):
 *   bit[7:6] = 00  → 8N1 UART
 *   bit[5:3] = 011 → UART baud 9600 (mevcut kodla uyumlu)
 *   bit[2:0] = 100 → Hava hizi 0.3 kbps (en dusuk = en uzun menzil)
 *
 * CHAN byte (0x06): Kanal 6 → 433 + 6 = 439 MHz (Turkiye ISM bandi)
 *
 * OPTION byte (0x44 = 0b01000100):
 *   bit[7]   = 0   → Sabit iletim modu (fixed transmission)
 *   bit[6]   = 1   → Pull-up acik
 *   bit[5:3] = 000 → WOR 250 ms
 *   bit[2:1] = 10  → 30 dBm — maksimum guc (E32-433T30D icin gecerli)
 *   bit[0]   = 0   → FEC acik (hata duzeltme aktif)
 *
 * Teorik menzil: ~8-10 km acik alanda
 * ==================================================================== */
static const uint8_t E32_CFG_UKS[6] = {0xC0, 0x00, 0x01, 0x1C, 0x06, 0x44};

/* ====================================================================
 * Dahili yardimci fonksiyonlar
 * ==================================================================== */

static void E32_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = E32_M0_Pin;
    HAL_GPIO_Init(E32_M0_GPIO_Port, &g);

    g.Pin = E32_M1_Pin;
    HAL_GPIO_Init(E32_M1_GPIO_Port, &g);

    /* Baslangicta normal mod: M0=LOW, M1=LOW */
    HAL_GPIO_WritePin(E32_M0_GPIO_Port, E32_M0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(E32_M1_GPIO_Port, E32_M1_Pin, GPIO_PIN_RESET);
}

static void E32_ConfigureMaxRange(UART_HandleTypeDef *huart)
{
    /* 1) Config moduna gir: M0=HIGH, M1=HIGH */
    HAL_GPIO_WritePin(E32_M0_GPIO_Port, E32_M0_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(E32_M1_GPIO_Port, E32_M1_Pin, GPIO_PIN_SET);
    HAL_Delay(100);  /* Mod gecisi icin E32 datasheet: min 1 ms, 100 ms guvenli */

    /* 2) Kalici ayarlari flash'a yaz (0xC0 komutu) */
    HAL_UART_Transmit(huart, (uint8_t *)E32_CFG_UKS, sizeof(E32_CFG_UKS), 200);
    HAL_Delay(200);  /* Flash yazma suresi icin bekle */

    /* 3) Cevabi oku — resp[0] == 0xC0 ise basarili
     * Simdilik sadece tamponlaniyor; ileride loglana bilir */
    uint8_t resp[6] = {0};
    HAL_UART_Receive(huart, resp, sizeof(resp), 300);
    (void)resp;

    /* 4) Normal moda don: M0=LOW, M1=LOW */
    HAL_GPIO_WritePin(E32_M0_GPIO_Port, E32_M0_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(E32_M1_GPIO_Port, E32_M1_Pin, GPIO_PIN_RESET);
    HAL_Delay(100);  /* Normal moda gecis stabilizasyonu */
}

/* ====================================================================
 * Public API
 * ==================================================================== */

LoraStatus_t Lora_Init(LoraCtx_t *ctx, UART_HandleTypeDef *huart)
{
    if (!ctx || !huart) return LORA_ERR;

    ctx->huart        = huart;
    ctx->rx_cb        = NULL;
    ctx->rx_user      = NULL;
    ctx->rx_byte_buf  = 0;

    /* M0/M1 GPIO'larini yapilandir */
    E32_GPIO_Init();

    /* Maksimum menzil ayarlarini E32 flash'a kalici olarak yaz */
    E32_ConfigureMaxRange(huart);

    return LORA_OK;
}

void Lora_SetRxByteHandler(LoraCtx_t *ctx, LoraRxCb_t cb, void *user)
{
    if (!ctx) return;
    ctx->rx_cb   = cb;
    ctx->rx_user = user;
}

LoraStatus_t Lora_StartReceive(LoraCtx_t *ctx)
{
    if (!ctx || !ctx->huart) return LORA_ERR;

    if (HAL_UART_Receive_IT(ctx->huart, &ctx->rx_byte_buf, 1) != HAL_OK)
        return LORA_ERR;

    return LORA_OK;
}

LoraStatus_t Lora_Send(LoraCtx_t *ctx, const uint8_t *data, uint16_t len)
{
    if (!ctx || !ctx->huart || !data || len == 0) return LORA_ERR;

    if (HAL_UART_Transmit(ctx->huart, (uint8_t *)data, len, 1000) != HAL_OK)
        return LORA_ERR;

    return LORA_OK;
}

/* ====================================================================
 * HAL Kesme Kancalari — main.c'deki callback'lerden cagrilir
 * ==================================================================== */

void Lora_OnUartRxCplt(LoraCtx_t *ctx, UART_HandleTypeDef *huart)
{
    if (!ctx || ctx->huart != huart) return;

    if (ctx->rx_cb)
        ctx->rx_cb(ctx->rx_byte_buf, HAL_GetTick(), ctx->rx_user);

    /* Bir sonraki byte icin kesmeyi yeniden kur */
    HAL_UART_Receive_IT(ctx->huart, &ctx->rx_byte_buf, 1);
}

void Lora_OnUartError(LoraCtx_t *ctx, UART_HandleTypeDef *huart)
{
    if (!ctx || ctx->huart != huart) return;

    /* Overrun / Noise / Frame hatalarini temizle */
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);

    /* Kesmeyi yeniden kur */
    HAL_UART_Receive_IT(ctx->huart, &ctx->rx_byte_buf, 1);
}