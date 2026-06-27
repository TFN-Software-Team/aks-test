/**
 * @file    aks_test_sender.c
 * @brief   AKS SIMULATORU — STM32F103 (Blue Pill) + E32-433T30D LoRa.
 *
 *  AMAC
 *  ----
 *  Gercek AKS (ESP32/FreeRTOS) hazir olmadan UKS yer istasyonunu
 *  uctan uca test etmek. Bu firmware tek basina calisir ve:
 *
 *    1. E32'yi UKS ile AYNI ayarlara konfigure eder (kanal/baud/air rate
 *       eslesmezse moduller birbirini duyamaz).
 *    2. 5 Hz (200 ms) ASCII CSV telemetri frame'i uretip LoRa'dan yollar:
 *         "TEL,<ver>,<seq>,<rpm>,<torq>,<merr>,<mvalid>,<mtout>,
 *          <soc>,<bcurr>,<btemp>,<bvolt>,<bcell>,<berr>,<bvalid>\r\n"
 *       15 alan, ilk alan literal "TEL", CRLF sonlu. UKS parser'i ile birebir.
 *    3. UKS'ten gelen tek-byte komutlari (0xA1..0xA4) RX interrupt ile
 *       alir, USB-TTL monitore basar ve simule arac durumunu degistirir
 *       (iki yonlu link dogrulamasi).
 *    4. Telemetri degerlerini deterministik fakat gercekci bir sekilde
 *       gezdirir (rampa + sinus benzeri), boylece UKS ekranindaki
 *       degisim canli izlenebilir.
 *
 *  DONANIM / PIN HARITASI  (UKS main.h ile ozdes — kafa karismasin diye)
 *  --------------------------------------------------------------------
 *    PA2  / PA3   USART2 TX/RX  -> E32 (LoRa)         9600 baud
 *    PA9  / PA10  USART1 TX/RX  -> USB-TTL (monitor)  115200 baud
 *    PB6          E32_M0        (Normal=LOW, Config=HIGH)
 *    PB7          E32_M1        (Normal=LOW, Config=HIGH)
 *    PB10         E32_AUX       (input pull-up; HIGH=hazir)
 *    PC13         LED (Blue Pill dahili) — her TX'te toggle, canli isareti
 *
 *  USB-TTL baglantisi (en cok yapilan hata burada):
 *    USB-TTL  RX  <-  PA9  (STM TX)
 *    USB-TTL  TX  ->  PA10 (STM RX)   (komut enjekte etmek istersen)
 *    GND      <->  GND
 *
 *  E32 baglantisi:
 *    E32 RXD <- PA2 (STM TX)
 *    E32 TXD -> PA3 (STM RX)
 *    E32 M0  <- PB6
 *    E32 M1  <- PB7
 *    E32 AUX -> PB10
 *    E32 VCC = 5V (3.3V regulatoru zayifsa TX aninda brown-out olur!)
 *    E32 GND <-> GND
 *
 *  SAAT
 *  ----
 *  Klon STM32F103 (idcode 0x2ba01477) PLL uyumsuzlugu nedeniyle
 *  HSI 8 MHz / PLL YOK / FLASH_LATENCY_0 kullanilir. UKS ile ayni strateji.
 *
 *  Tek dosya: bu .c dosyasi CubeMX gerektirmez; HAL'i dogrudan cagirir.
 *  Sadece STM32F1 HAL surucu dosyalari + startup + linker yeterli.
 *
 *  DUZELTMELER
 *  -----------
 *  FIX-1 (kritik): E32_CFG_SPED 0xC2 -> 0x1A.
 *         0xC2 = UART 1200 baud | air 2.4k. STM32 9600'den gonderir,
 *         E32 1200'den dinler -> cikti copteng. UKS SPED=0x1A ile ayni
 *         olmak zorunda (UART 9600 | air 2.4k); RF link ancak boyle kurulur.
 *
 *  FIX-2: Lora_StartReceive — kosulsuz ORE/NE/FE temizligi + RxState guard.
 *         TX sirasinda (IT-RX kapaliyken) hatta veri dustuyse donanim ORE
 *         bayragi kaldirir AMA RxState READY kalir. Eski kod bayragi temizlemeden
 *         Receive_IT cagiriyordu; ORE asili kaldigi icin donanim yeni kesme
 *         uretmez -> RX kalici sagir. Duzeltme: her arm oncesi kosulsuz temizle.
 *
 *  FIX-3: Lora_OnUartError -> artik cipak Receive_IT yerine Lora_StartReceive
 *         kullaniyor. Boylece ORE aninda RxState BUSY_RX'te asili kalsa bile
 *         abort + temizlik devreye girer, kalici sagirlasma engellenir.
 *
 *  FIX-4: E32_Configure — bloklayan receive'ler sonrasi ve normal moda
 *         gecis (EnterNormalMode equiv.) sonrasi UART state temizligi.
 *         Config modundan cikista modul startup byte'i atabilir, ORE kaldirir.
 *
 *  FIX-5: stm32f1xx_it.c cakismasi: UKS dosyalari kopyalanirsa
 *         SysTick_Handler / USART2_IRQHandler orada da olabilir.
 *         Bu dosyada tanimliysa o dosyadan silinmeli (veya bu dosya
 *         tek kaynak olmali).
 ******************************************************************************/

#include "stm32f1xx_hal.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* ======================================================================
 * Protokol sabitleri (UKS telemetry.h ile birebir)
 * ====================================================================== */
#define TEL_PROTOCOL_VERSION    1U
#define TEL_TX_PERIOD_MS        200U      /* 5 Hz */

/* UKS -> AKS komut byte'lari */
#define UKS_CMD_EMERGENCY_STOP  0xA1U
#define UKS_CMD_START           0xA2U
#define UKS_CMD_STOP            0xA3U
#define UKS_CMD_DRIVE_ENABLE    0xA4U

/* ======================================================================
 * E32-433T30D HEDEF KONFIGURASYON — UKS lora.h ile BIREBIR AYNI OLMALI
 *
 *   SPED   = 0x1A  -> UART 9600 | 8N1 | 2.4 kbps air rate   (FIX-1)
 *   CHAN   = 0x17  -> kanal 23  -> 410+23 = 433 MHz (ISM bandi)
 *   OPTION = 0x47  -> transparan | push-pull | 250ms wake | FEC | 30 dBm
 *   ADDR   = 0x0000 (broadcast)
 *
 *   KRITIK: Iki modul SPED/CHAN/OPTION'da tek bit farklilikta bile RF link
 *   KURULMAZ. Kablo testi calisir, RF calismaz gibi senaryonun ilk adres.
 *
 *   SPED bit alanlari (E32 datasheet):
 *     [7:6] UART parity : 00 = 8N1
 *     [5:3] UART baud   : 011 = 9600
 *     [2:0] air data    : 010 = 2.4 kbps
 *     -> 00 011 010 = 0x1A
 *
 *   (Eski hatali deger 0xC2 = UART 1200 baud | air 2.4k; STM32 9600'den
 *    gonderirdi, E32 1200'den dinlerdi -> cikti cop, RF'e cop giderdi.)
 * ====================================================================== */
#define E32_CFG_ADDH    0x00U
#define E32_CFG_ADDL    0x00U
#define E32_CFG_SPED    0x1AU   /* FIX-1: 0xC2 -> 0x1A (UART 9600 | air 2.4k) */
#define E32_CFG_CHAN    0x17U
#define E32_CFG_OPTION  0x47U

/* AUX bekleme timeout'lari (ms) */
#define E32_AUX_BOOT_TIMEOUT_MS   3000U
#define E32_AUX_MODE_TIMEOUT_MS    500U
#define E32_AUX_CFG_TIMEOUT_MS    2000U

/* ======================================================================
 * Pin tanimlari
 * ====================================================================== */
#define E32_M0_Pin        GPIO_PIN_6
#define E32_M1_Pin        GPIO_PIN_7
#define E32_MODE_PORT     GPIOB

#define E32_AUX_Pin       GPIO_PIN_10
#define E32_AUX_PORT      GPIOB

#define LED_Pin           GPIO_PIN_13
#define LED_PORT          GPIOC

/* ======================================================================
 * Simule arac durum makinesi
 * ====================================================================== */
typedef enum {
    ST_IDLE = 0,    /* bekleme — motor durur, telemetri akar */
    ST_READY,       /* START alindi — surmeye hazir, henuz hareket yok */
    ST_DRIVE,       /* DRIVE_ENABLE alindi — rpm/tork tirmanir */
    ST_ESTOP        /* EMERGENCY_STOP — her sey kesilir, latch'lenir */
} VcuState_t;

static const char *StateName(VcuState_t s)
{
    switch (s) {
        case ST_IDLE:  return "IDLE";
        case ST_READY: return "READY";
        case ST_DRIVE: return "DRIVE";
        case ST_ESTOP: return "ESTOP";
        default:       return "?";
    }
}

/* ======================================================================
 * Global durum
 * ====================================================================== */
UART_HandleTypeDef huart1;   /* monitor  (USB-TTL) 115200 */
UART_HandleTypeDef huart2;   /* LoRa     (E32)      9600   */

static volatile VcuState_t g_state = ST_IDLE;

static volatile uint8_t  g_rx_byte;
static volatile uint8_t  g_rx_cmd;
static volatile uint8_t  g_rx_cmd_ready;
static volatile uint8_t  g_rx_active;

static uint32_t g_seq         = 0;
static uint32_t g_tx_ok       = 0;
static uint32_t g_tx_fail     = 0;
static uint32_t g_cmd_total   = 0;
static uint32_t g_cmd_unknown = 0;

/* ======================================================================
 * printf -> USART1
 * ====================================================================== */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 100);
    return ch;
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    for (int i = 0; i < len; i++)
        __io_putchar((unsigned char)ptr[i]);
    return len;
}

/* ======================================================================
 * Prototipler
 * ====================================================================== */
static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static int  Lora_StartReceive(void);
void Error_Handler(void);

/* ======================================================================
 * E32 yardimcilari
 * ====================================================================== */
static int E32_WaitAuxHigh(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    while (HAL_GPIO_ReadPin(E32_AUX_PORT, E32_AUX_Pin) == GPIO_PIN_RESET) {
        if ((HAL_GetTick() - start) >= timeout_ms) return -1;
    }
    return 0;
}

static void E32_SetMode(GPIO_PinState m0, GPIO_PinState m1)
{
    HAL_GPIO_WritePin(E32_MODE_PORT, E32_M0_Pin, m0);
    HAL_GPIO_WritePin(E32_MODE_PORT, E32_M1_Pin, m1);
    HAL_Delay(2);
}

/**
 * E32'yi config moduna alip 6-byte kalici yazma komutu gonderir,
 * echo'yu dogrular, normal moda doner.
 *
 * FIX-4: Bloklayan receive'ler (echo okuma) ve normal moda gecis sonrasi
 * UART state + hata bayraklari temizlenir. Config modunda HAL_UART_Receive
 * timeout'la biterse RxState BUSY_RX'te asili kalabilir ya da modul normal
 * moda gecerken startup byte'i atip ORE kaldirabilir. Her ikisi de sonraki
 * Lora_StartReceive'i (dolayli olarak) bozar. Temizlik bunu onler.
 */
static int E32_Configure(void)
{
    /* Boot tamamlansin */
    if (E32_WaitAuxHigh(E32_AUX_BOOT_TIMEOUT_MS) != 0)
        printf("[E32] BOOT AUX timeout — AUX pinini/gucu kontrol et\r\n");

    /* Config moduna gec: M0=HIGH, M1=HIGH */
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    E32_SetMode(GPIO_PIN_SET, GPIO_PIN_SET);
    if (E32_WaitAuxHigh(E32_AUX_MODE_TIMEOUT_MS) != 0)
        printf("[E32] config mode AUX timeout (devam)\r\n");

    /* 6-byte kalici yazma: C0 ADDH ADDL SPED CHAN OPTION */
    const uint8_t cmd[6] = {
        0xC0, E32_CFG_ADDH, E32_CFG_ADDL,
        E32_CFG_SPED, E32_CFG_CHAN, E32_CFG_OPTION
    };

    if (HAL_UART_Transmit(&huart2, (uint8_t *)cmd, sizeof(cmd), 200) != HAL_OK) {
        printf("[E32] config TX hatasi\r\n");
    } else {
        if (E32_WaitAuxHigh(E32_AUX_CFG_TIMEOUT_MS) != 0)
            printf("[E32] config yazma AUX timeout (devam)\r\n");

        uint8_t resp[6] = {0};
        HAL_StatusTypeDef st = HAL_UART_Receive(&huart2, resp, sizeof(resp), 500);

        /* FIX-4a: Bloklayan receive timeout'la bitmisse RxState BUSY_RX
         * asili kalir. Sonraki Lora_StartReceive arm edilemez. Temizle. */
        if (st != HAL_OK) {
            HAL_UART_Abort(&huart2);
            __HAL_UART_CLEAR_OREFLAG(&huart2);
            __HAL_UART_CLEAR_NEFLAG(&huart2);
            __HAL_UART_CLEAR_FEFLAG(&huart2);
            printf("[E32] echo okunamadi (st=%d) — modul echo'lamayabilir, devam\r\n",
                   (int)st);
        } else if (memcmp(resp, cmd, sizeof(cmd)) != 0) {
            printf("[E32] echo eslesmedi — devam ediliyor\r\n");
            printf("      gonderilen: C0 %02X %02X %02X %02X %02X\r\n",
                   cmd[1], cmd[2], cmd[3], cmd[4], cmd[5]);
            printf("      donen     : %02X %02X %02X %02X %02X %02X\r\n",
                   resp[0], resp[1], resp[2], resp[3], resp[4], resp[5]);
        } else {
            printf("[E32] config OK: SPED=%02X CHAN=%02X OPTION=%02X\r\n",
                   E32_CFG_SPED, E32_CFG_CHAN, E32_CFG_OPTION);
        }
    }

    /* FIX-4b: Normal moda gecmeden once tum bloklayan islemlerin biraktigi
     * state kirliligi temizle. */
    HAL_UART_Abort(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);

    /* Normal moda don: M0=LOW, M1=LOW */
    E32_SetMode(GPIO_PIN_RESET, GPIO_PIN_RESET);
    E32_WaitAuxHigh(E32_AUX_MODE_TIMEOUT_MS);
    HAL_Delay(50);

    /* FIX-4c: Modul Config->Normal gecisinde UART TX hattina glitch veya
     * startup byte'i firlatabilir. IT-RX henuz kurulmadigi icin donanim
     * ORE bayragi kaldirir. Stabilizasyon beklemesinden SONRA bir kez daha
     * temizle; Lora_StartReceive zaten kendi icinde de yapiyor (cift guven). */
    HAL_UART_Abort(&huart2);
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);

    return 0;
}

/**
 * FIX-2: IT-RX'i (yeniden) baslatir.
 * - RxState READY degilse once blocking abort (BUSY_RX'i temizler).
 * - Her cagri da KOSULSUZ ORE/NE/FE temizligi: TX sirasinda RX kapaliyken
 *   hatta veri dustuyse ORE asili kalir AMA RxState READY'dir. Temizlik
 *   if blogu icinde olsaydi bu durumda calismazdi -> RX kalici sagir kalirdi.
 */
static int Lora_StartReceive(void)
{
    /* Guvence 1: RxState BUSY ise abort et */
    if (huart2.RxState != HAL_UART_STATE_READY)
    {
        HAL_UART_AbortReceive(&huart2);
    }

    /* Guvence 2 (KRITIK): Kosulsuz hata bayragi temizligi */
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    __HAL_UART_CLEAR_NEFLAG(&huart2);
    __HAL_UART_CLEAR_FEFLAG(&huart2);

    if (HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_rx_byte, 1) != HAL_OK) {
        g_rx_active = 0;
        return -1;
    }
    g_rx_active = 1;
    return 0;
}

/**
 * LoRa uzerinden veri gonder (TX-safe).
 */
static int Lora_Send(const uint8_t *data, uint16_t len)
{
    if (E32_WaitAuxHigh(200) != 0)
        return -1;

    uint8_t was_rx = g_rx_active;

    /* 1. Devam eden IT-RX'i guvenli durdur */
    if (was_rx) {
        HAL_UART_AbortReceive_IT(&huart2);
        g_rx_active = 0;
    }

    /* 2. Bloklayan TX */
    int rc = 0;
    if (HAL_UART_Transmit(&huart2, (uint8_t *)data, len, 1000) != HAL_OK)
        rc = -2;

    /* 3. RX'i yeniden baslat — FIX-2 guard'li StartReceive ile */
    if (was_rx) {
        if (Lora_StartReceive() != 0)
            rc = (rc == 0) ? -3 : rc;
    }

    return rc;
}

/* ======================================================================
 * Simule telemetri uretimi
 * ====================================================================== */
typedef struct {
    uint16_t rpm;
    int16_t  torque;
    uint8_t  motor_err;
    uint8_t  motor_valid;
    uint8_t  motor_tout;
    uint8_t  soc;
    int16_t  bms_current_dA;
    int16_t  bms_temp_C;
    uint16_t bms_voltage_dV;
    uint16_t bms_cell_mV;
    uint8_t  bms_err;
    uint8_t  bms_valid;
} SimTel_t;

static uint16_t TriWave(uint32_t tick, uint16_t period, uint16_t amp)
{
    uint32_t p    = tick % period;
    uint32_t half = period / 2;
    uint32_t v    = (p < half) ? p : (period - p);
    return (uint16_t)((v * amp) / half);
}

static void BuildTelemetry(SimTel_t *t, uint32_t now_ms)
{
    t->motor_valid = 1;
    t->motor_tout  = 0;
    t->motor_err   = 0;
    t->bms_valid   = 1;
    t->bms_err     = 0;

    int32_t soc = 100 - (int32_t)((now_ms / 1000U) / 6U);
    if (soc < 5) soc = 5;
    t->soc = (uint8_t)soc;

    t->bms_cell_mV    = (uint16_t)(3300 + (soc * 8));
    t->bms_voltage_dV = (uint16_t)((t->bms_cell_mV * 20U) / 100U);
    t->bms_temp_C     = (int16_t)(25 + (int16_t)TriWave(now_ms, 20000, 15));

    switch (g_state)
    {
        case ST_IDLE:
            t->rpm            = 0;
            t->torque         = 0;
            t->bms_current_dA = 5;
            break;

        case ST_READY:
            t->rpm            = 0;
            t->torque         = (int16_t)TriWave(now_ms, 4000, 50);
            t->bms_current_dA = 20;
            break;

        case ST_DRIVE: {
            uint16_t rpm      = TriWave(now_ms, 12000, 6000);
            t->rpm            = rpm;
            t->torque         = (int16_t)((rpm / 30) + 100);
            t->bms_current_dA = (int16_t)((rpm / 50) + 30);
            t->bms_temp_C    += 5;
            break;
        }

        case ST_ESTOP:
        default:
            t->rpm            = 0;
            t->torque         = 0;
            t->bms_current_dA = 0;
            t->motor_valid    = 1;
            t->motor_err      = 0;
            break;
    }
}

static int FormatFrame(char *buf, size_t cap, const SimTel_t *t, uint32_t seq)
{
    return snprintf(buf, cap,
        "TEL,%u,%lu,%u,%d,%u,%u,%u,%u,%d,%d,%u,%u,%u,%u\r\n",
        (unsigned)TEL_PROTOCOL_VERSION,
        (unsigned long)seq,
        (unsigned)t->rpm,
        (int)t->torque,
        (unsigned)t->motor_err,
        (unsigned)t->motor_valid,
        (unsigned)t->motor_tout,
        (unsigned)t->soc,
        (int)t->bms_current_dA,
        (int)t->bms_temp_C,
        (unsigned)t->bms_voltage_dV,
        (unsigned)t->bms_cell_mV,
        (unsigned)t->bms_err,
        (unsigned)t->bms_valid);
}

/* ======================================================================
 * Gelen komutu isle (ana donguden cagrilir, ISR'dan degil)
 * ====================================================================== */
static void HandleCommand(uint8_t cmd)
{
    g_cmd_total++;
    const char *act = "";

    switch (cmd)
    {
        case UKS_CMD_EMERGENCY_STOP:
            g_state = ST_ESTOP;
            act = "EMERGENCY_STOP -> ESTOP (latch)";
            break;

        case UKS_CMD_START:
            if (g_state == ST_ESTOP)
                act = "START yoksayildi (ESTOP latch'li, once STOP gerek)";
            else {
                g_state = ST_READY;
                act = "START -> READY";
            }
            break;

        case UKS_CMD_DRIVE_ENABLE:
            if (g_state == ST_READY) {
                g_state = ST_DRIVE;
                act = "DRIVE_ENABLE -> DRIVE";
            } else {
                act = "DRIVE_ENABLE yoksayildi (once READY olmali)";
            }
            break;

        case UKS_CMD_STOP:
            g_state = ST_IDLE;
            act = "STOP -> IDLE (reset, ESTOP temizlendi)";
            break;

        default:
            g_cmd_unknown++;
            printf("[CMD] bilinmeyen byte 0x%02X (yoksayildi)\r\n", cmd);
            return;
    }

    printf("[CMD] 0x%02X  %s   | durum=%s\r\n",
           cmd, act, StateName(g_state));
}

/* ======================================================================
 * UART callback'leri
 * ====================================================================== */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint8_t b = g_rx_byte;
        if (b == UKS_CMD_EMERGENCY_STOP || b == UKS_CMD_START ||
            b == UKS_CMD_STOP           || b == UKS_CMD_DRIVE_ENABLE)
        {
            g_rx_cmd       = b;
            g_rx_cmd_ready = 1;
        }
        /* Re-arm: RxCplt normal akisinda RxState READY olur, cipak
         * Receive_IT burada guvenli. ORE olasiligi dusuk (yeni byte geldi,
         * donanim saglikli). Hata durumu ErrorCallback'te ele alinir. */
        if (HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_rx_byte, 1) == HAL_OK)
            g_rx_active = 1;
        else
            g_rx_active = 0;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        /* FIX-3: Cipak Receive_IT yerine guard'li Lora_StartReceive kullan.
         * ORE aninda RxState BUSY_RX'te asili kalabilir; Lora_StartReceive
         * bunu abort + kosulsuz temizlik ile yakalar. */
        if (Lora_StartReceive() != 0)
            g_rx_active = 0;
    }
}

/* ======================================================================
 * main
 * ====================================================================== */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();

    setvbuf(stdout, NULL, _IONBF, 0);

    printf("\r\n========================================\r\n");
    printf(">>> AKS SIMULATORU (test sender) <<<\r\n");
    printf("    Saat   : HSI 8 MHz (PLL yok)\r\n");
    printf("    Monitor: USART1 115200\r\n");
    printf("    LoRa   : USART2 9600 -> E32\r\n");
    printf("    E32 ayar: SPED=0x%02X CHAN=0x%02X OPTION=0x%02X\r\n",
           E32_CFG_SPED, E32_CFG_CHAN, E32_CFG_OPTION);
    printf("    (hedef: SPED=0x1A | CHAN=0x17 | OPTION=0x47)\r\n");
    printf("    Frame  : ASCII CSV 15 alan @ %u ms (5 Hz)\r\n",
           (unsigned)TEL_TX_PERIOD_MS);
    printf("========================================\r\n");

    /* E32'yi UKS ile ayni ayarlara getir */
    E32_Configure();

    /* Komut dinlemeyi baslat (UKS -> AKS tek byte) */
    if (Lora_StartReceive() != 0)
        printf("[WARN] RX IT baslatilamadi\r\n");
    else
        printf("[OK] RX interrupt aktif — UKS komutlari dinleniyor\r\n");

    printf("[INFO] telemetri yayini basliyor. Baslangic durumu=%s\r\n",
           StateName(g_state));

    char     frame[128];
    uint32_t next_tx   = HAL_GetTick();
    uint32_t next_stat = HAL_GetTick() + 5000U;

    for (;;)
    {
        uint32_t now = HAL_GetTick();

        /* 1) Bekleyen komut varsa isle */
        if (g_rx_cmd_ready) {
            g_rx_cmd_ready = 0;
            HandleCommand(g_rx_cmd);
        }

        /* 2) Telemetri TX zamani geldi mi? */
        if ((int32_t)(now - next_tx) >= 0)
        {
            next_tx += TEL_TX_PERIOD_MS;
            /* Gec kalindiysa birikmeyi onle */
            if ((int32_t)(now - next_tx) > (int32_t)TEL_TX_PERIOD_MS)
                next_tx = now + TEL_TX_PERIOD_MS;

            SimTel_t t;
            BuildTelemetry(&t, now);
            int len = FormatFrame(frame, sizeof(frame), &t, g_seq);

            if (len > 0 && (size_t)len < sizeof(frame)) {
                if (Lora_Send((uint8_t *)frame, (uint16_t)len) == 0) {
                    g_tx_ok++;
                    g_seq++;
                    HAL_GPIO_TogglePin(LED_PORT, LED_Pin);
                } else {
                    g_tx_fail++;
                }
            }
        }

        /* 3) Periyodik ozet */
        if ((int32_t)(now - next_stat) >= 0) {
            next_stat += 5000U;
            printf("[STAT] durum=%-5s  seq=%lu  tx_ok=%lu  tx_fail=%lu  "
                   "cmd=%lu (bilinmeyen=%lu)\r\n",
                   StateName(g_state),
                   (unsigned long)g_seq,
                   (unsigned long)g_tx_ok,
                   (unsigned long)g_tx_fail,
                   (unsigned long)g_cmd_total,
                   (unsigned long)g_cmd_unknown);
        }
    }
}

/* ======================================================================
 * Saat: klon-guvenli HSI 8 MHz, PLL yok, FLASH_LATENCY_0
 * ====================================================================== */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK) Error_Handler();
}

/* ======================================================================
 * GPIO
 * ====================================================================== */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    /* E32 M0/M1 — once output configure et, sonra LOW yaz (glitch onleme).
     * Not: burada WritePin -> Init -> WritePin sirasi kasitlidir; ilk Write
     * ODR'yi latch'ler, Init pin'i output yapar, ikinci Write gereksiz ama
     * niyeti netlestirir. UKS FIX-E deseninin tersi (M0/M1 LOW olmali). */
    HAL_GPIO_WritePin(E32_MODE_PORT, E32_M0_Pin | E32_M1_Pin, GPIO_PIN_RESET);
    g.Pin   = E32_M0_Pin | E32_M1_Pin;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(E32_MODE_PORT, &g);
    /* Ikinci Write: pin artik output, set garantili */
    HAL_GPIO_WritePin(E32_MODE_PORT, E32_M0_Pin | E32_M1_Pin, GPIO_PIN_RESET);

    /* E32 AUX — input pull-up */
    g.Pin  = E32_AUX_Pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(E32_AUX_PORT, &g);

    /* LED PC13 — once configure et, sonra HIGH (sondurulmus, aktif LOW) */
    g.Pin   = LED_Pin;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &g);
    HAL_GPIO_WritePin(LED_PORT, LED_Pin, GPIO_PIN_SET);

    /* USART2 RX interrupt */
    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

/* ======================================================================
 * USART1 — monitor 115200
 * ====================================================================== */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

/* ======================================================================
 * USART2 — LoRa E32 9600
 * ====================================================================== */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 9600;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

/* ======================================================================
 * HAL MSP ve IRQ handler'lar — CubeMX projesi icin NOT
 * ======================================================================
 * Bu dosya CubeMX tabanli bir projede kullaniliyorsa:
 *
 *   HAL_UART_MspInit  -> stm32f1xx_hal_msp.c'de tanimli (CubeMX uretir)
 *   SysTick_Handler   -> stm32f1xx_it.c'de tanimli (CubeMX uretir)
 *   USART2_IRQHandler -> stm32f1xx_it.c'de tanimli (CubeMX uretir)
 *
 * Bu fonksiyonlar burada TANIMLANMIYOR — cift tanim linker hatasindan
 * kacinmak icin. CubeMX'in urettigi dosyalarda su satirlarin olmasi gerekir:
 *
 *   stm32f1xx_it.c:
 *     void SysTick_Handler(void)   { HAL_IncTick(); }
 *     void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&huart2); }
 *
 *   stm32f1xx_hal_msp.c:
 *     void HAL_UART_MspInit(UART_HandleTypeDef *huart) { ... PA2/PA3/PA9/PA10 ... }
 *
 * NOT: Bu dosyayi CubeMX OLMAYAN tek-dosya projede kullaniyorsan,
 * asagidaki bloklari geri ekle (aks_test_sender.c'nin orijinal haline bak).
 * ====================================================================== */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        HAL_GPIO_TogglePin(LED_PORT, LED_Pin);
        for (volatile uint32_t i = 0; i < 200000; i++) { __NOP(); }
    }
}