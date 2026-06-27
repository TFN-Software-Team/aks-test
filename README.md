# aks-test

TUFAN elektrikli aracı için AKS (Araç Kontrol Sistemi) simülatörü. Gerçek AKS (ESP32/FreeRTOS) hazır olmadan UKS yer istasyonunu uçtan uca test etmek amacıyla geliştirilmiştir.

---

## Amaç

- E32-433T30D LoRa üzerinden UKS'e **5 Hz ASCII CSV telemetri** gönderir
- UKS'ten gelen **tek-byte komutları** (E-STOP, START, STOP, DRIVE_ENABLE) alır ve simüle araç durumuna yansıtır
- İki yönlü RF link doğrulaması sağlar

---

## Donanım

| Bileşen | Detay |
|---------|-------|
| MCU | STM32F103C8T6 (Blue Pill) |
| LoRa | EBYTE E32-433T30D |
| Saat | HSI 8 MHz, PLL yok (klon uyumlu) |
| Monitor | USART1 → USB-TTL, 115200 baud |
| LoRa UART | USART2, 9600 baud |

### Pin Haritası

| Pin | Sinyal | Açıklama |
|-----|--------|----------|
| PA2 | USART2 TX | E32 RXD |
| PA3 | USART2 RX | E32 TXD |
| PA9 | USART1 TX | USB-TTL monitör |
| PA10 | USART1 RX | USB-TTL monitör |
| PB6 | E32_M0 | Normal=LOW, Config=HIGH |
| PB7 | E32_M1 | Normal=LOW, Config=HIGH |
| PB10 | E32_AUX | Input pull-up, HIGH=hazır |
| PC13 | LED | Her TX'te toggle (canlı işaret) |

### USB-TTL Bağlantısı

```
USB-TTL RX  <-  PA9  (STM TX)
USB-TTL TX  ->  PA10 (STM RX)
GND         <-> GND
```

### E32 Bağlantısı

```
E32 RXD <- PA2
E32 TXD -> PA3
E32 M0  <- PB6
E32 M1  <- PB7
E32 AUX -> PB10
E32 VCC = 5V  (3.3V regülatör zayıfsa TX anında brown-out olur!)
E32 GND <-> GND
```

---

## E32 Konfigürasyonu

**UKS ile birebir aynı olmalıdır — tek bit farkı RF link kurulamaz.**

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| SPED | `0x1A` | UART 9600 baud, 8N1, air 2.4 kbps |
| CHAN | `0x17` | Kanal 23 → 433 MHz |
| OPTION | `0x47` | Transparan, push-pull, 250ms wake, FEC, 30 dBm |

---

## Protokol

### AKS → UKS (Telemetri)

ASCII CSV, CRLF sonlu, 15 alan, 5 Hz:

```
TEL,<ver>,<seq>,<rpm>,<torq>,<merr>,<mvalid>,<mtout>,<soc>,<bcurr>,<btemp>,<bvolt>,<bcell>,<berr>,<bvalid>\r\n
```

### UKS → AKS (Komutlar)

| Komut | Byte | Açıklama |
|-------|------|----------|
| E-STOP | `0xA1` | Acil durdurma (latch'li) |
| START | `0xA2` | Başlat → READY |
| DRIVE_ENABLE | `0xA4` | Sürüş aktif → DRIVE |
| STOP | `0xA3` | Durdur → IDLE (ESTOP sıfırlar) |

---

## Simüle Araç Durum Makinesi

```
IDLE ──START──► READY ──DRIVE_ENABLE──► DRIVE
 ▲                                        │
 └──────────────STOP────────────────────┘
 
Her durumdan EMERGENCY_STOP → ESTOP (latch, ancak STOP ile çözülür)
```

Telemetri değerleri (RPM, tork, SOC, sıcaklık vb.) deterministik üçgen dalga ile gezdirilir — UKS ekranında canlı değişim izlenebilir.

---

## Monitör Çıktısı

```
>>> AKS SIMULATORU (test sender) <<<
[E32] config OK: SPED=1A CHAN=17 OPTION=47
[OK] RX interrupt aktif — UKS komutlari dinleniyor
[INFO] telemetri yayini basliyor. Baslangic durumu=IDLE

[STAT] durum=IDLE   seq=25  tx_ok=25  tx_fail=0  cmd=0 (bilinmeyen=0)
[CMD]  0xA2  START -> READY   | durum=READY
[STAT] durum=READY  seq=50  tx_ok=50  tx_fail=0  cmd=1 (bilinmeyen=0)
```

---

## Derleme

STM32CubeIDE veya VS Code + STM32 for VSCode eklentisi ile açılır.

> **Önemli:** Bu proje CubeMX tabanlıdır. `HAL_UART_MspInit`, `SysTick_Handler` ve `USART2_IRQHandler` `stm32f1xx_hal_msp.c` ve `stm32f1xx_it.c` tarafından sağlanır — `main.c` içinde tekrar tanımlanmaz.

---

## İlgili Repo

UKS (Yer Kontrol İstasyonu): [TFN-Software-Team/TUFAN-UKS-TELEMETRY](https://github.com/TFN-Software-Team/TUFAN-UKS-TELEMETRY)

---

## Katkıda Bulunanlar

| İsim | Rol |
|------|-----|
| Ravzanur Taşdemir | Embedded firmware geliştirici |

**Takım:** [TFN-Software-Team](https://github.com/TFN-Software-Team)
