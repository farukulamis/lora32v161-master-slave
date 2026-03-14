# LilyGO T3 V1.6.1 — LoRa32 Master / Slave

LoRa 868 MHz üzerinden CRC + ACK/NACK protokolüyle güvenli kablosuz haberleşme sistemi.
İki adet **LilyGO TTGO LoRa32 T3 V1.6.1** modülü kullanılır; biri **Master** (komut veren), diğeri **Slave** (komut alan).

---

## Özellikler

| Özellik | Değer |
|---|---|
| Frekans | 868 MHz |
| Spreading Factor | SF10 |
| Bant Genişliği | 125 kHz |
| Kodlama Oranı | CR 4/5 |
| Master TX Gücü | 20 dBm |
| Slave TX Gücü | 17 dBm |
| Sync Word | `0xF3` (özel – güvenlik) |
| Donanım CRC | Etkin |
| Yazılım CRC | CRC8 Dallas/Maxim (polinom 0x31) |
| ACK Timeout | 2500 ms |
| Max Retry | 3 |
| Ping Periyodu | 4 sn |
| Tahmini Menzil | ~3 km (açık alan) |

---

## Donanım Gereksinimleri

- 2× LilyGO TTGO LoRa32 T3 V1.6.1 (SX1276 868/915 MHz)
- 5× Anlık buton (Master için)
- 3× LED + 220 Ω direnç (Slave için)
- 1× SG90 micro servo motor (Slave için)
- Gerekli bağlantı kabloları ve breadboard

---

## Pin Bağlantıları

### MASTER

```
LilyGO T3 V1.6.1                Buton (Pull-up, Aktif LOW)
─────────────────                ──────────────────────────
GPIO13  ──────────────────────── BTN1  (LED1 Komutu)
GPIO14  ──────────────────────── BTN2  (LED2 Komutu)
GPIO12  ──────────────────────── BTN3  (Servo Komutu)
GPIO15  ──────────────────────── BTN4  (LED3 Komutu – sıra şartlı)
GPIO35  ──────────────────────── BTN5  (Slave Reset)  ← Harici 10kΩ pull-up gerekli!
GPIO0   ──────────────────────── BOOT  (Donanımsal Master Reset)

3.3V  ──── 10kΩ ──┬──── BTN1/2/3/4 ──── GPIO
                  └──── Butonun diğer ucu GND'ye
```

> **DİKKAT:** GPIO35 ESP32'de yalnızca giriş (input-only) pinidir ve dahili pull-up **desteklemez**.
> BTN5 için mutlaka **harici 10 kΩ** direnç ile 3.3 V'a bağlayın.

```
3.3V ──── 10kΩ ──┬──── GPIO35
                 └──── BTN5 ──── GND
```

---

### SLAVE

```
LilyGO T3 V1.6.1                Bileşen
─────────────────                ───────
GPIO13  ──── 220Ω ──── LED1 ──── GND
GPIO14  ──── 220Ω ──── LED2 ──── GND
GPIO12  ──── 220Ω ──── LED3 ──── GND
GPIO15  ──────────────────────── SG90 Signal (Sarı/Turuncu)
3.3V    ──────────────────────── SG90 VCC   (Kırmızı)   * Yük varsa 5V tavsiye edilir
GND     ──────────────────────── SG90 GND   (Siyah/Kahve)
```

```
SG90 Servo Bağlantısı:
┌─────────────────────────┐
│  Kahve  → GND           │
│  Kırmızı → 3.3V / 5V   │
│  Turuncu → GPIO15       │
└─────────────────────────┘
```

---

### LoRa & OLED (Her İki Modül – Dahili, Değiştirme)

| Sinyal | GPIO |
|---|---|
| LoRa SCK | 5 |
| LoRa MISO | 19 |
| LoRa MOSI | 27 |
| LoRa CS | 18 |
| LoRa RST | 23 |
| LoRa DIO0 | 26 |
| OLED SDA | 21 |
| OLED SCL | 22 |
| **OLED RST** | **-1 (KULLANILMAZ)** |

> **KRİTİK:** GPIO16 hiçbir zaman OUTPUT olarak kullanılmamalıdır.
> Adafruit_SSD1306 başlatılırken `rst=-1` olarak bırakın.
> GPIO16'ya çıkış verilmesi ESP32'de `TG1WDT_SYS_RESET` (Watchdog/LoadStoreError) hatasına yol açar.

---

## Protokol Detayı

### Komut Paketi (Master → Slave, 5 bayt)

```
┌────────┬────────┬────────┬────────┬────────┐
│ 0xAB   │ 0xCD   │  SEQ   │  CMD   │  CRC8  │
│ MAGIC  │ MAGIC  │  (1B)  │  (1B)  │  (1B)  │
└────────┴────────┴────────┴────────┴────────┘
```

### ACK / NACK Paketi (Slave → Master, 6 bayt)

```
┌────────┬────────┬────────┬──────────────┬────────┬────────┐
│ 0xAB   │ 0xCD   │  SEQ   │ 0xAA / 0x55  │ STATUS │  CRC8  │
│ MAGIC  │ MAGIC  │  (1B)  │  ACK / NACK  │  (1B)  │  (1B)  │
└────────┴────────┴────────┴──────────────┴────────┴────────┘
```

### STATUS Baytı (Slave Çıkış Durumu)

```
Bit 3 │ Bit 2 │ Bit 1 │ Bit 0
──────┼───────┼───────┼──────
SERVO │  LED3 │  LED2 │  LED1
(70°) │       │       │
```

### Komut Tablosu

| CMD Kodu | Değer | Açıklama |
|---|---|---|
| CMD_PING | `0x00` | Bağlantı kontrolü |
| CMD_LED1 | `0x01` | LED1 yak |
| CMD_LED2 | `0x02` | LED2 yak |
| CMD_SERVO | `0x03` | Servo 70° döndür |
| CMD_LED3 | `0x04` | LED3 yak (sıra şartı) |
| CMD_RESET | `0x05` | Slave'i yeniden başlat |

---

## Çalışma Akışı

```
GÜÇLENME
   │
   ├─ Master ──► LoRa başlat ──► PING gönder ──► ACK bekle
   │                                                   │
   │                                              ACK geldi ──► Ekranda "BAGLI"
   │                                              Timeout  ──► Her 4 sn PING tekrar
   │
   └─ Slave  ──► LoRa başlat ──► Dinleme modunda bekle
```

### Komut Akışı (Normal)

```
[MASTER]                         [SLAVE]
   │                                │
   ├─── [MAGIC][SEQ][CMD][CRC] ────►│
   │                                ├─ MAGIC kontrolü
   │                                ├─ CRC8 kontrolü
   │                                ├─ Komutu uygula (LED/Servo)
   │◄─── [MAGIC][SEQ][ACK][STATUS][CRC] ─┤
   │                                │
   ├─ Ekran: "ACK OK! Ulastu."     │
   └─ Slave durumu güncelle        │
```

### Hata Akışı (CRC / Magic Hatası)

```
[MASTER]                         [SLAVE]
   │                                │
   ├─── Bozuk paket ───────────────►│
   │                                ├─ CRC/Magic HATASI
   │◄─── NACK ──────────────────────┤
   │
   └─ Ekran: "NACK! Slave reddetti."
```

### Timeout / Retry

```
[MASTER]
   │
   ├─ Komut gönder (Deneme 1/3)
   ├─ 2500 ms bekle ──► Timeout
   ├─ Komut gönder (Deneme 2/3)
   ├─ 2500 ms bekle ──► Timeout
   ├─ Komut gönder (Deneme 3/3)
   └─ 2500 ms bekle ──► "BASARISIZ! (3 deneme)"
```

---

## Sıra Şartı (BTN4 / CMD_LED3)

LED3 komutu (BTN4) yalnızca BTN1 → BTN2 → BTN3 **sırasıyla** ve başarıyla gönderildikten sonra çalışır.

```
[BTN1] ──► seqState=1
[BTN2] ──► seqState=2  (yalnızca seqState==1 iken)
[BTN3] ──► seqState=3  (yalnızca seqState==2 iken)
[BTN4] ──► LED3 KOMUTU GÖNDERİLİR (seqState==3 ise)
        ──► "HATA: Sira yanlis!" (seqState!=3 ise)
```

> Sıra bozulursa (yanlış buton sırası, iletim hatası) seqState sıfırlanır.
> BTN5 (Slave Reset) ve donanım restartten sonra sıra tekrar başlamalıdır.

---

## LED ve Servo Davranışı

| Durum | Açıklama |
|---|---|
| LED durumu | Kalıcı — Reset veya güç kesilmesi ile sıfırlanır |
| Servo | CMD_SERVO ile 70°, Reset ile 0°'ye döner |
| BTN5 (Master) | Slave'e CMD_RESET gönderir → ACK → `ESP.restart()` |
| Master BOOT | Donanımsal reset (GPIO0 — yalnızca Master'ı etkiler) |

---

## Gerekli Kütüphaneler

Arduino IDE → **Library Manager** üzerinden yükleyin:

| Kütüphane | Yazar |
|---|---|
| `LoRa` | Sandeep Mistry |
| `Adafruit SSD1306` | Adafruit |
| `Adafruit GFX Library` | Adafruit |
| `ESP32Servo` | Kevin Harrington |

---

## Board Ayarları (Arduino IDE)

```
Board          : ESP32 Dev Module
              (veya: TTGO LoRa32-OLED V1)
Upload Speed   : 921600
CPU Frequency  : 240MHz
Partition Scheme: Default 4MB with spiffs
```

---

## Derleme ve Yükleme

```bash
# 1. Arduino IDE'yi açın
# 2. master/master.ino → Master modüle yükleyin
# 3. slave/slave.ino   → Slave modüle yükleyin
# 4. Her iki modülü çalıştırın
# 5. Serial Monitor (115200 baud) ile debug izleyin
```

---

## Proje Dosya Yapısı

```
.
├── master/
│   └── master.ino      ← Master kaynak kodu
├── slave/
│   └── slave.ino       ← Slave kaynak kodu
└── README.md
```

---

## Lisans

MIT License — Serbestçe kullanabilir, değiştirebilir ve dağıtabilirsiniz.
