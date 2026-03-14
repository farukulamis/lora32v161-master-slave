/*
 * ============================================================
 *  LilyGO T3 V1.6.1  —  LoRa 868 MHz  —  MASTER
 * ============================================================
 *  Protokol : CRC8 + ACK/NACK + özel sync word
 *  Mesafe   : ~3 km (SF10, BW125, TX 20 dBm)
 *
 *  LoRa pinleri (sabit – SX1276):
 *    SCK=5  MISO=19  MOSI=27  CS=18  RST=23  DIO0=26
 *
 *  OLED pinleri (SDA=21  SCL=22  RST=-1 !!!)
 *    NOT: GPIO16 kullanılmaz → sistem çökmesi!
 *
 *  Buton pinleri (pull-up, aktif LOW):
 *    BTN1=GPIO13  BTN2=GPIO14  BTN3=GPIO12
 *    BTN4=GPIO15  BTN5=GPIO35  (BOOT/GPIO0 = donanım reset)
 *
 *  Komut-fonksiyon tablosu:
 *    BTN1 → Slave LED1 YAK
 *    BTN2 → Slave LED2 YAK
 *    BTN3 → Slave SERVO 70°
 *    BTN4 → Slave LED3 YAK  (yalnızca BTN1→BTN2→BTN3 sırasıyla basılmışsa)
 *    BTN5 → Slave RESET (ESP.restart)
 *    BOOT(GPIO0) → Donanımsal Master Reset
 *
 *  Gerekli kütüphaneler (Arduino Library Manager):
 *    - LoRa by Sandeep Mistry
 *    - Adafruit SSD1306
 *    - Adafruit GFX Library
 * ============================================================
 */

#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ─── LoRa Pinleri ───────────────────────────────────────────
#define LORA_SCK    5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_CS    18
#define LORA_RST   23
#define LORA_DIO0  26

// ─── LoRa RF Ayarları ────────────────────────────────────────
#define LORA_FREQ       868E6   // 868 MHz
#define LORA_SF         10      // Spreading Factor (uzun mesafe)
#define LORA_BW         125E3   // Bant genişliği
#define LORA_CR         5       // Coding Rate 4/5
#define LORA_TX_POWER   20      // dBm (max)
#define LORA_SYNC_WORD  0xF3    // Özel sync – güvenlik katmanı

// ─── OLED ────────────────────────────────────────────────────
#define SCREEN_W   128
#define SCREEN_H    64
#define OLED_ADDR  0x3C
#define OLED_SDA   21
#define OLED_SCL   22
// OLED RST = -1  (GPIO16 KULLANMA!)

// ─── Buton Pinleri ───────────────────────────────────────────
#define BTN1_PIN  13
#define BTN2_PIN  14
#define BTN3_PIN  12
#define BTN4_PIN  15
#define BTN5_PIN  35   // Slave reset komutu

// ─── Protokol Sabitleri ──────────────────────────────────────
#define MAGIC_H     0xAB
#define MAGIC_L     0xCD
#define PKT_ACK     0xAA
#define PKT_NACK    0x55

// Komut kodları
#define CMD_PING    0x00
#define CMD_LED1    0x01
#define CMD_LED2    0x02
#define CMD_SERVO   0x03
#define CMD_LED3    0x04
#define CMD_RESET   0x05

// Zamanlama
#define ACK_TIMEOUT_MS   2500   // Bir ACK için max bekleme
#define MAX_RETRY          3    // Gönderim tekrar sayısı
#define PING_INTERVAL_MS 4000   // Bağlantı kontrol periyodu
#define DEBOUNCE_MS       50    // Buton debounce

// ─── Global Değişkenler ──────────────────────────────────────
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);  // RST=-1 !

uint8_t seqNum = 0;             // Paket sekans numarası (1-255, döner)
bool    connected   = false;    // Slave bağlı mı?
int     seqState    = 0;        // 0=yok 1=btn1 2=btn1+2 3=btn1+2+3
int     lastRssi    = 0;        // Son alınan paketin RSSI değeri

// Ekran satırları
char lineCmd[22]    = "";       // Son komut
char lineResult[22] = "";       // Son sonuç

// Slave durum bitleri (ACK STATUS baytından)
bool slLed1 = false, slLed2 = false, slLed3 = false, slServo = false;

// Zamanlama
unsigned long lastPingMs      = 0;
unsigned long lastConnectedMs = 0;

// Buton debounce
unsigned long btnLastMs[5]    = {0,0,0,0,0};
bool          btnLastHigh[5]  = {true,true,true,true,true};

// ─── Yardımcı: CRC8 (Dallas/Maxim, polinom 0x31) ─────────────
uint8_t crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
    }
    return crc;
}

// ─── Ekran Güncelle ──────────────────────────────────────────
void updateDisplay() {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);

    // ── Başlık ──
    display.setTextSize(1);
    display.setCursor(0, 0);
    if (connected) {
        display.print(F("MASTER  [BAGLI]"));
        display.setCursor(96, 0);
        display.print(lastRssi);
        display.print(F("d"));
    } else {
        display.print(F("MASTER [BAGLI DEGIL]"));
    }
    display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

    // ── Son Komut ──
    display.setCursor(0, 12);
    display.print(F("CMD: "));
    display.print(lineCmd);

    // ── Sonuç ──
    display.setCursor(0, 21);
    display.print(F("SNC: "));
    display.print(lineResult);

    display.drawFastHLine(0, 31, 128, SSD1306_WHITE);

    // ── Slave Durumu ──
    display.setCursor(0, 34);
    display.print(F("L1:"));
    display.print(slLed1 ? F("ON ") : F("-- "));
    display.print(F("L2:"));
    display.print(slLed2 ? F("ON ") : F("-- "));
    display.print(F("L3:"));
    display.print(slLed3 ? F("ON") : F("--"));

    display.setCursor(0, 44);
    display.print(F("SRV:"));
    display.print(slServo ? F("70deg") : F("0 deg"));

    display.drawFastHLine(0, 54, 128, SSD1306_WHITE);

    // ── Sıra Durumu ──
    display.setCursor(0, 56);
    display.print(F("Sira:"));
    display.print(seqState >= 1 ? F("[1]") : F("[ ]"));
    display.print(seqState >= 2 ? F("[2]") : F("[ ]"));
    display.print(seqState >= 3 ? F("[3]") : F("[ ]"));
    if (seqState == 3) display.print(F(" BTN4 HAZIR"));

    display.display();
}

// ─── Slave Status Baytını Ayrıştır ───────────────────────────
void parseSlaveStatus(uint8_t status) {
    slLed1  = (status & 0x01) != 0;
    slLed2  = (status & 0x02) != 0;
    slLed3  = (status & 0x04) != 0;
    slServo = (status & 0x08) != 0;
}

// ─── ACK/NACK Bekle ──────────────────────────────────────────
// Dönüş: 1=ACK  0=NACK  -1=Timeout
int waitForAck(uint8_t expectedSeq, uint8_t &statusOut) {
    unsigned long t = millis();
    while (millis() - t < ACK_TIMEOUT_MS) {
        int sz = LoRa.parsePacket();
        if (sz == 6) {
            uint8_t buf[6];
            for (int i = 0; i < 6; i++) buf[i] = LoRa.read();

            if (buf[0] != MAGIC_H || buf[1] != MAGIC_L) continue;
            if (crc8(buf, 5) != buf[5])                  continue;
            if (buf[2] != expectedSeq)                    continue;

            lastRssi  = LoRa.packetRssi();
            statusOut = buf[4];
            return (buf[3] == PKT_ACK) ? 1 : 0;
        }
        delay(5);
    }
    return -1;
}

// ─── Komut Gönder (retry + ACK/NACK) ─────────────────────────
// Dönüş: true = ACK alındı
bool sendCommand(uint8_t cmd, const char *name) {
    strlcpy(lineCmd, name, sizeof(lineCmd));
    strlcpy(lineResult, "Gonderiliyor...", sizeof(lineResult));
    updateDisplay();

    for (int attempt = 0; attempt < MAX_RETRY; attempt++) {

        // Sekans numarasını ilerlet (0 atla → 1-255 döngüsü)
        seqNum++;
        if (seqNum == 0) seqNum = 1;

        // Paket: [MAGIC_H][MAGIC_L][SEQ][CMD][CRC8]
        uint8_t pkt[5];
        pkt[0] = MAGIC_H;
        pkt[1] = MAGIC_L;
        pkt[2] = seqNum;
        pkt[3] = cmd;
        pkt[4] = crc8(pkt, 4);

        Serial.printf("[TX] CMD=0x%02X SEQ=%u CRC=0x%02X (Deneme %d/%d)\n",
                      cmd, seqNum, pkt[4], attempt + 1, MAX_RETRY);

        LoRa.beginPacket();
        LoRa.write(pkt, 5);
        LoRa.endPacket();       // Blocking TX
        LoRa.receive();         // RX moduna geç

        uint8_t slStatus = 0;
        int res = waitForAck(seqNum, slStatus);

        if (res == 1) {
            // ── ACK ──
            parseSlaveStatus(slStatus);
            strlcpy(lineResult, "ACK OK! Ulastu.", sizeof(lineResult));
            connected         = true;
            lastConnectedMs   = millis();
            Serial.printf("[RX] ACK SEQ=%u STATUS=0x%02X RSSI=%d\n",
                          seqNum, slStatus, lastRssi);
            updateDisplay();
            return true;

        } else if (res == 0) {
            // ── NACK ──
            strlcpy(lineResult, "NACK! Slave reddetti.", sizeof(lineResult));
            Serial.println("[RX] NACK alindi.");
            updateDisplay();
            return false;

        } else {
            // ── Timeout ──
            if (attempt < MAX_RETRY - 1) {
                char tmp[22];
                snprintf(tmp, sizeof(tmp), "Timeout! Retry %d/%d", attempt + 2, MAX_RETRY);
                strlcpy(lineResult, tmp, sizeof(lineResult));
                Serial.printf("[!] ACK Timeout (Deneme %d/%d)\n", attempt + 1, MAX_RETRY);
                updateDisplay();
                delay(300);
            }
        }
    }

    // ── Tüm Denemeler Başarısız ──
    strlcpy(lineResult, "BASARISIZ! (3 deneme)", sizeof(lineResult));
    if (millis() - lastConnectedMs > 10000UL) {
        connected = false;
    }
    Serial.println("[!] Komut gonderilemedi.");
    updateDisplay();
    return false;
}

// ─── Ping (bağlantı kontrolü) ─────────────────────────────────
void doPing() {
    seqNum++;
    if (seqNum == 0) seqNum = 1;

    uint8_t pkt[5];
    pkt[0] = MAGIC_H; pkt[1] = MAGIC_L;
    pkt[2] = seqNum;  pkt[3] = CMD_PING;
    pkt[4] = crc8(pkt, 4);

    LoRa.beginPacket(); LoRa.write(pkt, 5); LoRa.endPacket();
    LoRa.receive();

    uint8_t slStatus = 0;
    int res = waitForAck(seqNum, slStatus);

    if (res == 1) {
        parseSlaveStatus(slStatus);
        if (!connected) {
            strlcpy(lineResult, "Baglanti KURULDU!", sizeof(lineResult));
            Serial.println("[PING] Slave bulundu.");
        }
        connected       = true;
        lastConnectedMs = millis();
        lastRssi        = LoRa.packetRssi();
    } else {
        if (connected && (millis() - lastConnectedMs > 12000UL)) {
            connected = false;
            strlcpy(lineResult, "Baglanti KESILDI!", sizeof(lineResult));
            slLed1 = slLed2 = slLed3 = slServo = false;
            Serial.println("[PING] Slave yanit vermedi.");
        }
    }
    updateDisplay();
}

// ─── Buton Okuma (Debounce) ───────────────────────────────────
bool btnPressed(uint8_t pin, uint8_t idx) {
    bool cur = (digitalRead(pin) == LOW);
    if (cur && btnLastHigh[idx]) {
        if (millis() - btnLastMs[idx] > DEBOUNCE_MS) {
            btnLastHigh[idx] = false;
            btnLastMs[idx]   = millis();
            return true;
        }
    }
    if (!cur) btnLastHigh[idx] = true;
    return false;
}

// ─── Setup ───────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    Serial.println(F("\n=== LilyGO T3 V1.6.1 MASTER BASLIYOR ==="));

    // I2C & OLED
    Wire.begin(OLED_SDA, OLED_SCL);
    if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
        Serial.println(F("[HATA] OLED baslatma basarisiz!"));
        while (true) delay(500);
    }
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(F("LilyGO T3 MASTER"));
    display.println(F("868 MHz LoRa"));
    display.println(F("Baslatiliyor..."));
    display.display();
    delay(1200);

    // Buton pinleri
    pinMode(BTN1_PIN, INPUT_PULLUP);
    pinMode(BTN2_PIN, INPUT_PULLUP);
    pinMode(BTN3_PIN, INPUT_PULLUP);
    pinMode(BTN4_PIN, INPUT_PULLUP);
    pinMode(BTN5_PIN, INPUT_PULLUP);

    // LoRa başlat
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
    LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(F("LoRa baslatiliyor..."));
    display.display();

    if (!LoRa.begin(LORA_FREQ)) {
        display.clearDisplay();
        display.setCursor(0, 0);
        display.println(F("[HATA] LoRa BASLATMA"));
        display.println(F("BASARISIZ!"));
        display.display();
        Serial.println(F("[HATA] LoRa baslatma basarisiz!"));
        while (true) delay(500);
    }

    LoRa.setSpreadingFactor(LORA_SF);
    LoRa.setSignalBandwidth(LORA_BW);
    LoRa.setCodingRate4(LORA_CR);
    LoRa.setTxPower(LORA_TX_POWER);
    LoRa.setSyncWord(LORA_SYNC_WORD);
    LoRa.enableCrc();   // Donanım CRC
    LoRa.receive();

    Serial.printf("[OK] LoRa 868MHz | SF%d | BW%.0f | CR4/%d | TX%ddBm | SYNC=0x%02X\n",
                  LORA_SF, LORA_BW / 1000.0, LORA_CR, LORA_TX_POWER, LORA_SYNC_WORD);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(F("LoRa 868MHz OK"));
    display.println(F("SF10 BW125 TX20dBm"));
    display.println(F("Slave axtariliyor..."));
    display.display();
    delay(800);

    strlcpy(lineCmd,    "---",              sizeof(lineCmd));
    strlcpy(lineResult, "Slave bekleniyor", sizeof(lineResult));
    updateDisplay();

    // İlk bağlantı denemesi
    doPing();
}

// ─── Loop ────────────────────────────────────────────────────
void loop() {

    // ── Periyodik Ping ──────────────────────────────────────
    if (millis() - lastPingMs > PING_INTERVAL_MS) {
        lastPingMs = millis();
        // Bağlı değilse veya uzun süre komut gönderilmediyse ping at
        if (!connected || (millis() - lastConnectedMs > PING_INTERVAL_MS * 2)) {
            doPing();
        }
    }

    // ── BTN1 – LED1 ─────────────────────────────────────────
    if (btnPressed(BTN1_PIN, 0)) {
        if (!connected) {
            strlcpy(lineResult, "Baglanti yok!", sizeof(lineResult));
            updateDisplay();
        } else {
            bool ok = sendCommand(CMD_LED1, "LED1 YAK");
            // Sıra takibi: BTN1 her zaman sıfırlayıp ilk adımı başlatır
            seqState = ok ? 1 : 0;
            updateDisplay();
        }
    }

    // ── BTN2 – LED2 ─────────────────────────────────────────
    if (btnPressed(BTN2_PIN, 1)) {
        if (!connected) {
            strlcpy(lineResult, "Baglanti yok!", sizeof(lineResult));
            updateDisplay();
        } else {
            bool ok = sendCommand(CMD_LED2, "LED2 YAK");
            if (ok) {
                seqState = (seqState == 1) ? 2 : 0;
            }
            // Hatalı sırada bile sıfırla
            if (!ok) seqState = 0;
            updateDisplay();
        }
    }

    // ── BTN3 – SERVO ────────────────────────────────────────
    if (btnPressed(BTN3_PIN, 2)) {
        if (!connected) {
            strlcpy(lineResult, "Baglanti yok!", sizeof(lineResult));
            updateDisplay();
        } else {
            bool ok = sendCommand(CMD_SERVO, "SERVO 70deg");
            if (ok) {
                seqState = (seqState == 2) ? 3 : 0;
            }
            if (!ok) seqState = 0;
            updateDisplay();
        }
    }

    // ── BTN4 – LED3 (sıra şartı) ────────────────────────────
    if (btnPressed(BTN4_PIN, 3)) {
        if (!connected) {
            strlcpy(lineResult, "Baglanti yok!", sizeof(lineResult));
            updateDisplay();
        } else if (seqState == 3) {
            // Sıra tamamlandı → LED3 komutu gönder
            sendCommand(CMD_LED3, "LED3 YAK");
            seqState = 0;   // Sırayı sıfırla
            updateDisplay();
        } else {
            // Sıra hatalı → komut GÖNDERILMEZ, ekranda hata
            strlcpy(lineCmd,    "LED3 YAK",            sizeof(lineCmd));
            strlcpy(lineResult, "HATA: Sira yanlis!",  sizeof(lineResult));
            Serial.println(F("[HATA] BTN4: Once BTN1->BTN2->BTN3 sirasi gerekli!"));
            updateDisplay();
        }
    }

    // ── BTN5 – Slave Reset ───────────────────────────────────
    if (btnPressed(BTN5_PIN, 4)) {
        seqState = 0;
        slLed1 = slLed2 = slLed3 = slServo = false;
        bool ok = sendCommand(CMD_RESET, "SLAVE RESET");
        if (ok) {
            strlcpy(lineResult, "Slave resetlendi!", sizeof(lineResult));
        }
        updateDisplay();
    }

    delay(10);
}
