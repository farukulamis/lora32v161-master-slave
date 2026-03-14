/*
 * ============================================================
 *  LilyGO T3 V1.6.1  —  LoRa 868 MHz  —  SLAVE
 * ============================================================
 *  Protokol : CRC8 + ACK/NACK + özel sync word
 *
 *  LoRa pinleri (sabit – SX1276):
 *    SCK=5  MISO=19  MOSI=27  CS=18  RST=23  DIO0=26
 *
 *  OLED pinleri (SDA=21  SCL=22  RST=-1 !!!)
 *    NOT: GPIO16 kullanılmaz → sistem çökmesi!
 *
 *  Çıkış pinleri:
 *    LED1=GPIO13  LED2=GPIO14  LED3=GPIO12  SERVO=GPIO15
 *
 *  Davranış:
 *    - Güç geldiğinde LoRa'yı başlatır, master'dan komut bekler
 *    - Her komut için CRC + MAGIC doğrulaması yapılır
 *    - Doğrulanmış komut: LED/Servo kontrol → ACK + STATUS gönder
 *    - Bozuk paket: NACK gönder
 *    - LED durumları kalıcıdır (reset komutu veya güç kesilmesi hariç)
 *    - CMD_RESET: ACK gönder → ESP.restart()
 *
 *  Gerekli kütüphaneler (Arduino Library Manager):
 *    - LoRa by Sandeep Mistry
 *    - Adafruit SSD1306
 *    - Adafruit GFX Library
 *    - ESP32Servo
 * ============================================================
 */

#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <ESP32Servo.h>

// ─── LoRa Pinleri ───────────────────────────────────────────
#define LORA_SCK    5
#define LORA_MISO  19
#define LORA_MOSI  27
#define LORA_CS    18
#define LORA_RST   23
#define LORA_DIO0  26

// ─── LoRa RF Ayarları (Master ile TAMAMEN AYNI olmalı!) ─────
#define LORA_FREQ       868E6
#define LORA_SF         10
#define LORA_BW         125E3
#define LORA_CR         5
#define LORA_TX_POWER   17      // Slave için 17 dBm yeterli
#define LORA_SYNC_WORD  0xF3    // Master ile aynı sync word

// ─── OLED ────────────────────────────────────────────────────
#define SCREEN_W   128
#define SCREEN_H    64
#define OLED_ADDR  0x3C
#define OLED_SDA   21
#define OLED_SCL   22
// OLED RST = -1  (GPIO16 KULLANMA!)

// ─── Çıkış Pinleri ───────────────────────────────────────────
#define LED1_PIN   13
#define LED2_PIN   14
#define LED3_PIN   12
#define SERVO_PIN  15

// ─── Protokol Sabitleri ──────────────────────────────────────
#define MAGIC_H     0xAB
#define MAGIC_L     0xCD
#define PKT_ACK     0xAA
#define PKT_NACK    0x55

#define CMD_PING    0x00
#define CMD_LED1    0x01
#define CMD_LED2    0x02
#define CMD_SERVO   0x03
#define CMD_LED3    0x04
#define CMD_RESET   0x05

// Servo SG90 parametreleri
#define SERVO_MIN_US   500    // 0° için min darbe genişliği
#define SERVO_MAX_US  2400    // 180° için max darbe genişliği
#define SERVO_TARGET   70     // Hedef açı (derece)

// ─── Global Değişkenler ──────────────────────────────────────
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);  // RST=-1 !
Servo myServo;

// Çıkış durumları (kalıcı)
bool led1  = false;
bool led2  = false;
bool led3  = false;
bool servo = false;   // true = 70°, false = 0°

int  lastRssi    = 0;
uint8_t lastSeq  = 0;           // Son geçerli sekans numarası

// Ekran mesajı
char lastCmdStr[24] = "Bekleniyor...";

// ─── CRC8 (Dallas/Maxim, polinom 0x31) ───────────────────────
uint8_t crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
    }
    return crc;
}

// ─── Status Baytı Oluştur ─────────────────────────────────────
uint8_t getStatus() {
    uint8_t s = 0;
    if (led1)  s |= 0x01;
    if (led2)  s |= 0x02;
    if (led3)  s |= 0x04;
    if (servo) s |= 0x08;
    return s;
}

// ─── Ekran Güncelle ──────────────────────────────────────────
void updateDisplay(const char *cmdStr, bool ackSent) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);

    // ── Başlık ──
    display.setCursor(0, 0);
    display.print(F("SLAVE  868MHz"));
    display.setCursor(84, 0);
    display.print(lastRssi);
    display.print(F("dBm"));
    display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

    // ── Son Komut / Durum ──
    display.setCursor(0, 12);
    display.print(F("CMD: "));
    display.print(cmdStr);

    display.setCursor(0, 21);
    display.print(F("SNC: "));
    display.print(ackSent ? F("ACK gonderildi") : F("NACK gonderildi"));

    display.drawFastHLine(0, 31, 128, SSD1306_WHITE);

    // ── LED Durumları ──
    display.setCursor(0, 34);
    display.print(F("LED1:"));
    display.print(led1 ? F("ON ") : F("-- "));
    display.print(F("LED2:"));
    display.print(led2 ? F("ON ") : F("-- "));
    display.print(F("LED3:"));
    display.print(led3 ? F("ON") : F("--"));

    // ── Servo Durumu ──
    display.setCursor(0, 44);
    display.print(F("SERVO: "));
    display.print(servo ? F("70 derece") : F("0  derece"));

    display.drawFastHLine(0, 54, 128, SSD1306_WHITE);

    // ── Alt Bilgi ──
    display.setCursor(0, 56);
    display.print(F("SEQ:"));
    display.print(lastSeq);
    display.print(F("  RSSI:"));
    display.print(lastRssi);

    display.display();
}

// ─── LED Fiziksel Çıkışları Uygula ───────────────────────────
void applyLeds() {
    digitalWrite(LED1_PIN, led1 ? HIGH : LOW);
    digitalWrite(LED2_PIN, led2 ? HIGH : LOW);
    digitalWrite(LED3_PIN, led3 ? HIGH : LOW);
}

// ─── Servo Konum Ayarla ───────────────────────────────────────
void setServo(int angle) {
    myServo.write(angle);
    servo = (angle > 0);
}

// ─── ACK veya NACK Gönder ─────────────────────────────────────
// Paket: [MAGIC_H][MAGIC_L][SEQ][TYPE][STATUS][CRC8]
void sendAck(uint8_t seq, uint8_t type) {
    uint8_t pkt[6];
    pkt[0] = MAGIC_H;
    pkt[1] = MAGIC_L;
    pkt[2] = seq;
    pkt[3] = type;
    pkt[4] = getStatus();
    pkt[5] = crc8(pkt, 5);

    Serial.printf("[TX] %s SEQ=%u STATUS=0x%02X CRC=0x%02X\n",
                  (type == PKT_ACK) ? "ACK" : "NACK", seq, pkt[4], pkt[5]);

    LoRa.beginPacket();
    LoRa.write(pkt, 6);
    LoRa.endPacket();    // Blocking TX
    LoRa.receive();      // RX moduna geri dön
}

// ─── Tüm Durumları Sıfırla ───────────────────────────────────
void doReset() {
    led1 = led2 = led3 = false;
    servo = false;
    applyLeds();
    setServo(0);
    Serial.println(F("[RESET] Tum cikislar sifirlandi."));
}

// ─── Setup ───────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    Serial.println(F("\n=== LilyGO T3 V1.6.1 SLAVE BASLIYOR ==="));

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
    display.println(F("LilyGO T3 SLAVE"));
    display.println(F("868 MHz LoRa"));
    display.println(F("Baslatiliyor..."));
    display.display();
    delay(1200);

    // ─── LED Çıkış Pinleri ───
    pinMode(LED1_PIN, OUTPUT);
    pinMode(LED2_PIN, OUTPUT);
    pinMode(LED3_PIN, OUTPUT);
    applyLeds();   // Hepsi LOW

    // ─── Servo ───
    ESP32PWM::allocateTimer(0);          // Timer 0'ı servo'ya ayır
    myServo.setPeriodHertz(50);          // SG90 = 50 Hz
    myServo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
    myServo.write(0);                    // Başlangıç: 0°

    // ─── LoRa ───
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
    LoRa.enableCrc();    // Donanım CRC
    LoRa.receive();      // Dinlemeye başla

    Serial.printf("[OK] LoRa 868MHz | SF%d | BW%.0f | CR4/%d | SYNC=0x%02X\n",
                  LORA_SF, LORA_BW / 1000.0, LORA_CR, LORA_SYNC_WORD);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(F("LoRa 868MHz OK"));
    display.println(F("Master bekleniyor..."));
    display.display();
    delay(800);

    // İlk ekran
    updateDisplay("Bekleniyor...", true);
}

// ─── Loop ────────────────────────────────────────────────────
void loop() {
    int pktSize = LoRa.parsePacket();

    // Sadece 5 baytlık paketleri işle (komut paketi)
    if (pktSize != 5) {
        // Boyut yanlışsa tamponu boşalt, NACK gönderme (spam önlemi)
        if (pktSize > 0) {
            Serial.printf("[!] Yanlis paket boyutu: %d, atiliyor.\n", pktSize);
            while (LoRa.available()) LoRa.read();
        }
        delay(5);
        return;
    }

    // ─── Paketi Oku ──────────────────────────────────────────
    uint8_t buf[5];
    for (int i = 0; i < 5; i++) buf[i] = LoRa.read();
    lastRssi = LoRa.packetRssi();

    Serial.printf("[RX] %02X %02X SEQ=%u CMD=0x%02X CRC_recv=0x%02X RSSI=%d\n",
                  buf[0], buf[1], buf[2], buf[3], buf[4], lastRssi);

    // ─── Magic Doğrulama ─────────────────────────────────────
    if (buf[0] != MAGIC_H || buf[1] != MAGIC_L) {
        Serial.println(F("[!] Magic uyusmazligi → NACK"));
        sendAck(buf[2], PKT_NACK);
        updateDisplay("Magic HATASI", false);
        return;
    }

    // ─── CRC8 Doğrulama ──────────────────────────────────────
    uint8_t calcCrc = crc8(buf, 4);
    if (calcCrc != buf[4]) {
        Serial.printf("[!] CRC HATASI: hesaplanan=0x%02X, alinan=0x%02X\n",
                      calcCrc, buf[4]);
        sendAck(buf[2], PKT_NACK);
        updateDisplay("CRC HATASI", false);
        return;
    }

    uint8_t seq = buf[2];
    uint8_t cmd = buf[3];
    lastSeq = seq;

    Serial.printf("[OK] Gecerli paket: SEQ=%u CMD=0x%02X\n", seq, cmd);

    // ─── Komut İşle ──────────────────────────────────────────
    switch (cmd) {

        // ── PING ─────────────────────────────────────────────
        case CMD_PING:
            sendAck(seq, PKT_ACK);
            strlcpy(lastCmdStr, "PING (Master OK)", sizeof(lastCmdStr));
            Serial.println(F("[CMD] PING → ACK"));
            updateDisplay(lastCmdStr, true);
            break;

        // ── LED1 ─────────────────────────────────────────────
        case CMD_LED1:
            led1 = true;
            applyLeds();
            sendAck(seq, PKT_ACK);
            strlcpy(lastCmdStr, "LED1 YAKTI", sizeof(lastCmdStr));
            Serial.println(F("[CMD] LED1 ON → ACK"));
            updateDisplay(lastCmdStr, true);
            break;

        // ── LED2 ─────────────────────────────────────────────
        case CMD_LED2:
            led2 = true;
            applyLeds();
            sendAck(seq, PKT_ACK);
            strlcpy(lastCmdStr, "LED2 YAKTI", sizeof(lastCmdStr));
            Serial.println(F("[CMD] LED2 ON → ACK"));
            updateDisplay(lastCmdStr, true);
            break;

        // ── SERVO ────────────────────────────────────────────
        case CMD_SERVO:
            setServo(SERVO_TARGET);
            delay(600);          // SG90'ın 70°'ye ulaşması için bekle
            sendAck(seq, PKT_ACK);
            strlcpy(lastCmdStr, "SERVO 70 derece", sizeof(lastCmdStr));
            Serial.printf("[CMD] SERVO %d derece → ACK\n", SERVO_TARGET);
            updateDisplay(lastCmdStr, true);
            break;

        // ── LED3 ─────────────────────────────────────────────
        case CMD_LED3:
            led3 = true;
            applyLeds();
            sendAck(seq, PKT_ACK);
            strlcpy(lastCmdStr, "LED3 YAKTI", sizeof(lastCmdStr));
            Serial.println(F("[CMD] LED3 ON → ACK"));
            updateDisplay(lastCmdStr, true);
            break;

        // ── RESET ────────────────────────────────────────────
        case CMD_RESET:
            doReset();
            sendAck(seq, PKT_ACK);   // Reset'ten ÖNCE ACK gönder
            strlcpy(lastCmdStr, "RESET komutu", sizeof(lastCmdStr));
            Serial.println(F("[CMD] RESET → ACK → ESP.restart()"));
            updateDisplay(lastCmdStr, true);
            delay(300);              // ACK'ın iletilmesi için bekle
            ESP.restart();           // Slave'i yeniden başlat
            break;

        // ── Bilinmeyen Komut ─────────────────────────────────
        default:
            sendAck(seq, PKT_NACK);
            strlcpy(lastCmdStr, "Bilinmeyen CMD!", sizeof(lastCmdStr));
            Serial.printf("[!] Bilinmeyen komut: 0x%02X → NACK\n", cmd);
            updateDisplay(lastCmdStr, false);
            break;
    }
}
