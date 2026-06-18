#include <SPI.h>
#include <RF24.h>

#define FRAME_SIZE   32
#define RF_CE        9
#define RF_CSN       10
#define ERR_LED_PIN  2

// ─── PHASE-1 DIAGNOSTICS ───────────────────────────────────────────────────────
// WARNING: this Uno's USB Serial IS the binary downlink/uplink channel the WPF app
// speaks. ANY ASCII print here corrupts that binary stream and will itself cause
// "TX errors" / frame loss. So diagnostics are DISABLED by default (DEBUG 0).
// Enable (DEBUG 1) ONLY to debug the Uno in isolation via the Arduino Serial Monitor,
// with the WPF app DISCONNECTED. Never run WPF and DEBUG=1 at the same time.
#define DEBUG 0
unsigned long dlFramesSeen = 0;   // downlink frames PC->Uno with a valid footer
unsigned long dlRfOk       = 0;   // RF writes Uno->Pico that got an ACK
unsigned long dlRfFail     = 0;   // RF writes that failed all 3 retries
unsigned long upFrames     = 0;   // uplink frames Pico->Uno forwarded toward the PC

RF24 radio(RF_CE, RF_CSN);
const uint64_t pipeAddress = 0xE8E8F0F0E1LL;

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50); // Okuma blokajını önle
  pinMode(ERR_LED_PIN, OUTPUT);
  // RF24 başlatılamazsa pin 2'deki hata LED'ini yakıp söndürerek kullanıcıyı uyar.
  if (!radio.begin()) {
    Serial.println("HATA: Uno nRF modulunu bulamiyor! (SPI veya Guc hatasi)");
    while (1) {
      digitalWrite(ERR_LED_PIN, HIGH);
      delay(250);
      digitalWrite(ERR_LED_PIN, LOW);
      delay(250);
    }
  }
  Serial.println("BASARILI: Uno nRF modulu ile SPI uzerinden haberlesiyor.");

  radio.setAutoAck(true);
  radio.setRetries(5, 5); // HW retry bütçesi sınırlı: link kopuğunda loop'u kilitlemesin (~7.5ms)
  radio.enableAckPayload();
  radio.setPALevel(RF24_PA_LOW);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(76);

  radio.openWritingPipe(pipeAddress);
  radio.openReadingPipe(1, pipeAddress);
  radio.startListening(); // Default state: Listen for Pico uplink frames
}

void loop() {
  // 1. UPLINK: Pico -> Uno -> PC
  if (radio.available()) {
    uint8_t upFrame[FRAME_SIZE];
    radio.read(upFrame, FRAME_SIZE);
#if DEBUG
    upFrames++;                       // count only; do NOT inject binary into the ASCII debug stream
#else
    Serial.write(upFrame, FRAME_SIZE);
#endif
  }

  // 2. DOWNLINK WITH STREAM ALIGNMENT: PC -> Uno -> Pico
  while (Serial.available() > 0) {
    // If we don't have a synchronized frame yet, peek and verify header
    if (Serial.peek() != '<') {
      Serial.read(); // Discard corrupted noise byte
      continue;
    }

    // Once a valid header is confirmed at index 0, wait for the full frame
    if (Serial.available() >= FRAME_SIZE) {
      uint8_t downFrame[FRAME_SIZE];
      size_t got = Serial.readBytes(downFrame, FRAME_SIZE);

      // Tam 32 byte gelmediyse (timeout) tamponu boşalt ve sonraki paketi bekle
      if (got != FRAME_SIZE) {
        while (Serial.available() > 0) Serial.read();
        break;
      }

      // Re-verify footer structure as a secondary defensive guard
      if (downFrame[FRAME_SIZE - 1] == '$' || downFrame[FRAME_SIZE - 1] == '>') {
#if DEBUG
        dlFramesSeen++;
#endif
        radio.stopListening();

        // ACK tabanlı güvenilir gönderim: en fazla 3 deneme
        bool success = false;
        for (int i = 0; i < 3; i++) {
          if (radio.write(downFrame, FRAME_SIZE)) {
            success = true;
            break;
          }
          delay(1); // Tekrar deneme öncesi kısa bekleme
        }
        if (!success) radio.flush_tx(); // Prevent hardware channel blockages
#if DEBUG
        if (success) dlRfOk++; else dlRfFail++;   // diag: RF link health PC-frame -> Pico
#endif

        radio.txStandBy(); // Let hardware stabilize fully
        radio.startListening();
      }
    } else {
      break; // Wait for the remaining bytes of this frame to arrive in the buffer
    }
  }

#if DEBUG
  // Isolation-test only (WPF disconnected): is the Uno seeing PC frames and reaching the Pico?
  static unsigned long lastDiag = 0;
  if (millis() - lastDiag > 1000) {
    lastDiag = millis();
    Serial.print(F("[UNO] dlSeen=")); Serial.print(dlFramesSeen);
    Serial.print(F(" rfOk="));        Serial.print(dlRfOk);
    Serial.print(F(" rfFail="));      Serial.print(dlRfFail);
    Serial.print(F(" up="));          Serial.println(upFrames);
  }
#endif
}
