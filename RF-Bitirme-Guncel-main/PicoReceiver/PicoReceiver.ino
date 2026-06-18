#include <SPI.h>
#include <RF24.h>
#include <DHT.h>
#include <hardware/watchdog.h>
#include "pico/mutex.h"   // çekirdekler arası mutex

// ─── DHT11 (SICAKLIK / NEM) ───────────────────────────────────────────────────
#define DHT_PIN              22        // GP22 — DHT11 data pin (needs a 4.7k–10k pull-up to 3.3V)
#define DHT_TYPE             DHT11      // MUST be DHT11 (not DHT22) for this sensor
#define DHT_READ_INTERVAL_MS 2000      // DHT11 updates at ~0.5 Hz; 2000 ms is the safe minimum
#define DHT_FAIL_LIMIT       3         // consecutive failed reads before showing "T:HATA"
#define DHT_TEMP_MIN         (-10.0f)  // plausibility gate — reject physically impossible reads
#define DHT_TEMP_MAX         (60.0f)
#define DHT_HUM_MIN          (0.0f)
#define DHT_HUM_MAX          (100.0f)
DHT dht(DHT_PIN, DHT_TYPE);
unsigned long lastDHTTime = 0;

// ─── MQ-5 (GAZ) — ESTIMATED ppm FROM A CLEAN-AIR BASELINE ──────────────────────
// HARDWARE WARNING: the MQ-5 analog output (AO) can swing up to ~5V depending on the
// module and its load resistor. The RP2040 ADC is 3.3V MAX and is NOT 5V tolerant.
// A voltage divider (e.g. 10k/20k) on AO is MANDATORY if AO can exceed 3.3V; otherwise
// the ADC saturates (pins near max) and the Pico input can be damaged. This CANNOT be
// fixed in software -- it is a wiring requirement. The code below only DETECTS the fault.
//
// The MQ-5 is NOT factory ppm-calibrated, so what we show is an ESTIMATED ppm, not a lab
// value. Two estimation methods are provided, selected by MQ5_USE_CURVE_PPM:
//   0 = baseline-delta mapping (DEFAULT, robust on uncalibrated hardware): clean air ~0 ppm,
//       gas raises ppm linearly via MQ5_PPM_PER_DELTA.
//   1 = datasheet curve: ppm = MQ5_CURVE_A * pow(Rs/R0, MQ5_CURVE_B), with R0 taken in clean
//       air. Only meaningful AFTER you set a real divider ratio, load resistor and A/B curve.
#define MQ5_PIN                   26     // GP26 / ADC0 (valid RP2040 ADC pin)
#define MQ5_ADC_MAX               4095   // 12-bit ADC full scale
#define MQ5_ADC_VREF              3.3f   // RP2040 ADC reference (volts)
#define MQ5_SAMPLE_COUNT          16     // ADC samples averaged per reading (anti-jitter)
#define MQ5_READ_INTERVAL_MS      1000   // how often Core0 recomputes the average
#define MQ5_BASELINE_SAMPLE_COUNT 40     // clean-air baseline samples taken at startup
#define MQ5_WARMUP_MS             1500   // settling time discarded before the baseline is taken
#define MQ5_PINNED_HIGH           4000   // avg >= this for several reads => ADC saturated (divider!)
#define MQ5_PINNED_LOW            20     // avg <= this for several reads => floating / disconnected
#define MQ5_ALARM_UPLINK_MS       5000   // min spacing between 0x08 gas-alarm uplinks (anti-spam)

// ── ppm ESTIMATION TUNING (all easy to change) ──
#define MQ5_USE_CURVE_PPM         0      // 0 = baseline-delta mapping, 1 = datasheet Rs/R0 curve
#define MQ5_PPM_PER_DELTA         2.0f   // [method 0] ppm per ADC count above the clean-air baseline
#define MQ5_VCC                   5.0f   // [method 1] MQ-5 board supply feeding the Rs/RL network
#define MQ5_DIVIDER_RATIO         1.0f   // [method 1] AO divider ratio (Vadc/Vsensor). 1.0 = no divider.
                                         //            5V->3.3V divider ~0.66; equal 2-resistor halving 0.5.
#define MQ5_LOAD_RESISTANCE_KOHM  10.0f  // [method 1] module load resistor RL (kohm)
#define MQ5_CLEAN_AIR_RATIO       6.5f   // [method 1] MQ-5 datasheet Rs/R0 in clean air
#define MQ5_CURVE_A               1000.0f// [method 1] ppm = A*(Rs/R0)^B  -- CALIBRATE for your gas
#define MQ5_CURVE_B               (-2.0f)// [method 1] curve exponent     -- CALIBRATE for your gas
#define MQ5_MIN_PPM               0      // ppm clamp (floor)
#define MQ5_MAX_PPM               10000  // ppm clamp (ceiling; MQ-5 datasheet range)
#define MQ5_WARN_PPM              200    // estimated ppm for "RISKLI" (~delta 100 at PPM_PER_DELTA=2)
#define MQ5_ALARM_PPM             500    // estimated ppm for "ALARM"  (~delta 250)
#define MQ5_ALARM_CLEAR_PPM       400    // hysteresis: must fall below this to leave ALARM (~delta 200)
#define MQ5_LOW_RESPONSE_MIN      20     // delta above which the sensor is "responding" (noise floor)

// MQ-5 relative-state codes (shared Core0 -> Core1 for display)
#define GAS_SAFE     0
#define GAS_WARN     1
#define GAS_ALARM    2
#define GAS_ADC_MAX  3   // pinned high — wiring / voltage-divider / overvoltage fault
#define GAS_SENSORQ  4   // pinned low  — AO floating / disconnected / no common GND

unsigned long lastMQ5Time = 0;
int  mq5Baseline        = 0;   // clean-air reference captured at boot (Core0 owns)
int  mq5PinnedHighCount = 0;   // consecutive reads at/above MQ5_PINNED_HIGH (Core0)
int  mq5PinnedLowCount  = 0;   // consecutive reads at/below MQ5_PINNED_LOW  (Core0)
float mq5R0             = 0.0f;// clean-air reference resistance (curve method); set in calibrate
int  mq5MaxDelta        = 0;   // peak delta seen since boot (low-response diagnostic, Core0)
// Last computed MQ-5 intermediates (Core0-only; printed on the [MQ5] USB diagnostic line).
float gMq5AdcV = 0, gMq5SensorV = 0, gMq5Rs = 0, gMq5Ratio = 0;
int   gMq5Ppm  = 0;

// ─── RUNTIME-ADJUSTABLE TELEMETRY REFRESH RATE (set via WPF cmd 0x05) ───
volatile unsigned long statsRefreshInterval = 1000; // ms, default 1s — Core0 yazar, Core1 okur

// ─── (GP15 FREED) ───────────────────────────────────────────────────────────────
// GP15 previously drove an ACTIVE gas-alarm siren (the old "BUZZER_PIN"). The gas alarm now
// sounds on the GP21 PASSIVE buzzer through the central buzzer manager (below), so GP21 is the
// single buzzer signal pin. GP15 is no longer used by this sketch and is free for future use.

// ─── PASSIVE BUZZER (melody + gas-alarm, event-triggered, Core1, tone()) ────────────────────
// Passive buzzer SIGNAL is on Pico GP21 / physical pin 27. GP21 is the ONLY buzzer signal pin and
// is reserved for the buzzer ONLY (not DHT11, MQ-5, RF24, Nextion, or anything else).
// A PASSIVE buzzer is required: it is driven with tone()/noTone() to make real frequencies. An
// ACTIVE buzzer (built-in oscillator, HIGH/LOW only) will NOT play tones/melodies correctly.
//
// HARDWARE CURRENT / DRIVER (important):
//   For a small passive buzzer, direct GPIO drive may work at low current.
//   For louder sound or a buzzer module drawing more current, drive it with an NPN transistor
//   (e.g. 2N2222/BC547) or a logic-level MOSFET (e.g. 2N7000) — do NOT pull high current straight
//   from a Pico GPIO. Wiring: GP21 -> series resistor (~1k base / ~100R gate) -> transistor/MOSFET;
//   buzzer powered from a suitable supply; Pico GND and buzzer GND MUST be common. A typical piezo
//   passive buzzer is not inductive and needs no flyback diode (add one only for a coil/relay).
//   The Pico GPIO provides the SIGNAL only — do not overload it.
#define BUZZER_PIN 21          // GP21 / physical pin 27 — the ONLY buzzer signal pin
#define REST 0
#define NOTE_F5  698
#define NOTE_FS5 740
#define NOTE_GS5 831
#define NOTE_A5  880
#define NOTE_AS5 932
#define NOTE_C6  1047
#define NOTE_CS6 1109
#define NOTE_DS6 1245
#define NOTE_F6  1397

const int BUZZER_TEMPO = 96;

// Doorbell melody as (note, duration-divider) pairs: 4 = quarter, 8 = eighth, 16 = sixteenth.
const int KALABAK_MELODY[] = {
  NOTE_CS6, 8,  NOTE_CS6, 16, NOTE_C6, 16,
  NOTE_AS5, 8,  NOTE_AS5, 16, NOTE_GS5, 16,
  NOTE_FS5, 8,  NOTE_FS5, 16, NOTE_GS5, 16,
  NOTE_F5,  4,  REST,     8,
  NOTE_DS6, 16, NOTE_F6,  16, NOTE_DS6, 16, NOTE_F6, 16,
  NOTE_CS6, 8,  NOTE_C6,  8,  NOTE_AS5, 4,
  NOTE_CS6, 16, NOTE_C6,  16, NOTE_AS5, 16, NOTE_A5, 16,
  NOTE_AS5, 8,  REST,     8,  NOTE_F5,  8,
  NOTE_CS6, 16, NOTE_C6,  16, NOTE_CS6, 16, NOTE_AS5, 4
};
const int KALABAK_MELODY_LEN = sizeof(KALABAK_MELODY) / sizeof(KALABAK_MELODY[0]);

// ─── GAS-ALARM TONE PATTERN (loud, duty-cycled; tune these freely) ──────────────
// A two-tone "alternating siren" — attention-grabbing but NOT a continuous full-power tone.
// noTone() runs during every OFF gap so the duty cycle (~46%) keeps average current/power down.
// Loudness depends on the buzzer's resonant frequency — tune the *_HZ values to your buzzer's
// loudest point (often ~2-4 kHz). If it is still too quiet, add a transistor/MOSFET driver +
// supply (see the BUZZER_PIN note above); do NOT push more current through the GPIO.
#define GAS_ALARM_TONE1_HZ      2500   // first burst frequency (Hz)
#define GAS_ALARM_TONE2_HZ      3200   // second burst frequency (Hz)
#define GAS_ALARM_ON_MS         180    // tone-ON duration of each burst (ms)
#define GAS_ALARM_SHORT_OFF_MS  120    // silence between the two bursts (ms)
#define GAS_ALARM_LONG_OFF_MS   300    // silence after the pair, before repeating (ms)
// Duty cycle = (2*ON) / (2*ON + SHORT_OFF + LONG_OFF) = 360 / 780 ≈ 46% (kept below 50%).

// Nextion "b2" water/relief-request button. The touch protocol reports a numeric CompID, not
// the objname. WPF (MainWindow.xaml.cs) documents "Pico Nextion b0/b1/b2 buttons ... 0x01
// Saglik, 0x02 Kurtarma, 0x03 Erzak", and this sketch maps CompID 0x13(19) -> Erzak (the 3rd
// relief button). So b2 == CompID 0x13. A b2 PRESS chimes the buzzer ON TOP of the existing
// 0x07 relief uplink (which is left unchanged). If your HMI assigns b2 a different id, read the
// [NEXTOUCH] diagnostic line (it prints the CompID of the last touch) and change this value.
#define NX_B2_COMPID 0x13

#define FRAME_SIZE   32
#define TEXT_BUF     600

#define NX_TX        0
#define NX_RX        1
#define RF_CE        20
#define RF_CSN       17
#define RF_SCK       18
#define RF_MOSI      19
#define RF_MISO      16

// ─── NEXTION COMPONENT NAMES (single source of truth) ───
// Change these here if the HMI .txt component objids ever change.
#define NX_SIGNAL    "t1"   // signal / PDR  ("Sinyal: tx / rx")
#define NX_TERM      "t3"   // 4-row rolling message terminal
#define NX_GAS       "t5"   // gas line      ("G:0025ppm")
#define NX_TEMP      "t6"   // temp/humidity ("T:23.5C H:045%")

RF24 radio(RF_CE, RF_CSN);

const uint64_t pipeAddress = 0xE8E8F0F0E1LL;

uint8_t  frame[FRAME_SIZE];

char     textBuf[TEXT_BUF];
uint16_t textLen = 0;

char printQueue[TEXT_BUF] = "";
unsigned long lastScrollTime = 0;

unsigned long lastPacketTime = 0;
bool          connectionLost = false;
bool          hasFirstConnection = false; // Becomes true only when the first valid RF frame lands

// ─── 4-ROW ROLLING TERMINAL CONSOLE (Nextion t3, 28 chars/row) ───
char displayLines[4][33] = { "", "", "", "" };

// ─── WIRELESS PACKET COUNTER (PDR) STATS ───
unsigned long picoRxCount = 0;
unsigned long csharpTxCount = 0;
static uint8_t lastIncomingTxByte = 0;

// Duplicate-retransmit guard (Core0). A genuine nRF auto-ack retransmit repeats the exact
// (cmd, seq, rolling-counter) triplet; distinct WPF frames always differ in the counter.
uint8_t lastRxCmd = 0, lastRxSeq = 0, lastRxCtr = 0;
bool    haveLastFrame = false;

// ─── PHASE-1 DIAGNOSTICS (USB Serial only — SAFE; not part of RF or Nextion protocols) ───
// USB "Serial" is debug-only here; it is independent of Serial1(Nextion) and the RF link,
// so printing cannot corrupt either protocol. All printing happens on Core0 (see loop()).
// DHT is read on Core1, so its values are published here as 32-bit-atomic volatiles.
#define PICO_DEBUG 1                          // 1 = emit USB diagnostics, 0 = silent
unsigned long rfReadCount         = 0;        // total radio.read() pulls            (Core0)
unsigned long rxRejectHeader      = 0;        // frame[0] != '<'                     (Core0)
unsigned long rxRejectFooter      = 0;        // frame[31] not '>' / '$'             (Core0)
unsigned long rxRejectChecksum    = 0;        // XOR mismatch vs frame[30]           (Core0)
unsigned long textFramesAccepted  = 0;        // completed 0x01 text messages        (Core0)
unsigned long duplicateTextDropped = 0;       // exact retransmits dropped (cmd+seq+ctr) (Core0)
volatile unsigned long displayedMessages = 0; // messages pushed to the scroller     (Core1)
volatile unsigned long nextionWriteCount = 0; // nextionEnd() calls (Core1 writes, Core0 reads)
volatile int  sharedDhtTempI = -1000;         // last DHT temp as int (-1000 = NaN)  (Core1->Core0)
volatile int  sharedDhtHumI  = -1000;         // last DHT humidity as int (-1000=NaN)(Core1->Core0)

// ─── GAS ALARM STATE (Core0 owns it; it drives the GP21 buzzer via setGasAlarmBuzzerActive) ───
bool gasAlarmActive = false;

// ─── CENTRAL PASSIVE-BUZZER MANAGER STATE ──────────────────────────────────────
// ONE manager drives GP21 for all three triggers (Nextion b2 press, WPF message, MQ-5 gas alarm)
// with priority GAS_ALARM > MELODY > IDLE. All tone()/noTone() happen on Core1 (updateBuzzer and
// its helpers), so the buzzer hardware has a single owner. Player internals are written ONLY by
// Core1 (no write race). The volatile flags/counters give Core0's [BUZZER] diagnostic a coherent
// snapshot; gasBuzzerActive is the ONLY cross-core write (Core0 -> Core1) and is a single atomic
// word, so no mutex is needed.
enum BuzzerMode { BUZZER_IDLE = 0, BUZZER_MELODY = 1, BUZZER_GAS_ALARM = 2 };
volatile int           buzzerMode    = BUZZER_IDLE; // current mode (Core1 writes, Core0 reads)

volatile bool          buzzerPlaying = false;     // true while a MELODY is in progress (Core1)
volatile bool          buzzerPending = false;     // a melody is queued to play once when safe/idle
int                    melodyIndex   = 0;         // Core1-only: index into KALABAK_MELODY pairs
int                    notePhase     = 0;         // Core1-only: 0 idle, 1 tone-ON, 2 gap/silence
unsigned long          nextBuzzerEventMs = 0;     // Core1-only: millis() deadline for melody phase

int                    gasPhase      = 0;         // Core1-only: gas-alarm pattern phase (0..3)
unsigned long          nextGasEventMs = 0;        // Core1-only: millis() deadline for gas phase
volatile bool          gasBuzzerActive = false;   // Core0 sets on SAFE<->ALARM edges; Core1 reads

volatile unsigned long buzzerReqFromB2       = 0; // diag: triggers from Nextion b2 press
volatile unsigned long buzzerReqFromMessage  = 0; // diag: triggers from a completed WPF RF message
volatile unsigned long buzzerCompleted       = 0; // diag: melodies played fully to the end
volatile unsigned long buzzerIgnoredOrPending = 0;// diag: melody triggers deferred (gas active / busy)
volatile unsigned long gasBuzzerStartCount   = 0; // diag: SAFE -> ALARM transitions
volatile unsigned long gasBuzzerStopCount    = 0; // diag: ALARM -> SAFE transitions

// Mode name for the [BUZZER] diagnostic. Defined here (before loop()) so Core0 can use it.
const char* buzzerModeName(int m) {
  switch (m) {
    case BUZZER_MELODY:    return "MELODY";
    case BUZZER_GAS_ALARM: return "GAS";
    default:               return "IDLE";
  }
}

// Last Nextion touch event (Core1 writes in the touch parser; Core0 prints [NEXTOUCH]). Lets you
// confirm b2's CompID on real hardware: press b2 and read 'comp=' — it should equal NX_B2_COMPID.
volatile uint8_t       lastNexPage   = 0;
volatile uint8_t       lastNexComp   = 0;
volatile uint8_t       lastNexEvent  = 0;
volatile unsigned long nexTouchCount = 0;

// ─── INTER-CORE PAYLAŞIMLI DURUM ──────────────────────────────────────────────
// Core0 = RF + paket işleme + MQ5/alarm/siren.  Core1 = Serial1(Nextion) + DHT11.
// radio/SPI'ye SADECE Core0, Serial1/dht'ye SADECE Core1 dokunur.

// Core0 -> Core1 ekran komut posta kutusu (tek yazan/tek okuyan, 32-bit hizalı = atomik)
volatile bool    nxClearReq    = false;  // 0x03: temizle + sleep=0 + dim=100 (normale dön)
volatile bool    nxSleepReq    = false;  // 0xFF: temizle + sleep=1
volatile int8_t  nxDimReq      = -1;     // 0x04: -1 yok / 0 kapat / 100 aç
volatile int16_t nxPicReq      = -1;     // 0x02: -1 yok / 7..20 resim ID
volatile bool    nxConnLostMsg = false;  // bağlantı koptu satırını bas
volatile bool    nxReconnMsg   = false;  // yeniden bağlandı satırını bas

// Core0 hesaplar, Core1 ekrana basar
volatile int           sharedGasValue = 0;   // = averaged raw ADC (legacy field; NOT ppm)
volatile unsigned long sharedCsharpTx = 0;
volatile unsigned long sharedPicoRx   = 0;

// MQ-5 relative-mode state: Core0 computes, Core1 displays. 32-bit ints => atomic on RP2040.
volatile int sharedMq5Avg      = 0;
volatile int sharedMq5Baseline = 0;
volatile int sharedMq5Delta    = 0;
volatile int sharedMq5Ppm      = 0;   // ESTIMATED ppm (the value shown on Nextion t5)
volatile int sharedMq5Percent  = 0;   // 0..100, where 100 == MQ5_ALARM_PPM
volatile int sharedMq5State    = GAS_SAFE;

// DHT sağlığı: Core1 üretir, Core0 (0x09 self-test + diagnostics) okur
volatile bool sharedDhtOk = false;
volatile int  sharedDhtLastValidTI = -1000; // last VALIDATED temp (int, -1000 = none yet)
volatile int  sharedDhtLastValidHI = -1000; // last VALIDATED humidity (int, -1000 = none yet)
volatile unsigned long sharedDhtFailCount = 0; // total failed/implausible DHT reads

// Core0 -> Core1 metin teslimi (çok-byte => mutex korumalı)
mutex_t       textMutex;
char          inboundText[TEXT_BUF];
volatile bool inboundTextReady = false;

uint8_t calcChecksum(const uint8_t* f) {
  uint8_t c = 0;
  for (uint8_t i = 1; i <= 29; i++) c ^= f[i];
  return c;
}

// ─── RF GÖNDERİM YARDIMCILARI (SADECE CORE 0 — radio/SPI'ye tek çekirdek dokunur) ───
void rfSendReliable(uint8_t* f) {
  radio.stopListening();
  bool ok = false;
  for (int i = 0; i < 3; i++) { if (radio.write(f, FRAME_SIZE)) { ok = true; break; } delay(1); }
  if (!ok) radio.flush_tx();
  radio.txStandBy(); // Drain TX FIFO over the air before flipping CE for RX
  radio.startListening();
}

void sendEmergencyFrame(uint8_t type) {
  uint8_t t[32]; memset(t, 0, sizeof(t));
  t[0] = '<'; t[1] = 0x07; t[2] = 0; t[3] = type;
  uint8_t cs = 0; for (uint8_t i = 1; i <= 29; i++) cs ^= t[i];
  t[30] = cs; t[31] = '$';
  rfSendReliable(t);
}

// 0x08 gas alarm uplink. frame[3..4] = 16-bit ESTIMATED ppm (clamped to MQ5_MAX_PPM, so it
// always fits in 16 bits). Caller rate-limits this; do not call it every loop.
void sendGasAlarm(int level) {
  uint8_t a[32]; memset(a, 0, sizeof(a));
  a[0] = '<'; a[1] = 0x08; a[3] = (level >> 8) & 0xFF; a[4] = level & 0xFF;
  uint8_t cs = 0; for (uint8_t i = 1; i <= 29; i++) cs ^= a[i];
  a[30] = cs; a[31] = '$';
  rfSendReliable(a);
}

void nextionEnd() {
  Serial1.write(0xFF);
  Serial1.write(0xFF);
  Serial1.write(0xFF);
#if PICO_DEBUG
  nextionWriteCount++;   // Core1-only counter: how many Nextion command groups were emitted
#endif
}

// ─── SINGLE NEXTION TEXT-WRITE PATH (CORE 1 ONLY) ──────────────────────────────
// Every "<comp>.txt=..." write goes through here so quoting + 0xFF,0xFF,0xFF
// termination + the write counter can never be forgotten, and so command bytes
// from different fields can never interleave (only Core1 calls Nextion). `value`
// is expected to already be Nextion-safe ASCII (no embedded '"', '\\', or 0xFF).
void nxSetText(const char* comp, const char* value) {
  Serial1.print(comp);
  Serial1.print(".txt=\"");
  Serial1.print(value);
  Serial1.print("\"");
  nextionEnd();
}

const char* mq5StateName(int s) {
  switch (s) {
    case GAS_SAFE:    return "SAFE";
    case GAS_WARN:    return "WARN";
    case GAS_ALARM:   return "ALARM";
    case GAS_ADC_MAX: return "ADC_MAX";
    case GAS_SENSORQ: return "SENSOR?";
    default:          return "?";
  }
}

// ─── MQ-5 ADC HELPERS (CORE 0 ONLY — only Core0 touches the ADC) ───────────────
int mq5SampleAveraged() {
  long sum = 0;
  for (uint8_t i = 0; i < MQ5_SAMPLE_COUNT; i++) sum += analogRead(MQ5_PIN);
  return (int)(sum / MQ5_SAMPLE_COUNT);
}

// Capture a clean-air reference at boot. NOTE: the MQ-5 heater needs minutes to fully
// stabilize; for an accurate baseline keep the sensor powered in clean air for a few
// minutes, then reset the Pico. Called from setup() BEFORE the watchdog is armed.
void mq5CalibrateBaseline() {
  unsigned long start = millis();
  while (millis() - start < MQ5_WARMUP_MS) { (void)analogRead(MQ5_PIN); delay(5); }
  long sum = 0;
  for (int i = 0; i < MQ5_BASELINE_SAMPLE_COUNT; i++) { sum += analogRead(MQ5_PIN); delay(10); }
  mq5Baseline = (int)(sum / MQ5_BASELINE_SAMPLE_COUNT);
  sharedMq5Baseline = mq5Baseline;
  Serial.print("[MQ5] clean-air baseline = "); Serial.println(mq5Baseline);

  // Curve-method reference: derive R0 from the clean-air baseline. Only meaningful when a
  // real divider ratio + load resistor are set; harmless (computed, unused) for method 0.
  float baseV = ((float)mq5Baseline * MQ5_ADC_VREF / (float)MQ5_ADC_MAX) / MQ5_DIVIDER_RATIO;
  if (baseV < 0.001f) baseV = 0.001f;
  float rsAir = (MQ5_VCC - baseV) / baseV * MQ5_LOAD_RESISTANCE_KOHM;
  if (rsAir < 0) rsAir = 0;
  mq5R0 = (MQ5_CLEAN_AIR_RATIO > 0.0001f) ? (rsAir / MQ5_CLEAN_AIR_RATIO) : rsAir;
  Serial.print("[MQ5] R0(kohm) = "); Serial.println(mq5R0, 3);
}

// Convert an averaged 12-bit ADC reading into an ESTIMATED ppm. Core0-only (touches ADC-
// derived globals). Fills the g* diagnostic intermediates and clamps to MQ5_MIN/MAX_PPM.
int mq5EstimatePpm(int avg) {
  float adcV    = (float)avg * MQ5_ADC_VREF / (float)MQ5_ADC_MAX; // volts at the ADC pin
  float sensorV = adcV / MQ5_DIVIDER_RATIO;                       // reconstructed AO volts
  gMq5AdcV = adcV; gMq5SensorV = sensorV;

  long ppm;
#if MQ5_USE_CURVE_PPM
  // ── Method 1: datasheet Rs/R0 curve. Rs = (Vcc - Vout)/Vout * RL. ──
  float sv = sensorV; if (sv < 0.001f) sv = 0.001f;
  float rs = (MQ5_VCC - sv) / sv * MQ5_LOAD_RESISTANCE_KOHM;
  if (rs < 0) rs = 0;
  float ratio = (mq5R0 > 0.0001f) ? (rs / mq5R0) : 0.0f;
  gMq5Rs = rs; gMq5Ratio = ratio;
  ppm = (ratio > 0.0001f) ? (long)(MQ5_CURVE_A * pow(ratio, MQ5_CURVE_B)) : 0;
#else
  // ── Method 0 (default): linear baseline-delta mapping. Clean air ~0 ppm. ──
  int delta = avg - mq5Baseline; if (delta < 0) delta = 0;
  gMq5Rs = 0; gMq5Ratio = 0;
  ppm = (long)(delta * MQ5_PPM_PER_DELTA);
#endif
  if (ppm < MQ5_MIN_PPM) ppm = MQ5_MIN_PPM;
  if (ppm > MQ5_MAX_PPM) ppm = MQ5_MAX_PPM;
  gMq5Ppm = (int)ppm;
  return (int)ppm;
}

void appendText() {
  for (uint8_t i = 3; i <= 28; i++) { // i==29 reserved for the rolling TX counter byte
    uint8_t c = frame[i];
    if (c == 0) break;
    // Nextion-injection guard (defense-in-depth; WPF already sanitizes): keep the
    // t3.txt="..." command and its 0xFF terminator from being broken by payload bytes.
    if (c == '"')       c = '\'';
    else if (c == '\\') c = '/';
    else if (c == 0xFF || c < 0x20) continue; // drop control / terminator bytes
    if (textLen < TEXT_BUF - 1) textBuf[textLen++] = (char)c;
  }
}

void updateNextionTerminal() {
  Serial1.print(NX_TERM ".txt=\"");
  Serial1.print(displayLines[0]);
  Serial1.print("\\r");
  Serial1.print(displayLines[1]);
  Serial1.print("\\r");
  Serial1.print(displayLines[2]);
  Serial1.print("\\r");
  Serial1.print(displayLines[3]);
  Serial1.print("\"");
  nextionEnd();
}

void shiftTerminalLine(const char* srcLine) {
  // Cascade-shift older rows upward (0<-1<-2<-3) — buffer only, no Serial1 redraw
  strncpy(displayLines[0], displayLines[1], 32); displayLines[0][32] = '\0';
  strncpy(displayLines[1], displayLines[2], 32); displayLines[1][32] = '\0';
  strncpy(displayLines[2], displayLines[3], 32); displayLines[2][32] = '\0';
  // Write new chunk into row 3, force-capped at 32 chars
  strncpy(displayLines[3], srcLine, 32);
  displayLines[3][32] = '\0';
}

void pushTerminalLine(const char* srcLine) {
  shiftTerminalLine(srcLine);
  updateNextionTerminal();
}

// Görüntü belleğini (4 satır + scroller kuyruğu) sıfırla — SADECE CORE 1 çağırır.
// CLEAR/INTERRUPT/CONNECTION-LOST sonrası eski metnin ekrana geri sızmasını engeller.
// NOT: textBuf/textLen Core0'a aittir; onun sıfırlaması dispatch() içinde yapılır.
void clearDisplay() {
  for (uint8_t i = 0; i < 4; i++) displayLines[i][0] = '\0';
  printQueue[0] = '\0';
}

// ─── PAKET YÖNLENDİRİCİ (SADECE CORE 0) — Serial1'e ASLA DOKUNMAZ ───
// Ekran komutları posta kutusuna yazılır; Core1 (loop1) bunları Nextion'a basar.
void dispatch() {
  switch (frame[1]) {
    case 0x00: {
      // Hardware status request from C# → assemble protocol-compliant reply frame
      uint8_t reply[32];
      memset(reply, 0, sizeof(reply));
      reply[0] = '<';
      reply[1] = 0x00;                              // Status response command
      reply[2] = 0x01;                              // Pico health = OK
      reply[3] = connectionLost ? 0x00 : 0x01;     // RF link status
      reply[4] = radio.getARC();                    // RF auto-retry count (link quality)
      uint8_t cs = 0;
      for (uint8_t i = 1; i <= 29; i++) cs ^= reply[i];
      reply[30] = cs;
      reply[31] = '$';
      rfSendReliable(reply);
      break;
    }

    case 0x09: {
      // Deep self-test: DHT artık Core1'de → sağlığı paylaşılan bayraktan al; MQ5 Core0'da
      uint8_t reply[32];
      memset(reply, 0, sizeof(reply));
      reply[0] = '<';
      reply[1] = 0x09;                              // Self-test response command
      reply[2] = sharedDhtOk ? 0x01 : 0x00;        // DHT durumu (Core1 üretir)

      // MQ5 health: OK unless the averaged reading is pinned high (saturated/overvoltage)
      // or low (floating/disconnected) — i.e. a wiring fault, not a gas level.
      reply[3] = (sharedMq5State != GAS_ADC_MAX && sharedMq5State != GAS_SENSORQ) ? 0x01 : 0x00;

      uint8_t cs = 0;
      for (uint8_t i = 1; i <= 29; i++) cs ^= reply[i];
      reply[30] = cs;
      reply[31] = '$';
      rfSendReliable(reply);
      break;
    }

    case 0x01:
      if (frame[2] == 0) {
        textLen = 0; // Guard against multi-packet frame drops corrupting buffer index
      }
      appendText();                                 // textBuf/textLen Core0'a ait
      if (frame[31] == '$') {
        textBuf[textLen] = '\0';
        textFramesAccepted++;                       // diag: a full text message completed
        Serial.println(textBuf);                    // USB debug — Core0
        // Tamamlanan mesajı Core1'e teslim et (printQueue/scroller Core1'de)
        mutex_enter_blocking(&textMutex);
        if (!inboundTextReady) {
          strncpy(inboundText, textBuf, TEXT_BUF - 1);
          inboundText[TEXT_BUF - 1] = '\0';
          inboundTextReady = true;
        }
        mutex_exit(&textMutex);
        textLen = 0;
      }
      break;

    case 0x02: {
      uint8_t picId = frame[3];
      if (picId >= 7 && picId <= 20) nxPicReq = picId; // Core1 p7.pic basacak
      break;
    }

    case 0x03:
      textLen = 0;            // Core0'ın metin tamponunu sıfırla
      nxClearReq = true;      // Core1: temizle + sleep=0 + dim=100 (normale dön)
      break;

    case 0x04:
      nxDimReq = frame[3] ? 100 : 0; // Core1 dim uygulayacak
      break;

    case 0x05: {
      // UI refresh-rate downlink. frame[3..4] = 16-bit interval in ms.
      unsigned long newInterval = ((unsigned long)frame[3] << 8) | frame[4];
      if (newInterval < 200)   newInterval = 200;    // floor (protect UART/RF)
      if (newInterval > 10000) newInterval = 10000;  // ceiling
      statsRefreshInterval = newInterval;
      break;
    }

    case 0x06: {
      // Active module mask downlink. frame[3] bit0..bit3 = Module 1..4 enable flags.
      uint8_t moduleMask = frame[3];
      (void)moduleMask; // LED kontrolü RX blink göstergesine devredildi
      break;
    }

    case 0xFF:
      textLen = 0;            // Core0'ın metin tamponunu sıfırla
      nxSleepReq = true;      // Core1: temizle + sleep=1
      break;

    default:
      break;
  }
}

// ══════════════════════════════════════════════════════════════════════════════
// CORE 0 — RF dinleme + paket işleme + MQ5/gaz alarmı/siren + watchdog
// radio/SPI'ye SADECE bu çekirdek dokunur. Serial1/DHT yok.
// ══════════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);

  mutex_init(&textMutex); // Core0↔Core1 metin teslim kilidi

  SPI.setSCK(RF_SCK);
  SPI.setTX(RF_MOSI);
  SPI.setRX(RF_MISO);
  SPI.begin();

  radio.begin();
  radio.setAutoAck(true);
  radio.setRetries(5, 5); // HW retry bütçesi sınırlı: link kopuğunda loop'u kilitlemesin (~7.5ms)
  radio.enableAckPayload();

  delay(50);
  if (radio.isChipConnected()) {
      Serial.println("PICO - nRF Baglantisi: BASARILI");
  } else {
      Serial.println("PICO - nRF Baglantisi: HATA! (Kablolari veya 3.3V gucunu kontrol et)");
  }

  radio.setPALevel(RF24_PA_LOW);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(76);
  radio.openWritingPipe(pipeAddress);
  radio.openReadingPipe(1, pipeAddress);
  radio.startListening();

  analogReadResolution(12); // MQ5 için 12-bit ADC (0..4095)
  pinMode(MQ5_PIN, INPUT);
  // NOTE: the old GP15 active siren was retired — the gas-alarm sound now plays on the GP21
  // passive buzzer via the central buzzer manager on Core1 (GP21 is initialised in setup1, which
  // owns tone()/noTone()). MQ-5 code here only sets the gas-alarm flag; it never drives a buzzer.

  // Clean-air baseline for the MQ-5 (takes ~2s). Done here while the watchdog is still
  // disabled so the warm-up/sampling delays cannot trip an 8s reset.
  mq5CalibrateBaseline();

  // İşlemci kilitlenmelerine karşı 8 saniyelik donanımsal watchdog (Core0 besler)
  watchdog_enable(8000, 1);
}

void loop() {
  static unsigned long lastBeat = 0;
  if(millis() - lastBeat > 2000) {
    lastBeat = millis();
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
  }

  watchdog_update(); // Donanımsal watchdog'u besle (8s içinde reset olmasını engelle)

#if PICO_DEBUG
  // ─── PHASE-1 DIAGNOSTIC DUMP (Core0, every 2s, USB Serial @115200) ───
  // Open the Arduino IDE / any terminal on the Pico's USB COM port to watch these.
  static unsigned long lastDiagTime = 0;
  if (millis() - lastDiagTime > 2000) {
    lastDiagTime = millis();
    // Line 1 — RF / link health
    Serial.print("[DIAG] rfRead=");   Serial.print(rfReadCount);
    Serial.print(" valid=");          Serial.print(picoRxCount);
    Serial.print(" rejHdr=");         Serial.print(rxRejectHeader);
    Serial.print(" rejFtr=");         Serial.print(rxRejectFooter);
    Serial.print(" rejCsum=");        Serial.print(rxRejectChecksum);
    Serial.print(" txtOk=");          Serial.print(textFramesAccepted);
    Serial.print(" dup=");            Serial.print(duplicateTextDropped);
    Serial.print(" disp=");           Serial.print(displayedMessages);
    Serial.print(" | nxWrites=");     Serial.print(nextionWriteCount);
    Serial.print(" | csTx=");         Serial.print(csharpTxCount);
    Serial.print(" connLost=");       Serial.println(connectionLost ? 1 : 0);
    // Line 2 — MQ-5 (12-bit ADC 0..4095; ppm is ESTIMATED — see MQ5_USE_CURVE_PPM)
    Serial.print("[MQ5] pin=");       Serial.print(MQ5_PIN);
    Serial.print(" raw=");            Serial.print(analogRead(MQ5_PIN));
    Serial.print(" avg=");            Serial.print(sharedMq5Avg);
    Serial.print(" adcV=");           Serial.print(gMq5AdcV, 3);
    Serial.print(" sensV=");          Serial.print(gMq5SensorV, 3);
    Serial.print(" base=");           Serial.print(sharedMq5Baseline);
    Serial.print(" R0=");             Serial.print(mq5R0, 2);
    Serial.print(" Rs/R0=");          Serial.print(gMq5Ratio, 3);
    Serial.print(" ppm=");            Serial.print(sharedMq5Ppm);
    Serial.print(" delta=");          Serial.print(sharedMq5Delta);
    Serial.print(" maxD=");           Serial.print(mq5MaxDelta);
    Serial.print(" state=");          Serial.print(mq5StateName(sharedMq5State));
    Serial.print(" alarm=");          Serial.print(gasAlarmActive ? 1 : 0);
    Serial.print(" warn/alarmPpm=");  Serial.print(MQ5_WARN_PPM);
    Serial.print("/");                Serial.println(MQ5_ALARM_PPM);
    // Line 3 — DHT11
    Serial.print("[DHT] pin=");       Serial.print(DHT_PIN);
    Serial.print(" ok=");             Serial.print(sharedDhtOk ? 1 : 0);
    Serial.print(" rawT=");           Serial.print(sharedDhtTempI);       // -1000 = NaN
    Serial.print(" rawH=");           Serial.print(sharedDhtHumI);        // -1000 = NaN
    Serial.print(" lastT=");          Serial.print(sharedDhtLastValidTI); // -1000 = none yet
    Serial.print(" lastH=");          Serial.print(sharedDhtLastValidHI);
    Serial.print(" fails=");          Serial.println(sharedDhtFailCount);
    // Line 4 — central buzzer (GP21). Player runs on Core1; gas flag set by Core0. Volatile snapshot.
    Serial.print("[BUZZER] pin=GP");  Serial.print(BUZZER_PIN);
    Serial.print(" mode=");           Serial.print(buzzerModeName(buzzerMode));
    Serial.print(" gas=");            Serial.print(gasBuzzerActive ? 1 : 0);
    Serial.print(" ppm=");            Serial.print(sharedMq5Ppm);
    Serial.print(" alarm=");          Serial.print(MQ5_ALARM_PPM);
    Serial.print(" clear=");          Serial.print(MQ5_ALARM_CLEAR_PPM);
    Serial.print(" starts=");         Serial.print(gasBuzzerStartCount);
    Serial.print(" stops=");          Serial.print(gasBuzzerStopCount);
    Serial.print(" playing=");        Serial.print(buzzerPlaying ? 1 : 0);
    Serial.print(" pendingMelody=");  Serial.print(buzzerPending ? 1 : 0);
    Serial.print(" b2=");             Serial.print(buzzerReqFromB2);
    Serial.print(" msg=");            Serial.println(buzzerReqFromMessage);
    // Line 5 — last Nextion touch (press b2; 'comp' should equal NX_B2_COMPID=0x13/19, evt 1=press).
    Serial.print("[NEXTOUCH] count="); Serial.print(nexTouchCount);
    Serial.print(" page=");           Serial.print(lastNexPage);
    Serial.print(" comp=");           Serial.print(lastNexComp);
    Serial.print(" evt=");            Serial.println(lastNexEvent);
  }
#endif

  // ─── CORE 1'DEN ACİL BUTON SİNYALİ -> RF GÖNDER (radio yalnızca Core0) ───
  while (rp2040.fifo.available()) {
    uint32_t emergencyType = rp2040.fifo.pop();
    if (emergencyType >= 1 && emergencyType <= 3) sendEmergencyFrame((uint8_t)emergencyType);
  }

  // ─── RF ALIM + PAKET İŞLEME ───
  if (radio.available()) {
    radio.read(frame, FRAME_SIZE);
    rfReadCount++;                               // diag: every frame pulled off the radio

    // Same acceptance rule as before, but split so each rejection reason is countable.
    bool hdrOk = (frame[0] == '<');
    bool ftrOk = (frame[31] == '>' || frame[31] == '$');
    bool csOk  = (calcChecksum(frame) == frame[30]);
    if      (!hdrOk) rxRejectHeader++;
    else if (!ftrOk) rxRejectFooter++;
    else if (!csOk)  rxRejectChecksum++;

    bool valid = hdrOk && ftrOk && csOk;
    if (valid) {
      // ─── DUPLICATE-RETRANSMIT GUARD ───
      // Drop an exact repeat of the previous frame so a re-delivered packet can never
      // append the same text line twice (Task 4). Distinct frames differ in frame[29].
      bool dup = haveLastFrame && frame[1] == lastRxCmd &&
                 frame[2] == lastRxSeq && frame[29] == lastRxCtr;
      lastRxCmd = frame[1]; lastRxSeq = frame[2]; lastRxCtr = frame[29]; haveLastFrame = true;

      if (dup) {
        duplicateTextDropped++;
        lastPacketTime = millis();   // a retransmit still proves the link is alive
      } else {
        hasFirstConnection = true; // Initialize the watchdog lifetime map

        // Reconstruct C#'s 32-bit TX total from the 8-bit rolling counter in frame[29]
        picoRxCount++;
        uint8_t currentTxByte = frame[29];
        uint8_t prevTxByte = lastIncomingTxByte; // snapshot before overwrite for restart detection
        if (picoRxCount == 1) {
          csharpTxCount = currentTxByte;
        } else {
          uint8_t delta = currentTxByte - prevTxByte;
          csharpTxCount += delta;
        }
        lastIncomingTxByte = currentTxByte;

        dispatch();
        lastPacketTime = millis();
        sharedPicoRx = picoRxCount; sharedCsharpTx = csharpTxCount; // Core1 t1 için yayınla
        if (connectionLost) {
          connectionLost = false;
          // Smart session detector: only reset counters if C#'s counter actually went
          // backwards (app restarted from zero). prevTxByte = value seen before this frame.
          if (currentTxByte < prevTxByte) {
            picoRxCount = 1;
            csharpTxCount = currentTxByte;
            lastIncomingTxByte = currentTxByte;
          }
          // Pure RF range drop: leave counters intact — the tracking logic above already
          // folded this frame's delta in correctly.
          nxReconnMsg = true; // Core1 "[SYSTEM RECONNECTED]" satırını basacak
        }
      }
    }
  }

  if (hasFirstConnection && (millis() - lastPacketTime > 5000)) {
    if (!connectionLost) {
      connectionLost = true;
      haveLastFrame = false; // forget last frame so the post-reconnect frame isn't seen as a dup
      nxConnLostMsg = true;   // Core1: temizle + "[CONNECTION LOST ERROR]" bas
    }
  }

  // ─── MQ-5: AVERAGE -> ESTIMATED ppm -> STATE (Core0, non-blocking) ───
  if (millis() - lastMQ5Time > MQ5_READ_INTERVAL_MS) {
    lastMQ5Time = millis();

    int avg = mq5SampleAveraged();
    int ppm = mq5EstimatePpm(avg);                          // fills g* diagnostics + clamps
    int delta = avg - mq5Baseline; if (delta < 0) delta = 0;
    if (delta > mq5MaxDelta) mq5MaxDelta = delta;           // peak response (diagnostic)
    int percent = (int)((long)ppm * 100 / MQ5_ALARM_PPM);   // 100% == alarm threshold
    if (percent < 0)   percent = 0;
    if (percent > 100) percent = 100;

    // Wiring/health detection over several consecutive reads (NOT a gas level).
    mq5PinnedHighCount = (avg >= MQ5_PINNED_HIGH) ? mq5PinnedHighCount + 1 : 0;
    mq5PinnedLowCount  = (avg <= MQ5_PINNED_LOW)  ? mq5PinnedLowCount  + 1 : 0;

    int state;
    if (mq5PinnedHighCount >= 3) {
      state = GAS_ADC_MAX;
#if PICO_DEBUG
      Serial.println("[MQ5][WARN] ADC pinned near max: check voltage divider / wiring / overvoltage");
#endif
    } else if (mq5PinnedLowCount >= 3) {
      state = GAS_SENSORQ;
#if PICO_DEBUG
      Serial.println("[MQ5][WARN] ADC near zero: AO disconnected / floating? check wiring + common GND");
#endif
    } else {
      // ppm-threshold state machine WITH hysteresis (kills ALARM chatter at the edge).
      if (gasAlarmActive) {
        state = (ppm >= MQ5_ALARM_CLEAR_PPM) ? GAS_ALARM
              : (ppm >= MQ5_WARN_PPM ? GAS_WARN : GAS_SAFE);
      } else {
        state = (ppm >= MQ5_ALARM_PPM) ? GAS_ALARM
              : (ppm >= MQ5_WARN_PPM ? GAS_WARN : GAS_SAFE);
      }
#if PICO_DEBUG
      // "Lighter only nudges it": a real but weak response that never reaches WARN.
      static unsigned long lastLowRespLog = 0;
      if (delta > MQ5_LOW_RESPONSE_MIN && ppm < MQ5_WARN_PPM &&
          millis() - lastLowRespLog > 10000) {
        lastLowRespLog = millis();
        Serial.println("[MQ5][WARN] LOW RESPONSE - CHECK AO PIN / SENSOR WARMUP / WIRING");
      }
#endif
    }

    // Publish to Core1 for display.
    sharedMq5Avg = avg;  sharedMq5Baseline = mq5Baseline;
    sharedMq5Delta = delta;  sharedMq5Ppm = ppm;  sharedMq5Percent = percent;  sharedMq5State = state;
    sharedGasValue = avg;  // legacy field carries the averaged raw ADC (diagnostic only)

    // ─── ALARM: gas-alarm BUZZER (via central manager) + RATE-LIMITED 0x08 uplink ───
    // MQ-5 code only sets the gas-alarm FLAG on SAFE<->ALARM edges; the GP21 buzzer manager on
    // Core1 produces the actual sound (no tone()/noTone() here, no blocking). Hysteresis already
    // lives in 'state' above: alarm turns ON at MQ5_ALARM_PPM and stays on until ppm drops below
    // MQ5_ALARM_CLEAR_PPM. The 0x08 uplink keeps its own cooldown, but the buzzer stays on the
    // whole time the alarm persists (the manager loops the pattern while gasBuzzerActive is true).
    if (state == GAS_ALARM) {
      static unsigned long lastAlarmUplink = 0;
      if (!gasAlarmActive || (millis() - lastAlarmUplink > MQ5_ALARM_UPLINK_MS)) {
        lastAlarmUplink = millis();
        sendGasAlarm(ppm);  // uplink the ESTIMATED ppm (alarm is ppm-based now)
      }
      if (!gasAlarmActive) setGasAlarmBuzzerActive(true);   // SAFE -> ALARM edge: start the buzzer
      gasAlarmActive = true;
    } else if (gasAlarmActive) {
      gasAlarmActive = false;
      setGasAlarmBuzzerActive(false);                       // ALARM -> SAFE edge: stop the buzzer
    }
  }

  // (The old GP15 siren oscillator was removed. The gas-alarm sound is now produced by the GP21
  //  passive buzzer in the central manager on Core1 — see updateBuzzer()/updateGasAlarmStep().
  //  Core0 only flips the gasBuzzerActive flag on SAFE<->ALARM edges, above.)
}

// ─── CENTRAL PASSIVE-BUZZER MANAGER (tone()/noTone() live ONLY here) ────────────
// Non-blocking millis() state machines (melody + gas-alarm). Each updateBuzzer() call advances
// AT MOST one phase step and returns, so it NEVER blocks RF, MQ-5, DHT11, Nextion, the scroller,
// or the watchdog. The tone()/noTone()-calling functions all run on Core1 (single hardware owner,
// no cross-core race). setGasAlarmBuzzerActive() is the Core0-facing flag setter — it touches no
// hardware. NOTHING here writes Nextion (Serial1) or reads sensors.

// Convert a note-length divider (4 = quarter, 8 = eighth, 16 = sixteenth ...) into milliseconds.
unsigned long buzzerNoteDurationMs(int divider) {
  long wholenote = (60000L * 4) / BUZZER_TEMPO;            // 2500 ms at tempo 96
  long d = (divider > 0) ? (wholenote / divider) : wholenote;
  return (d < 1) ? 1UL : (unsigned long)d;
}

// Begin the note at the current melodyIndex: start its tone (or stay silent for a REST) and arm
// the deadline for the next phase step. 'now' = caller's millis() snapshot.
void buzzerBeginCurrentNote(unsigned long now) {
  int note = KALABAK_MELODY[melodyIndex];
  unsigned long dur = buzzerNoteDurationMs(KALABAK_MELODY[melodyIndex + 1]);
  if (note == REST) {
    noTone(BUZZER_PIN);                              // REST = silence for the full note length
    nextBuzzerEventMs = now + dur;
    notePhase = 2;                                   // a "gap" whose expiry advances to next note
  } else {
    tone(BUZZER_PIN, (unsigned int)note);            // tone ON for 35% of the note...
    nextBuzzerEventMs = now + (dur * 35UL) / 100UL;
    notePhase = 1;
  }
}

// (Re)start the melody from the beginning (Core1). Caller must ensure no gas alarm is active.
void startBuzzerMelody() {
  melodyIndex   = 0;
  buzzerPending = false;
  buzzerPlaying = true;
  buzzerBeginCurrentNote(millis());
}

// Advance the MELODY state machine one step. Assumes buzzerPlaying==true. On completion it sets
// buzzerPlaying=false and bumps buzzerCompleted; whether to replay is decided by updateBuzzer().
void updateMelodyStep(unsigned long now) {
  if ((long)(now - nextBuzzerEventMs) < 0) return;   // wrap-safe "not time yet"
  if (notePhase == 1) {
    noTone(BUZZER_PIN);                              // end tone -> 65% gap of this note
    unsigned long dur = buzzerNoteDurationMs(KALABAK_MELODY[melodyIndex + 1]);
    nextBuzzerEventMs = now + (dur - (dur * 35UL) / 100UL);
    notePhase = 2;
    return;
  }
  melodyIndex += 2;                                  // gap/REST done -> next (note,divider) pair
  if (melodyIndex >= KALABAK_MELODY_LEN) {
    noTone(BUZZER_PIN);
    buzzerPlaying = false;
    notePhase = 0;
    buzzerCompleted++;
    return;                                          // updateBuzzer() handles a pending replay
  }
  buzzerBeginCurrentNote(now);
}

// Advance the GAS-ALARM pattern one step: TONE1 (ON) -> short gap -> TONE2 (ON) -> long gap -> repeat.
// noTone() runs during the OFF phases so the ~46% duty cycle limits average current/power.
void updateGasAlarmStep(unsigned long now) {
  if ((long)(now - nextGasEventMs) < 0) return;
  switch (gasPhase) {
    case 0:  tone(BUZZER_PIN, GAS_ALARM_TONE1_HZ); nextGasEventMs = now + GAS_ALARM_ON_MS;       gasPhase = 1; break;
    case 1:  noTone(BUZZER_PIN);                   nextGasEventMs = now + GAS_ALARM_SHORT_OFF_MS; gasPhase = 2; break;
    case 2:  tone(BUZZER_PIN, GAS_ALARM_TONE2_HZ); nextGasEventMs = now + GAS_ALARM_ON_MS;       gasPhase = 3; break;
    default: noTone(BUZZER_PIN);                   nextGasEventMs = now + GAS_ALARM_LONG_OFF_MS;  gasPhase = 0; break;
  }
}

// CENTRAL UPDATE — call every loop1() pass. Picks the mode by priority (GAS > MELODY > IDLE),
// drives the right pattern, and silences the buzzer when idle. NON-BLOCKING.
void updateBuzzer() {
  unsigned long now = millis();

  // ── Priority 1: GAS ALARM (overrides melody) ──
  if (gasBuzzerActive) {
    if (buzzerMode != BUZZER_GAS_ALARM) {
      // Preempt a melody if one is playing: queue it to replay ONCE after the alarm clears.
      if (buzzerPlaying) { buzzerPending = true; buzzerPlaying = false; }
      buzzerMode = BUZZER_GAS_ALARM;
      gasPhase = 0; nextGasEventMs = now;            // start the pattern immediately
    }
    updateGasAlarmStep(now);
    return;
  }

  // Gas just cleared while we were sounding the alarm -> silence and drop out of gas mode.
  if (buzzerMode == BUZZER_GAS_ALARM) {
    noTone(BUZZER_PIN);
    buzzerMode = BUZZER_IDLE;
  }

  // ── Priority 2: MELODY ──
  if (buzzerPlaying) {
    buzzerMode = BUZZER_MELODY;
    updateMelodyStep(now);
    return;
  }
  if (buzzerPending) {                               // queued (preempted or triggered) -> play once
    startBuzzerMelody();
    buzzerMode = BUZZER_MELODY;
    return;
  }

  // ── Priority 3: IDLE ──
  if (buzzerMode != BUZZER_IDLE) {
    noTone(BUZZER_PIN);
    buzzerMode = BUZZER_IDLE;
  }
}

// Melody trigger entry point (Core1: Nextion b2 press, or a completed WPF message). Plays once if
// idle; if a gas alarm is active OR a melody is already playing, queues a single replay (no overlap,
// gas keeps priority). Cheap and silent — no Serial here (runs in time-sensitive Core1 paths).
void requestBuzzerMelody(const char* reason) {
  (void)reason;                                       // kept for call-site clarity; not printed
  if (gasBuzzerActive || buzzerPlaying) {
    buzzerPending = true;
    buzzerIgnoredOrPending++;
  } else {
    startBuzzerMelody();
  }
}

// Gas-alarm control — called from Core0's MQ-5 state machine on SAFE<->ALARM edges ONLY. Sets the
// volatile flag (+ edge counters); the actual tone()/noTone() happens in updateBuzzer() on Core1.
// Safe to call cross-core because it never touches the buzzer hardware.
void setGasAlarmBuzzerActive(bool active) {
  if (active == gasBuzzerActive) return;             // ignore non-edges (defensive)
  gasBuzzerActive = active;
  if (active) gasBuzzerStartCount++;
  else        gasBuzzerStopCount++;
}

// ══════════════════════════════════════════════════════════════════════════════
// CORE 1 — Serial1 (Nextion) + DHT11.  Serial1/dht'ye SADECE bu çekirdek dokunur.
// Core0'dan posta kutusu (nx* bayrakları + textMutex) ve FIFO ile haberleşir.
// ══════════════════════════════════════════════════════════════════════════════
void setup1() {
  Serial1.setTX(NX_TX);
  Serial1.setRX(NX_RX);
  Serial1.begin(9600);

  dht.begin();

  // Passive melody buzzer (GP21) — owned by Core1. tone()/noTone() are called only on this core.
  pinMode(BUZZER_PIN, OUTPUT);
  noTone(BUZZER_PIN);            // guarantee silence at startup

  delay(500); // Nextion'ın tam açılması için kısa bekleme
  Serial1.print("dim=100"); nextionEnd();  // arka ışığı garanti aç
  Serial1.print("sleep=0");  nextionEnd();  // olası uyku modundan çık
  Serial1.print("t3.font=3"); nextionEnd();
  Serial1.print("t3.xcen=0"); nextionEnd();
  Serial1.print("t3.ycen=0"); nextionEnd();
  Serial1.print("t6.xcen=0"); nextionEnd();
  // t5 was xcen=2 (right-aligned): with variable-length text its left edge moved every
  // update — the "gas value shifting" symptom. Left-align + fixed-width strings = stable.
  Serial1.print("t5.xcen=0"); nextionEnd();
  Serial1.print("t1.font=2"); nextionEnd();
}

void loop1() {
  // ─── 0) CENTRAL BUZZER MANAGER (non-blocking; serviced every pass, Core1 owns the buzzer) ───
  // Handles gas-alarm (priority) + melody (b2/message) on GP21. Gas flag is set by Core0.
  updateBuzzer();

  // ─── 1) CORE0'DAN EKRAN KOMUTLARI (posta kutusu) ───
  if (nxClearReq) {
    nxClearReq = false;
    clearDisplay();
    Serial1.print("sleep=0"); nextionEnd();  // 0xFF ile uyutulmuşsa uyandır
    Serial1.print("dim=100"); nextionEnd();  // dim=0 karartmasını geri al
    Serial1.print(NX_TERM ".txt=\"\""); nextionEnd();
  }
  if (nxSleepReq) {
    nxSleepReq = false;
    clearDisplay();
    Serial1.print(NX_TERM ".txt=\"\""); nextionEnd();
    Serial1.print("sleep=1"); nextionEnd();
  }
  if (nxDimReq >= 0) {
    int8_t d = nxDimReq; nxDimReq = -1;
    Serial1.print(d > 0 ? "dim=100" : "dim=0"); nextionEnd();
  }
  if (nxPicReq >= 0) {
    int16_t id = nxPicReq; nxPicReq = -1;
    Serial1.print("p7.pic="); Serial1.print(id); nextionEnd();
  }
  if (nxConnLostMsg) { nxConnLostMsg = false; clearDisplay(); pushTerminalLine("[CONNECTION LOST ERROR]  "); }
  if (nxReconnMsg)   { nxReconnMsg = false;   pushTerminalLine("[SYSTEM RECONNECTED]     "); }

  // ─── 2) CORE0'DAN METİN TESLİMİ -> scroller kuyruğu ───
  if (inboundTextReady) {
    bool delivered = false;
    mutex_enter_blocking(&textMutex);
    if (strlen(printQueue) + strlen(inboundText) + 2 < TEXT_BUF) {
      strcat(printQueue, inboundText);
      strcat(printQueue, " "); // Mesajlar birbirine yapışmasın
      displayedMessages++;     // diag: a completed message reached the scroller
      delivered = true;
    }
    inboundTextReady = false;
    mutex_exit(&textMutex);
    // A COMPLETE, de-duplicated WPF text message just reached the display -> chime once.
    // Core0 sets inboundTextReady ONLY for a valid 0x01 message whose final packet footer is
    // '$' (not a '>' continuation), and its duplicate-guard drops exact retransmits before
    // dispatch — so heartbeats(0x00), gas-alarm(0x08), self-test(0x09), invalid/checksum-failed
    // frames, continuation fragments, and duplicates never reach this point. One melody / message.
    if (delivered) { buzzerReqFromMessage++; requestBuzzerMelody("wpf_message"); }
  }

  // ─── 3) DHT11 (validated, COMPACT) -> t6 + diagnostics ───
  if (millis() - lastDHTTime > DHT_READ_INTERVAL_MS) {
    lastDHTTime = millis();
    // ONE physical read per attempt. readHumidity() samples the wire; readTemperature()
    // then reuses that SAME 40-bit sample from the library's <2s cache. A DHT11 cannot
    // answer two start pulses back-to-back (it samples at ~1 Hz), so we must NEVER force
    // two reads in a row — doing that made the temperature read fail every time and was
    // the real cause of the false "T:HATA" on screen.
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    // One retry on a transient NaN — DHT11 occasionally drops a frame. We force a SINGLE
    // fresh read (bypassing the 2s cache) and read both values from it: the forced
    // readTemperature() re-samples the wire once, then the unforced readHumidity() reuses
    // that same sample instead of triggering a second (guaranteed-to-fail) read.
    if (isnan(h) || isnan(t)) {
      delay(150);                            // let the DHT11 recover before re-sampling
      t = dht.readTemperature(false, true);  // single forced physical read
      h = dht.readHumidity();                // same sample, served from cache
    }

    bool tValid = !isnan(t) && t >= DHT_TEMP_MIN && t <= DHT_TEMP_MAX;
    bool hValid = !isnan(h) && h >= DHT_HUM_MIN  && h <= DHT_HUM_MAX;
    bool valid  = tValid && hValid;

    // Publish raw-latest for the Core0 [DHT] diagnostic line (-1000 = NaN/implausible).
    sharedDhtTempI = tValid ? (int)t : -1000;
    sharedDhtHumI  = hValid ? (int)h : -1000;
    sharedDhtOk    = valid;

    static float lastT = NAN, lastH = NAN;   // last validated values (Core1-local, for display)
    static bool  haveValid = false;
    static unsigned long dhtFails = 0;
    static int   failStreak = 0;

    char tBuf[10], line[24];
    if (valid) {
      lastT = t; lastH = h; haveValid = true; failStreak = 0;
      sharedDhtLastValidTI = (int)t;
      sharedDhtLastValidHI = (int)h;
      dtostrf(t, 0, 1, tBuf);                                 // "23.5" (no leading pad)
      // Compact fixed-width ASCII -> "T:23.5C H:045%". Trailing spaces erase longer old text.
      snprintf(line, sizeof(line), "T:%sC H:%03d%%   ", tBuf, (int)(h + 0.5f));
      nxSetText(NX_TEMP, line);
    } else {
      dhtFails++; sharedDhtFailCount = dhtFails;
      failStreak++;
      // Don't flicker to error on a single transient miss: keep the last good value on
      // screen for a few cycles. Show the honest compact "T:HATA" only after a sustained
      // fault (DHT_FAIL_LIMIT in a row) or when no valid reading has EVER been obtained.
      if (!haveValid || failStreak >= DHT_FAIL_LIMIT) {
        nxSetText(NX_TEMP, "T:HATA          ");
      }
      // else: leave the previous t6 text untouched (it still holds the last valid reading).
    }
  }

  // ─── 4) GAS (ESTIMATED ppm) + SIGNAL STATS (from Core0) -> t5 / t1 ───
  static unsigned long lastStatsTime = 0;
  if (millis() - lastStatsTime > statsRefreshInterval) {
    lastStatsTime = millis();

    char line[33];
    int st = sharedMq5State;
    if (st == GAS_ADC_MAX) {
      // Pinned high => wiring/divider fault. Do NOT pretend it is a gas reading.
      nxSetText(NX_GAS, "G:ADCMAX    ");
    } else if (st == GAS_SENSORQ) {
      // Pinned low => AO floating / disconnected / no common GND.
      nxSetText(NX_GAS, "G:SENSOR    ");
    } else {
      // Compact estimated ppm -> "G:0025ppm". Fixed width + trailing pad erases old text.
      snprintf(line, sizeof(line), "G:%04dppm   ", sharedMq5Ppm);
      nxSetText(NX_GAS, line);
    }

    // Signal / PDR. Trailing spaces clear residue when the counts shrink (e.g. on reconnect).
    snprintf(line, sizeof(line), "Sinyal: %lu / %lu      ",
             (unsigned long)sharedCsharpTx, (unsigned long)sharedPicoRx);
    nxSetText(NX_SIGNAL, line);
  }

  // ─── 5) NON-BLOCKING TEXT SCROLLER (1 SN ARALIKLI) ───
  if (strlen(printQueue) > 0 && millis() - lastScrollTime > 1000) {
    lastScrollTime = millis();
    int chunkLen = 32;
    char chunk[33];
    int len = strlen(printQueue);
    int n = (len > chunkLen) ? chunkLen : len;

    strncpy(chunk, printQueue, n);
    chunk[n] = '\0';
    pushTerminalLine(chunk);

    memmove(printQueue, printQueue + n, len - n + 1);
  }

  // ─── 6) NEXTION DOKUNMATİK (ACİL BUTON) PARSER -> Core0'a FIFO ile bildir ───
  static byte nexBuf[7];
  static byte nexIdx = 0;
  while (Serial1.available() > 0) {
    byte c = Serial1.read();
    if (nexIdx == 0 && c != 0x65) continue; // Sync on touch event header
    nexBuf[nexIdx++] = c;
    if (nexIdx == 7) {
      // Snapshot the last touch event so the Core0 [NEXTOUCH] line can show its CompID — this is
      // how you confirm b2 on real hardware (press b2; 'comp=' should equal NX_B2_COMPID = 0x13).
      lastNexPage = nexBuf[1]; lastNexComp = nexBuf[2]; lastNexEvent = nexBuf[3]; nexTouchCount++;

      // Map Nextion CompID -> emergency type payload (Saglik=1, Kurtarma=2, Erzak=3)
      uint8_t emergencyType = 0;
      switch (nexBuf[2]) {
        case 0x11: emergencyType = 1; break; // CompID 17 → Saglik   (b0)
        case 0x12: emergencyType = 2; break; // CompID 18 → Kurtarma (b1)
        case 0x13: emergencyType = 3; break; // CompID 19 → Erzak    (b2)
        default:   emergencyType = 0; break; // Unknown component → ignore
      }
      // O1: Pico tarafı debounce (C# zaten 2sn debounce'lu). Radio'ya dokunmuyoruz;
      // sadece Core0'a FIFO ile bildiriyoruz, RF gönderimi Core0 yapar.
      static unsigned long lastEmergencySend = 0;
      if (emergencyType != 0 && nexBuf[0] == 0x65 && nexBuf[3] == 0x01 &&
          nexBuf[4] == 0xFF && nexBuf[5] == 0xFF && nexBuf[6] == 0xFF &&
          (millis() - lastEmergencySend > 500)) {
        lastEmergencySend = millis();
        rp2040.fifo.push_nb(emergencyType); // Core0 RF gönderecek (mevcut yardım-talebi davranışı korunur)
        // b2 (water/relief request, CompID 0x13) ADDITIONALLY chimes the passive buzzer. PRESS edge
        // only (nexBuf[3]==0x01, already enforced above) so a press+release pair can't double-fire;
        // b0/b1 do NOT chime. The melody itself runs on Core1's non-blocking player.
        if (nexBuf[2] == NX_B2_COMPID) { buzzerReqFromB2++; requestBuzzerMelody("nextion_b2_water"); }
      }
      nexIdx = 0; // Reset Nextion parsing buffer
    }
  }
}