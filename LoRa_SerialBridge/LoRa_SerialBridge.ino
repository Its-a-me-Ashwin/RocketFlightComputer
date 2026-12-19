// LoRa_SerialBridge — ground-side bridge between the PC (groundStation.py)
// and the flight computer's LoRa link.
// Board: Adafruit Feather RP2040 RFM95 (915 MHz), Earle Philhower Arduino core.
//
// Receive FC telemetry at 915 MHz and copy each valid RC frame to USB.
// The USB stream is binary (57600 baud). This bridge never transmits over RF.

#include <SPI.h>
#include <RH_RF95.h>

#ifndef ARDUINO_ADAFRUIT_FEATHER_RP2040_RFM
#error "Select Tools > Board > Raspberry Pi RP2040 Boards > Adafruit Feather RP2040 RFM"
#endif

static constexpr uint8_t RADIO_CS = 16;
static constexpr uint8_t RADIO_DIO0 = 21;
static constexpr uint8_t RADIO_RST = 17;
static constexpr uint8_t LED_PIN = 13;
static constexpr float RADIO_MHZ = 915.0f;
static constexpr uint32_t USB_BAUD = 57600;
RH_RF95 radio(RADIO_CS, RADIO_DIO0);
uint32_t lastFcFrameMs = 0;
bool haveLink = false;

static void fatal_radio(const char* msg) {
  Serial.println(msg);
  while (true) {
    digitalWrite(LED_PIN, HIGH); delay(75);
    digitalWrite(LED_PIN, LOW); delay(75);
  }
}

static void reset_radio() {
  pinMode(RADIO_RST, OUTPUT);
  digitalWrite(RADIO_RST, HIGH); delay(10);
  digitalWrite(RADIO_RST, LOW); delay(10);
  digitalWrite(RADIO_RST, HIGH); delay(10);
}

static bool isTelemetry(const uint8_t* buf, uint8_t len) {
  if ((len != 28 && len != 22) || buf[0] != 'R' || buf[1] != 'C') return false;
  uint8_t checksum = 0;
  for (uint8_t i = 0; i < len; i++) checksum ^= buf[i];
  return checksum == 0;
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  Serial.begin(USB_BAUD);
  uint32_t started = millis();
  while (!Serial && (millis() - started < 1500)) delay(10);

  reset_radio();
  if (!radio.init()) fatal_radio("[BR] ERROR radio.init() failed; check selected BOARD");
  if (!radio.setFrequency(RADIO_MHZ)) fatal_radio("[BR] ERROR setFrequency failed");
  radio.setModeRx();
}

void loop() {
  uint32_t now = millis();
  if (radio.available()) {
    uint8_t frame[RH_RF95_MAX_MESSAGE_LEN];
    uint8_t len = sizeof(frame);
    if (radio.recv(frame, &len) && isTelemetry(frame, len)) {
      haveLink = true;
      lastFcFrameMs = now;
      // USB framing is always 28 bytes. Normalize legacy samples with an
      // out-of-range attitude sentinel so fragmented USB reads are unambiguous.
      if (len == 22) {
        uint8_t oldChecksum = frame[21];
        for (int i = 21; i < 27; i += 2) { frame[i] = 0; frame[i + 1] = 0x80; }
        frame[27] = oldChecksum ^ 0x80;
        len = 28;
      }
      if (Serial) Serial.write(frame, len);
    }
  }
  digitalWrite(LED_PIN, haveLink && now - lastFcFrameMs < 2500 ? HIGH : (now % 1000) < 500);
  delay(1);
}
