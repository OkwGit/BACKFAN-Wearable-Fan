// BACKFAN glove - ESP32 Dev Module
// Reads the touch pad on GPIO4 and broadcasts the raw value over ESP-NOW every 20ms.
// The ESP8266 on the back does all the handshake logic and sends an ack back.
//
// LED (GPIO2):
//   solid      = connected to the back unit
//   slow blink = not connected
//   fast blink = error (ESP-NOW failed / sends failing / touch reads 0)

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#define TOUCH_PIN       4
#define STATUS_LED_PIN  2
#define LED_ON          HIGH
#define LED_OFF         LOW
#define WIFI_CH         1       // must match the ESP8266
#define SEND_MS         20
#define LINK_TIMEOUT_MS 1000
#define MAX_SEND_FAILS  10
#define PRINT_MS        100

// packet layout has to match the ESP8266 code
typedef struct __attribute__((packed)) {
  uint8_t  type;     // 10 = touch data
  uint32_t bootId;   // random per boot, so the back unit can tell if the glove restarted
  uint32_t seq;
  uint16_t touch;
} RawPacket;

typedef struct __attribute__((packed)) {
  uint8_t  type;     // 11 = ack
  uint32_t bootId;
  uint32_t lastSeq;
  uint8_t  gripped;
} AckPacket;

uint8_t broadcastAddr[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

uint32_t bootId;
uint32_t seq = 0;
bool fatalError = false;
uint16_t sendFailStreak = 0;
bool touchError = false;

volatile unsigned long lastAckMs = 0;
volatile bool everAcked = false;
volatile uint8_t remoteGripped = 0;

unsigned long lastSend = 0;
unsigned long lastPrint = 0;

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(AckPacket)) return;
  AckPacket a;
  memcpy(&a, data, sizeof(a));
  if (a.type != 11 || a.bootId != bootId) return;
  lastAckMs = millis();
  everAcked = true;
  remoteGripped = a.gripped;
}

uint16_t readTouch() {
  uint32_t s = 0;
  for (int i = 0; i < 8; i++) s += touchRead(TOUCH_PIN);
  return s / 8;
}

void updateLed(unsigned long now, bool error, bool linked) {
  bool on;
  if (error)       on = (now / 50) % 2;
  else if (linked) on = true;
  else             on = (now / 500) % 2;
  digitalWrite(STATUS_LED_PIN, on ? LED_ON : LED_OFF);
}

void setup() {
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LED_OFF);
  Serial.begin(115200);
  delay(300);

  bootId = esp_random();
  Serial.printf("\nGlove start, bootId=%08lX, reset reason=%d\n",
                (unsigned long)bootId, (int)esp_reset_reason());

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CH, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: ESP-NOW init failed");
    fatalError = true;
    return;
  }
  esp_now_register_recv_cb(onRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastAddr, 6);
  peer.channel = WIFI_CH;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("ERROR: add broadcast peer failed");
    fatalError = true;
  }
}

void loop() {
  unsigned long now = millis();

  if (fatalError) {
    updateLed(now, true, false);
    delay(10);
    return;
  }

  if (now - lastSend >= SEND_MS) {
    lastSend = now;
    uint16_t t = readTouch();
    touchError = (t == 0);   // 0 means the touch peripheral isn't reading

    RawPacket p;
    p.type = 10;
    p.bootId = bootId;
    p.seq = seq++;
    p.touch = t;
    if (esp_now_send(broadcastAddr, (uint8_t *)&p, sizeof(p)) == ESP_OK) {
      sendFailStreak = 0;
    } else if (sendFailStreak < 0xFFFF) {
      sendFailStreak++;
    }

    if (now - lastPrint >= PRINT_MS) {
      lastPrint = now;
      bool linked = everAcked && (now - lastAckMs < LINK_TIMEOUT_MS);
      Serial.printf("touch:%u linked:%d remoteGripped:%d sendFail:%u\n",
                    t, linked, remoteGripped, sendFailStreak);
    }
  }

  bool linked = everAcked && (millis() - lastAckMs < LINK_TIMEOUT_MS);
  bool error = touchError || sendFailStreak >= MAX_SEND_FAILS;
  updateLed(now, error, linked);

  delay(1);
}
