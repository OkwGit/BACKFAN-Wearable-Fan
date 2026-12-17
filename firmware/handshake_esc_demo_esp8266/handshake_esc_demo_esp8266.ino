// BACKFAN back unit - ESP8266 (ESP-12F), board: Generic ESP8266 Module
// Gets touch data from the glove (glove_raw_sender_esp32) and runs the fan through the ESC.
//
// Demo rules:
//   - hold a handshake 2s -> motor ramps up to 1400us (about 40%)
//   - runs max 8s, then ramps back to 1000 by itself
//   - let go and grab again while it's running -> stops right away
//   - after a stop: let go, wait 1s, then it's ready again
//
// Safety:
//   - no glove data for 1s (glove off / out of range / glove reset) -> stop
//   - throttle never goes over MAX_PWM
//   - signal pin held LOW at boot, then 1000us for 8s so the ESC arms. motor can't start during this
//   - type K in serial monitor to kill the motor (only when USB is plugged in)
//
// LED (GPIO2):
//   slow blink         = ESC arming, wait
//   short flash every 2s = glove not connected
//   off                = ready
//   solid              = hand gripped, counting 2s
//   fast blink         = motor running / ramping down
//
// Wiring: GPIO5 (D1) -> ESC signal, GND -> ESC signal ground. ESC red wire not connected.
// Take the prop off when testing.

#include <ESP8266WiFi.h>
#include <espnow.h>
#include <Servo.h>
extern "C" {
#include <user_interface.h>
}

#define TRIGGER_HOLD_MS    2000
#define MAX_RUN_MS         8000   // includes ramp up time
#define COOLDOWN_MS        1000
#define RUN_PWM            1400
#define MAX_PWM            1450   // hard limit
#define MIN_PWM            1000
#define RAMP_STEP          2      // 2us per 20ms, 1000->1400 takes ~4s
#define RAMP_MS            20
#define ARM_TIME_MS        8000

// touch value drops when gripped. set this between your touched / untouched readings
#define GRIP_BELOW         100
#define RELEASE_ABOVE      100
#define START_CONFIRM_MS   40
#define RELEASE_CONFIRM_MS 150

// don't use GPIO0/2/15 for the ESC, they glitch at boot
#define ESC_PIN         5
#define LED_PIN         2         // onboard LED, LOW = on
#define WIFI_CH         1         // must match the glove
#define LINK_TIMEOUT_MS 1000
#define ACK_MS          200
#define STATUS_MS       3000

// same layout as the glove code
typedef struct __attribute__((packed)) {
  uint8_t  type;     // 10
  uint32_t bootId;
  uint32_t seq;
  uint16_t touch;
} RawPacket;

typedef struct __attribute__((packed)) {
  uint8_t  type;     // 11
  uint32_t bootId;
  uint32_t lastSeq;
  uint8_t  gripped;
} AckPacket;

enum State { ARMING, IDLE, RUNNING, STOPPING, COOLDOWN };
const char *stateName[] = {"ARMING", "IDLE", "RUNNING", "STOPPING", "COOLDOWN"};

uint8_t broadcastAddr[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
Servo esc;

// small queue so the receive callback stays short
#define QSIZE 32
struct Sample { uint32_t bootId; uint32_t seq; uint16_t touch; };
volatile Sample q[QSIZE];
volatile uint8_t qHead = 0, qTail = 0;

bool linked = false, haveBoot = false;
uint32_t curBoot = 0, lastSeq = 0, recvWindow = 0;
unsigned long lastRecvMs = 0, lastAck = 0, lastStatus = 0;

bool gripped = false;
bool gripEdge = false;               // a new grip happened this loop
unsigned long gripStart = 0, belowSince = 0, aboveSince = 0;
uint16_t lastTouch = 0;

State state = ARMING;
unsigned long stateSince = 0, runStart = 0, lastRamp = 0;
bool needRelease = false;            // must let go before the next trigger
bool triggerReleased = false;        // has the starting grip been released yet
int currentPwm = MIN_PWM;
String lineBuf;

void onRecv(uint8_t *mac, uint8_t *data, uint8_t len) {
  if (len != sizeof(RawPacket) || data[0] != 10) return;
  RawPacket p;
  memcpy(&p, data, sizeof(p));
  uint8_t next = (qHead + 1) % QSIZE;
  if (next == qTail) return;
  q[qHead].bootId = p.bootId;
  q[qHead].seq = p.seq;
  q[qHead].touch = p.touch;
  qHead = next;
}

bool popSample(Sample &s) {
  noInterrupts();
  if (qTail == qHead) { interrupts(); return false; }
  s.bootId = q[qTail].bootId;
  s.seq = q[qTail].seq;
  s.touch = q[qTail].touch;
  qTail = (qTail + 1) % QSIZE;
  interrupts();
  return true;
}

void writePwm(int us) {
  if (us < MIN_PWM) us = MIN_PWM;
  if (us > MAX_PWM) us = MAX_PWM;
  currentPwm = us;
  esc.writeMicroseconds(us);
}

void setState(State s, unsigned long now) {
  state = s;
  stateSince = now;
  Serial.printf("[state] -> %s\n", stateName[s]);
}

void forceStop(const char *why, unsigned long now) {
  writePwm(MIN_PWM);
  Serial.printf("!!! STOP (%s) | PWM %d\n", why, MIN_PWM);
  if (state != ARMING) setState(COOLDOWN, now);
}

void detect(uint16_t v, unsigned long now) {
  lastTouch = v;
  if (!gripped) {
    if (v < GRIP_BELOW) {
      if (belowSince == 0) belowSince = now;
      if (now - belowSince >= START_CONFIRM_MS) {
        gripped = true;
        gripEdge = true;
        gripStart = belowSince;
        aboveSince = 0;
        Serial.printf(">>> grip (touch=%u)\n", v);
      }
    } else {
      belowSince = 0;
    }
  } else {
    if (v >= RELEASE_ABOVE) {
      if (aboveSince == 0) aboveSince = now;
      if (now - aboveSince >= RELEASE_CONFIRM_MS) {
        gripped = false;
        belowSince = 0;
        Serial.printf("<<< release, held %.1fs\n", (aboveSince - gripStart) / 1000.0);
      }
    } else {
      aboveSince = 0;
    }
  }
}

void updateLed(unsigned long now) {
  bool on = false;
  if (state == ARMING)                           on = (now / 500) % 2;
  else if (!linked)                              on = (now % 2000) < 80;
  else if (state == RUNNING || state == STOPPING) on = (now / 100) % 2;
  else if (gripped)                              on = true;
  digitalWrite(LED_PIN, on ? LOW : HIGH);
}

void checkSerial(unsigned long now) {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      lineBuf.trim();
      if (lineBuf.equalsIgnoreCase("K") || lineBuf.equalsIgnoreCase("KILL")) forceStop("serial KILL", now);
      lineBuf = "";
    } else if (lineBuf.length() < 16) {
      lineBuf += c;
    }
  }
}

void setup() {
  // pin LOW first so nothing goes to the ESC before arming
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(ESC_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n===== BACKFAN handshake demo =====");

  esc.attach(ESC_PIN, 1000, 2000);
  writePwm(MIN_PWM);
  stateSince = millis();
  Serial.println("ESC arming... 8s");

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_channel(WIFI_CH);
  if (esp_now_init() != 0) {
    Serial.println("ERROR: ESP-NOW init failed, motor stays at 1000");
    while (true) {                       // stuck here on purpose, LED solid
      esc.writeMicroseconds(MIN_PWM);
      digitalWrite(LED_PIN, LOW);
      delay(100);
    }
  }
  esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
  esp_now_add_peer(broadcastAddr, ESP_NOW_ROLE_COMBO, WIFI_CH, NULL, 0);
  esp_now_register_recv_cb(onRecv);
}

void loop() {
  unsigned long now = millis();
  checkSerial(now);

  // read glove data
  gripEdge = false;
  Sample s;
  while (popSample(s)) {
    if (!haveBoot || s.bootId != curBoot) {
      bool rebooted = haveBoot;
      curBoot = s.bootId;
      haveBoot = true;
      gripped = false;
      belowSince = aboveSince = 0;
      Serial.println(rebooted ? "!!! glove restarted" : "glove connected");
      if (rebooted) forceStop("glove restarted", now);
    }
    lastSeq = s.seq;
    lastRecvMs = now;
    recvWindow++;
    if (!linked) { linked = true; Serial.println("link OK"); }
    detect(s.touch, now);
  }

  // lost the glove -> stop
  if (linked && now - lastRecvMs > LINK_TIMEOUT_MS) {
    linked = false;
    gripped = false;
    belowSince = aboveSince = 0;
    Serial.println("!!! no glove data for 1s");
    forceStop("glove lost", now);
  }

  switch (state) {
    case ARMING:
      if (now - stateSince >= ARM_TIME_MS) {
        needRelease = true;              // if hand is already gripped after arming, ignore it
        setState(IDLE, now);
      }
      break;

    case IDLE:
      if (needRelease && !gripped) needRelease = false;
      if (linked && !needRelease && gripped && now - gripStart >= TRIGGER_HOLD_MS) {
        runStart = now;
        triggerReleased = false;
        Serial.println("held 2s, motor start");
        setState(RUNNING, now);
      }
      break;

    case RUNNING:
    case STOPPING:
      if (!gripped) triggerReleased = true;
      if (triggerReleased && gripEdge) {         // second grip = stop now
        forceStop("quick shake", now);
        break;
      }
      if (state == RUNNING && now - runStart >= MAX_RUN_MS) {
        Serial.println("8s up, ramping down");
        setState(STOPPING, now);
      }
      if (state == STOPPING && currentPwm <= MIN_PWM) {
        needRelease = true;
        setState(COOLDOWN, now);
      }
      break;

    case COOLDOWN:
      if (gripped) stateSince = now;             // wait until hand is released
      if (!gripped && now - stateSince >= COOLDOWN_MS) {
        needRelease = false;
        setState(IDLE, now);
      }
      break;
  }

  // ramp
  int target = (state == RUNNING && linked) ? RUN_PWM : MIN_PWM;
  if (target > MAX_PWM) target = MAX_PWM;
  if (now - lastRamp >= RAMP_MS) {
    lastRamp = now;
    if (currentPwm < target)      writePwm(min(currentPwm + RAMP_STEP, target));
    else if (currentPwm > target) writePwm(max(currentPwm - RAMP_STEP, target));
  }

  // ack back to glove
  if (linked && now - lastAck >= ACK_MS) {
    lastAck = now;
    AckPacket a;
    a.type = 11;
    a.bootId = curBoot;
    a.lastSeq = lastSeq;
    a.gripped = gripped;
    esp_now_send(broadcastAddr, (uint8_t *)&a, sizeof(a));
  }

  updateLed(now);
  if (now - lastStatus >= STATUS_MS) {
    float rate = recvWindow * 1000.0 / (now - lastStatus + 1);
    lastStatus = now;
    recvWindow = 0;
    Serial.printf("[status] %s | %s %.0f pkt/s | touch %u %s | PWM %d\n",
                  stateName[state], linked ? "online" : "offline", rate,
                  lastTouch, gripped ? "gripped" : "open", currentPwm);
  }

  delay(1);
}
