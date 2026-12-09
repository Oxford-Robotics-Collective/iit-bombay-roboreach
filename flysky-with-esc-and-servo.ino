/*
  Classic Arduino Nano (ATmega328P, 5 V) + FlySky FS-iA6B i-BUS.
  FS-i6: CH5 low/default = vehicle, high = arm. CH6 is ignored.
  Automatically enabled with valid receiver data; no centering or enable delay.

  See README.md and docs/wiring.svg BEFORE connecting power.
  Two brushed motors in parallel per ESC; CH1 steering + CH2 throttle are mixed
  with a presumed 1500 us stop command. Never power MG996R servos from a LiPo balance tap.

  D0/RX <- receiver SERVO/i-BUS signal (NOT SENS). Disconnect for upload.
  D3 -> left ESC signal; D5 -> right ESC signal.
  D6 -> base; D9 -> shoulder; D10 -> elbow; D11 -> gripper.
  All grounds common. Both ESC receiver-plug red BEC leads disconnected.
  Separate regulated 5 V logic supply and 6 V high-current servo supply.

  Requires Arduino Servo library only. D0 receives i-BUS; D1 sends text logs.
  Read D1 with a receive-only USB-TTL adapter at 115200 baud (see README).
*/
#include <Arduino.h>
#include <Servo.h>
#include <stdio.h>
#include "RobotControl.h"

// true sends mixed tank-steering pulses to D3/D5 automatically in vehicle mode.
// Disable transmitter elevon/mixes: CH1 is steering, CH2 is throttle.
// Verify 1500 us is STOP on both ESCs with wheels raised before using this.
// false leaves D3/D5 LOW (no ESC pulses) for logic/arm-only commissioning.
const bool ENABLE_ESC_OUTPUTS = true;
// Set false to commission logic with all arm signals disabled.
// true sends ARM_START_US positions immediately at boot: support/unload arm!
const bool ENABLE_ARM_OUTPUTS = true;
// Hardware UART is full duplex: receive i-BUS on D0, print text on D1.
// No SoftwareSerial (it can interfere with i-BUS reception and servo timing).
const bool ENABLE_CHANNEL_LOGS = true;
const uint32_t LOG_PERIOD_MS = 500;

const uint8_t LEFT_ESC_PIN = 3;
const uint8_t RIGHT_ESC_PIN = 5;
const uint8_t ARM_PINS[4] = {6, 9, 10, 11};
const uint32_t CONTROL_PERIOD_MS = 20;

Servo leftEsc;
Servo rightEsc;
Servo joints[4];
robot::Controller controller;
robot::IbusDecoder ibus;
uint32_t lastControlMs = 0;
robot::Input lastReceived = {{0, 0, 0, 0, 0, 0}};
bool receivedAnyFrame = false;
uint32_t lastReceivedMs = 0;
uint32_t lastLogMs = 0;
bool outputLogPending = false;

void printChannelLog(uint32_t now) {
  if (!ENABLE_CHANNEL_LOGS) return;
  char line[64];
  // Queue output diagnostics separately when buffer space becomes available;
  // sending both lines at once could fill the UART and block i-BUS processing.
  if (outputLogPending) {
    const int length = snprintf(line, sizeof(line),
      "OUT D3:%u D5:%u SIG:%s WHY:%s\n",
      (unsigned int)controller.leftUs(), (unsigned int)controller.rightUs(),
      ENABLE_ESC_OUTPUTS ? "ON" : "OFF", controller.enableReason());
    if (length > 0 && length < (int)sizeof(line) &&
        Serial.availableForWrite() >= length) {
      Serial.write((const uint8_t *)line, (size_t)length);
      outputLogPending = false;
    }
    return;
  }
  if (now - lastLogMs < LOG_PERIOD_MS) return;
  lastLogMs = now;
  // One line fits in the hardware UART's 63-byte usable TX buffer. Queue it
  // only if there is space, so printing never waits for bytes to transmit.
  const char *mode = controller.mode() == robot::Mode::Vehicle ? "CAR" :
                     controller.mode() == robot::Mode::Arm ? "ARM" : "---";
  const char *rx = !receivedAnyFrame ? "NONE" :
    now - lastReceivedMs >= robot::SIGNAL_TIMEOUT_MS ? "LOST" : "OK";
  const int length = snprintf(line, sizeof(line),
    "CH:%u,%u,%u,%u,%u,%u M:%s EN:%u RX:%s\n",
    (unsigned int)lastReceived.channel[0], (unsigned int)lastReceived.channel[1],
    (unsigned int)lastReceived.channel[2], (unsigned int)lastReceived.channel[3],
    (unsigned int)lastReceived.channel[4], (unsigned int)lastReceived.channel[5],
    mode, (unsigned int)controller.armed(), rx);
  if (length > 0 && length < (int)sizeof(line) &&
      Serial.availableForWrite() >= length) {
    Serial.write((const uint8_t *)line, (size_t)length);
    outputLogPending = true;
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LEFT_ESC_PIN, OUTPUT);
  pinMode(RIGHT_ESC_PIN, OUTPUT);
  digitalWrite(LEFT_ESC_PIN, LOW);
  digitalWrite(RIGHT_ESC_PIN, LOW);
  for (uint8_t i = 0; i < 4; ++i) {
    pinMode(ARM_PINS[i], OUTPUT);
    digitalWrite(ARM_PINS[i], LOW);
  }

  // These global Servo objects start with zeroed calibration fields. Store
  // the initial pulse BEFORE attach, so even the first pulse is intentional.
  if (ENABLE_ESC_OUTPUTS) {
    leftEsc.writeMicroseconds(robot::ESC_NEUTRAL_US);
    rightEsc.writeMicroseconds(robot::ESC_NEUTRAL_US);
    leftEsc.attach(LEFT_ESC_PIN, 1000, 2000);
    rightEsc.attach(RIGHT_ESC_PIN, 1000, 2000);
  }
  if (ENABLE_ARM_OUTPUTS) {
    for (uint8_t i = 0; i < 4; ++i) {
      joints[i].writeMicroseconds(robot::ARM_START_US[i]);
      joints[i].attach(ARM_PINS[i], 1000, 2000);
    }
  }
  Serial.begin(115200);  // Hardware RX is shared with USB upload.
}

void loop() {
  robot::Input incoming;
  robot::Input newest;
  bool haveNewFrame = false;
  // No delay(), pulseIn() or blocking reads.
  while (Serial.available() > 0) {
    if (ibus.feed((uint8_t)Serial.read(), millis(), incoming)) {
      newest = incoming;
      haveNewFrame = true;
      lastReceived = incoming;
      lastReceivedMs = millis();
      receivedAnyFrame = true;
    }
  }

  const uint32_t now = millis();
  if (haveNewFrame || now - lastControlMs >= CONTROL_PERIOD_MS) {
    lastControlMs = now;
    controller.update(now, haveNewFrame ? &newest : nullptr);
    if (ENABLE_ESC_OUTPUTS) {
      leftEsc.writeMicroseconds(controller.leftUs());
      rightEsc.writeMicroseconds(controller.rightUs());
    }
    if (ENABLE_ARM_OUTPUTS) {
      for (uint8_t i = 0; i < 4; ++i)
        joints[i].writeMicroseconds(controller.armUs(i));
    }
  }
  // Fast blink = ESC outputs locked, solid = enabled, slow blink = disabled.
  const bool light = !ENABLE_ESC_OUTPUTS ? ((now / 100) % 2 != 0) :
                     controller.armed() ? true : ((now / 500) % 2 != 0);
  digitalWrite(LED_BUILTIN, light ? HIGH : LOW);
  printChannelLog(now);
}
