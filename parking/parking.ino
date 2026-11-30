#include <Servo.h>

Servo entryServo;
Servo exitServo;

// Pin mapping
const int TRIG1 = 2;
const int ECHO1 = 3;
const int ENTRY_SERVO_PIN = 4;
const int EXIT_SERVO_PIN = 5;
const int TRIG2 = 6;
const int ECHO2 = 7;
const int GREEN_LED = 8;
const int RED_LED = 9;

// Parking and diorama parameters (distances in cm, 2 in = 5.08 cm)
const int MAX_SLOTS = 7;
const float MIN_DETECT_CM = 2.0f;
const float DETECT_THRESHOLD_CM = 5.08f;
const int REQUIRED_HITS = 2;
const unsigned long GATE_OPEN_MS = 1500;
const unsigned long SENSOR_COOLDOWN_MS = 1200;
const unsigned long FULL_BLINK_MS = 250;
const unsigned long HEARTBEAT_MS = 1000;

int slot = MAX_SLOTS;

// Low angle (0 deg) = dropped / closed; High angle (90 deg) = raised / open
int entryClosedAngle = 0;
int entryOpenAngle = 90;
int exitClosedAngle = 0;
int exitOpenAngle = 90;

int entryHitCount = 0;
int exitHitCount = 0;

bool entryGateOpen = false;
bool exitGateOpen = false;
unsigned long entryCloseAtMs = 0;
unsigned long exitCloseAtMs = 0;
unsigned long lastEntryTriggerMs = 0;
unsigned long lastExitTriggerMs = 0;
unsigned long lastBlinkToggleMs = 0;
unsigned long lastHeartbeatMs = 0;
bool redBlinkState = false;

float readDistanceCm(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 20000);
  if (duration == 0) {
    return -1.0f;
  }
  return (duration * 0.0343f) / 2.0f;
}

void sendSlotsReport() {
  Serial.print("SLOTS:");
  Serial.println(slot);
}

void lockEntryGateClosed() {
  entryServo.write(entryClosedAngle);
  entryGateOpen = false;
}

void updateStatusLeds(unsigned long now) {
  if (slot <= 0) {
    if (!entryGateOpen) {
      lockEntryGateClosed();
    }
    digitalWrite(GREEN_LED, LOW);
    if (now - lastBlinkToggleMs >= FULL_BLINK_MS) {
      lastBlinkToggleMs = now;
      redBlinkState = !redBlinkState;
      digitalWrite(RED_LED, redBlinkState ? HIGH : LOW);
    }
  } else {
    redBlinkState = false;
    digitalWrite(RED_LED, LOW);
    digitalWrite(GREEN_LED, HIGH);
  }
}

void updateGates(unsigned long now) {
  if (entryGateOpen && now >= entryCloseAtMs) {
    entryServo.write(entryClosedAngle);  // Close to 0 deg after normal open cycle
    entryGateOpen = false;
  } else if (slot <= 0 && !entryGateOpen) {
    lockEntryGateClosed();
  }

  if (exitGateOpen && now >= exitCloseAtMs) {
    exitServo.write(exitClosedAngle);    // Close to 0 deg after normal open cycle
    exitGateOpen = false;
  }
}

void setup() {
  Serial.begin(9600);

  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);

  pinMode(GREEN_LED, OUTPUT);
  pinMode(RED_LED, OUTPUT);

  entryServo.attach(ENTRY_SERVO_PIN);
  exitServo.attach(EXIT_SERVO_PIN);

  // Default to low angle (0 deg)
  entryServo.write(entryClosedAngle);
  exitServo.write(exitClosedAngle);

  digitalWrite(GREEN_LED, HIGH);
  digitalWrite(RED_LED, LOW);

  sendSlotsReport();
}

void loop() {
  unsigned long now = millis();

  updateStatusLeds(now);
  updateGates(now);

  float entryDist = readDistanceCm(TRIG1, ECHO1);
  delay(10);
  float exitDist = readDistanceCm(TRIG2, ECHO2);

  bool entryDetected = (entryDist >= MIN_DETECT_CM && entryDist <= DETECT_THRESHOLD_CM);
  bool exitDetected = (exitDist >= MIN_DETECT_CM && exitDist <= DETECT_THRESHOLD_CM);

  if (entryDetected) {
    entryHitCount++;
  } else {
    entryHitCount = 0;
  }

  if (exitDetected) {
    exitHitCount++;
  } else {
    exitHitCount = 0;
  }

  // Entry detection: 7th car (slot 1 -> 0) opens and closes normally, then locks closed at 0 deg
  if (entryHitCount >= REQUIRED_HITS) {
    entryHitCount = 0;
    if (slot > 0 && !entryGateOpen && (now - lastEntryTriggerMs >= SENSOR_COOLDOWN_MS)) {
      slot--;
      lastEntryTriggerMs = now;
      entryServo.write(entryOpenAngle);
      entryGateOpen = true;
      entryCloseAtMs = now + GATE_OPEN_MS;
      sendSlotsReport();
    } else if (slot <= 0 && !entryGateOpen && (now - lastEntryTriggerMs >= SENSOR_COOLDOWN_MS)) {
      lastEntryTriggerMs = now;
      lockEntryGateClosed();
      sendSlotsReport();
    }
  }

  // Exit detection: opens on detection, closes back to 0 deg, caps slot at MAX_SLOTS
  if (exitHitCount >= REQUIRED_HITS) {
    exitHitCount = 0;
    if (!exitGateOpen && (now - lastExitTriggerMs >= SENSOR_COOLDOWN_MS)) {
      if (slot < MAX_SLOTS) {
        slot++;
      }
      lastExitTriggerMs = now;
      exitServo.write(exitOpenAngle);
      exitGateOpen = true;
      exitCloseAtMs = now + GATE_OPEN_MS;
      sendSlotsReport();
    }
  }

  if (now - lastHeartbeatMs >= HEARTBEAT_MS) {
    lastHeartbeatMs = now;
    sendSlotsReport();
  }

  delay(15);
}