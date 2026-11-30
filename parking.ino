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

// Parking and diorama parameters (in cm and ms)
const int MAX_SLOTS = 7;
const float MIN_DETECT_CM = 2.0;
const float DETECT_THRESHOLD_CM = 9.0;
const int REQUIRED_HITS = 2;
const unsigned long GATE_OPEN_MS = 1500;
const unsigned long SENSOR_COOLDOWN_MS = 1200;
const unsigned long FULL_BLINK_MS = 250;
const unsigned long HEARTBEAT_MS = 1000;

int slot = MAX_SLOTS;
int entryOpenAngle = 90;
int entryClosedAngle = 0;
int exitOpenAngle = 0;
int exitClosedAngle = 100;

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

  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) {
    return -1.0;
  }
  return (duration * 0.0343f) / 2.0f;
}

void sendSlotsReport() {
  Serial.print("SLOTS:");
  Serial.println(slot);
}

void updateStatusLeds(unsigned long now) {
  if (slot <= 0) {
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
    entryServo.write(entryClosedAngle);
    entryGateOpen = false;
  }

  if (exitGateOpen && now >= exitCloseAtMs) {
    exitServo.write(exitClosedAngle);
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
  delay(25);
  float exitDist = readDistanceCm(TRIG2, ECHO2);

  bool entryDetected = (entryDist >= MIN_DETECT_CM && entryDist < DETECT_THRESHOLD_CM);
  bool exitDetected = (exitDist >= MIN_DETECT_CM && exitDist < DETECT_THRESHOLD_CM);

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

  // Entry detection: allowed only when slots > 0
  if (entryHitCount >= REQUIRED_HITS) {
    entryHitCount = 0;
    if (slot > 0 && !entryGateOpen && (now - lastEntryTriggerMs >= SENSOR_COOLDOWN_MS)) {
      slot--;
      lastEntryTriggerMs = now;
      entryServo.write(entryOpenAngle);
      entryGateOpen = true;
      entryCloseAtMs = now + GATE_OPEN_MS;
      sendSlotsReport();
    } else if (slot <= 0 && (now - lastEntryTriggerMs >= SENSOR_COOLDOWN_MS)) {
      lastEntryTriggerMs = now;
      entryServo.write(entryClosedAngle);
      sendSlotsReport();
    }
  }

  // Exit detection: always open gate on detection, cap slot count at MAX_SLOTS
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

  delay(50);
}