#include <Servo.h>

// Number of fingers/servos
const int NUM_SERVOS = 5;

// Signal pins: Thumb, Index, Middle, Ring, Pinky
const int SERVO_PINS[NUM_SERVOS] = {3, 5, 6, 9, 10};

// Direction config: true = reversed (165 open -> 15 closed), false = normal (15 open -> 165 closed)
// Only Index (S2) is normal; Thumb, Middle, Ring, and Pinky are reversed
const bool IS_REVERSED[NUM_SERVOS] = {true, false, true, true, true};

// Safe mechanical angle limits (Course Safety Rule 3)
const int MIN_ANGLE = 15;
const int MAX_ANGLE = 165;

// Smooth stepping settings (tune if needed)
const int STEP_SIZE = 2;                 // Degrees moved per update
const unsigned long STEP_INTERVAL = 10;  // Milliseconds between steps

Servo servos[NUM_SERVOS];

// Track current and target logical angles (15 = Open, 165 = Closed)
int currentAngles[NUM_SERVOS] = {15, 15, 15, 15, 15};
int targetAngles[NUM_SERVOS]  = {15, 15, 15, 15, 15};

unsigned long lastStepTime = 0;

// Serial parsing buffer
String inputBuffer = "";
bool readingPacket = false;

void writePhysicalAngle(int index, int logicalAngle) {
  int safeAngle = constrain(logicalAngle, MIN_ANGLE, MAX_ANGLE);
  int physicalAngle = IS_REVERSED[index] ? (180 - safeAngle) : safeAngle;
  servos[index].write(physicalAngle);
}

void parseAndSetTargets(String packet) {
  int startIdx = 0;

  // Split comma-separated values: a1,a2,a3,a4,a5
  for (int i = 0; i < NUM_SERVOS; i++) {
    int commaIdx = packet.indexOf(',', startIdx);
    String token;

    if (i < NUM_SERVOS - 1) {
      if (commaIdx == -1) return; // Invalid packet format, ignore
      token = packet.substring(startIdx, commaIdx);
      startIdx = commaIdx + 1;
    } else {
      token = packet.substring(startIdx);
    }

    // Clamp and update target angle
    targetAngles[i] = constrain(token.toInt(), MIN_ANGLE, MAX_ANGLE);
  }
}

void updateSmoothMotion() {
  unsigned long now = millis();
  if (now - lastStepTime < STEP_INTERVAL) return;
  lastStepTime = now;

  for (int i = 0; i < NUM_SERVOS; i++) {
    if (currentAngles[i] == targetAngles[i]) continue;

    if (currentAngles[i] < targetAngles[i]) {
      currentAngles[i] += STEP_SIZE;
      if (currentAngles[i] > targetAngles[i]) currentAngles[i] = targetAngles[i];
    } else {
      currentAngles[i] -= STEP_SIZE;
      if (currentAngles[i] < targetAngles[i]) currentAngles[i] = targetAngles[i];
    }

    writePhysicalAngle(i, currentAngles[i]);
  }
}

void setup() {
  Serial.begin(115200);

  // Attach all servos and initialize to Open Palm (15 degrees)
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(SERVO_PINS[i]);
    writePhysicalAngle(i, currentAngles[i]);
  }

  Serial.println("=== 5-DOF Robotic Hand (Smooth Mode) Ready ===");
  Serial.println("Send: <a1,a2,a3,a4,a5> (15=Open, 165=Closed)");
}

void loop() {
  // 1. Read incoming serial packets without blocking
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '<') {
      inputBuffer = "";
      readingPacket = true;
    } else if (c == '>' && readingPacket) {
      readingPacket = false;
      parseAndSetTargets(inputBuffer);
    } else if (readingPacket) {
      inputBuffer += c;
    }
  }

  // 2. Step servos smoothly toward target angles
  updateSmoothMotion();
}