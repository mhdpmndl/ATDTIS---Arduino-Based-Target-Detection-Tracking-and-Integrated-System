#include <Servo.h>
#include <SoftwareSerial.h>
#include <math.h>

SoftwareSerial link(2, 3); // RX, TX
Servo Servo1; // Radar Servo
Servo Servo2; // Launcher azimuth Servo
Servo Servo3; // Launcher reloader

// GEOMETRY
const float LAUNCHER_OFFSET = -10.0; // 10 cm to the left of the radar (x = -10 cm)

// DATA & STATE VARIABLES
long distance = -1;
int targetAngle = 0;

// NON-BLOCKING SWEEP SETTINGS
const int SWEEP_INTERVAL = 18;
const int SEND_INTERVAL = 36;
unsigned long lastSweepTick = 0;
unsigned long lastAngleSend = 0;

int currentRadarAngle = 45;
int sweepDirection = 1; // 1 = Up (45->135), -1 = Down (135->45)

// SERVO 2 SMOOTH MOTION SETTINGS
const int S2_INTERVAL = 1;   // ms per 1 degree step (bigger = slower and smoother)
const int S2_DEADBAND = 2;    // ignore target changes smaller than this (degrees)
const int S2_SMOOTH_NUM = 1;  // azimuth low-pass filter: new = old + (raw-old)*NUM/DEN
const int S2_SMOOTH_DEN = 2;  // (1/2 = 50% blend of the new reading)

int s2Current = 90;           // angle the servo is currently commanded to
int s2Target = 90;            // angle we want to reach
float s2Filtered = 90.0;      // filtered azimuth
unsigned long lastS2Tick = 0;

// NON-BLOCKING SERVO 3 TIMING
enum Servo3State { IDLE, WAITING_FOR_180, WAITING_FOR_0 };
Servo3State s3State = IDLE;
unsigned long s3Timer = 0;

// FUNCTION DECLARATIONS
void processRadarSweep();
void moveRadar(int pos);
void sendAngle(int angle);
void receiveSerialData();
void handleServo3Sequence();
void updateServo2();
void printGeometry();

// SETUP
void setup() {
  Serial.begin(115200);
  link.begin(57600);

  Servo1.attach(10);
  Servo2.attach(8);
  Servo3.attach(9);

  Servo1.write(0); // Start centered (90 degrees)
  Servo2.write(s2Current);
  Servo3.write(0);  // Base position
  delay(500);

  Serial.println("ATDTIS Launcher Arduino Started (Smooth Servo2)");
}

// MAIN LOOP
void loop() {
  processRadarSweep();
  receiveSerialData();
  handleServo3Sequence();
  updateServo2();
}

// NON-BLOCKING SWEEP CONTROL
void processRadarSweep() {
  if (millis() - lastSweepTick >= SWEEP_INTERVAL) {
    lastSweepTick = millis();

    moveRadar(currentRadarAngle);

    currentRadarAngle += sweepDirection;

    if (currentRadarAngle >= 135) {
      currentRadarAngle = 135;
      sweepDirection = -1;
    } else if (currentRadarAngle <= 45) {
      currentRadarAngle = 45;
      sweepDirection = 1;
    }
  }
}

// RADAR MOVEMENT & TRACKING
void moveRadar(int pos) {
  Servo1.write(pos);

  if (millis() - lastAngleSend >= SEND_INTERVAL) {
    sendAngle(pos);
    lastAngleSend = millis();
  }

  // Target detection window
  if (distance >= 4 && distance <= 20) {
    targetAngle = pos;
    printGeometry();
    distance = -1; // Reset to prevent multi-firing loops on same scan point
  }
  else {
    targetAngle = 0;
  }
}

// SEND RADAR ANGLE
void sendAngle(int angle) {
  link.print("A");
  link.println(angle);
}

// RECEIVE SERIAL COMMANDS & DATA
void receiveSerialData() {
  static char buffer[32];
  static byte index = 0;

  while (link.available()) {
    char c = link.read();
    if (c == '\n' || c == '\r') {
      if (index > 0) {
        buffer[index] = '\0';

        // Check for Distance packet
        if (buffer[0] == 'D') {
          distance = atol(buffer + 1);
        }
        // Check for launch string command
        else if (strcmp(buffer, "Missile_launched.") == 0) {
          Serial.println("Command Received: Missile launched. Starting Servo3 sequence...");
          if (s3State == IDLE) {
            s3State = WAITING_FOR_180;
            s3Timer = millis(); // Start the 1-second countdown
          }
        }
        index = 0;
      }
    } else {
      if (index < sizeof(buffer) - 1) {
        buffer[index++] = c;
      } else {
        index = 0;
      }
    }
  }
}

// NON-BLOCKING SERVO 3 CONTROL
void handleServo3Sequence() {
  switch (s3State) {
    case IDLE:
      break;

    case WAITING_FOR_180:
      if (millis() - s3Timer >= 1000) {
        Servo3.write(180);
        Serial.println("Servo3 -> 180 degrees");
        s3State = WAITING_FOR_0;
        s3Timer = millis();
      }
      break;

    case WAITING_FOR_0:
      if (millis() - s3Timer >= 2000) {
        Servo3.write(0);
        Serial.println("Servo3 -> 0 degrees (Sequence Complete)");
        s3State = IDLE;
      }
      break;
  }
}

// SERVO 2 SMOOTH SLEW (1 degree per S2_INTERVAL ms)
void updateServo2() {
  if (millis() - lastS2Tick < S2_INTERVAL) return;
  lastS2Tick = millis();

  if (s2Current < s2Target) {
    s2Current++;
  } else if (s2Current > s2Target) {
    s2Current--;
  } else {
    return; // already there, send nothing
  }

  Servo2.write(s2Current);
}

// PRINT & EXECUTE CORRECTED GEOMETRY
void printGeometry() {
  float theta = radians(targetAngle);

  float targetX = (float)distance * cos(theta);
  float targetY = (float)distance * sin(theta);

  float x_rel = targetX - LAUNCHER_OFFSET; // target X relative to launcher at (-10, 0)
  float y_rel = targetY;

  float truePath = sqrt((x_rel * x_rel) + (y_rel * y_rel));
  float launcherAzimuth = atan2(y_rel, x_rel) * 180.0 / PI;

  // Low-pass filter the azimuth so noisy distance readings don't make Servo2 jump
  s2Filtered += (launcherAzimuth - s2Filtered) * S2_SMOOTH_NUM / S2_SMOOTH_DEN;

  int newTarget = constrain((int)round(s2Filtered), 0, 180);

  // Deadband: ignore tiny changes
  if (abs(newTarget - s2Target) >= S2_DEADBAND) {
    s2Target = newTarget; // updateServo2() will move there smoothly
  }

  Serial.println();
  Serial.println("----- GEOMETRY -----");
  Serial.print("Target Position: X=");
  Serial.print(targetX, 1);
  Serial.print(", Y=");
  Serial.println(targetY, 1);
  Serial.print("True Distance from Launcher: ");
  Serial.print(truePath, 1);
  Serial.println(" cm");
  Serial.print("Raw Launcher Azimuth: ");
  Serial.print(launcherAzimuth, 1);
  Serial.println(" deg");
  Serial.print("Servo2 Target: ");
  Serial.print(s2Target);
  Serial.println(" deg");
}
