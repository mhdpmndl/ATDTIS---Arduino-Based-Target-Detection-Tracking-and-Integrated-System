#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <SoftwareSerial.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// Hardware
#define TFT_CS       10
#define TFT_DC        9
#define TFT_RST       8

#define TRIG_PIN      7
#define ECHO_PIN     12
#define BUZZER_PIN    6

#define SOLENOID_PIN  4
#define BUTTON_PIN    5

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
SoftwareSerial link(2, 3); // Arduino RX, TX

// 2D radar geometry
const int cx = 64;
const int cy = 85;
const int radius = 55;

const int RADAR_MIN_ANGLE = 45;
const int RADAR_MAX_ANGLE = 135;

int angle = 45;
float displayAngle = 45.0;

const unsigned long SWEEP_STEP_INTERVAL = 15;
const float SWEEP_STEP_DEG = 1.0;
unsigned long lastSweepStep = 0;

// Distance and target display
long distanceCM = -1;

struct TrailPoint {
  int x;
  int y;
  unsigned long timeStamp;
  bool valid;
};

TrailPoint trail[5];

bool targetDetected = false;
bool everInRange = false;               // an object has been inside range at some point
unsigned long lastInRangeTime = 0;      // last moment an object was inside range
unsigned long lastTargetTrail = 0;
unsigned long lastWarning = 0;

const unsigned long OUT_HOLD_MS = 3000; // how long "OBJECT OUT OF RANGE!" stays before "NO OBJECT..."

// Solenoid pulse (1 second per launch)
bool solenoidPulseActive = false;
unsigned long solenoidPulseStart = 0;
const unsigned long SOLENOID_PULSE_MS = 1000;

// Projectile model (from the mathematical specification)
//   O = (0,0)  : ultrasonic sensor (radar centre)
//   P = (10,0) : solenoid / rotation axis (second centre)
//   Projectile line is drawn from P towards the target at 3 cm / 0.1 s
const float LAUNCHER_X       = 10.0;    // cm
const float PROJ_STEP_CM     = 3.0;     // cm per tick
const unsigned long PROJ_TICK_MS = 100; // tick = 0.1 s

// Sensor confirmation tolerances (tune to your hardware)
const float PROJ_ANGLE_TOL   = 5.0;     // degrees
const float PROJ_DIST_TOL    = 2.5;     // cm
const unsigned long PROJ_SEEN_HOLD_MS = 600; // sweep needs time to come back
const byte  LAUNCHED_TICKS   = 3;       // "LAUNCHED" text is shown for the first 0.3 s
const unsigned long REACHED_HOLD_MS = 3000;

enum ProjState { PROJ_IDLE, PROJ_LAUNCHED, PROJ_TRAJ, PROJ_REACHED, PROJ_SWAYED };
ProjState projState = PROJ_IDLE;

float projTotal = 0;                    // total distance P -> target
float projUx = 0, projUy = 0;           // unit direction P -> target
float projTargetX = 0, projTargetY = 0; // target in cm (O-centred)
unsigned long projStart = 0;
unsigned long projTicks = 0;
unsigned long projReachedTime = 0;
unsigned long lastProjSeen = 0;
bool projOnTrack = false;
bool projDraw = false;
int projPx = 0, projPy = 0;

// Sway detection: after the projectile has been on its path for a few ticks,
// the sensor looks at the expected spot and does not find it -> swayed away
const byte SWAY_ARM_TICKS  = 3;         // ticks on path before sway can be declared
const byte SWAY_MISS_TICKS = 2;         // missed checks (sensor looking, nothing there)
byte projOnTrackTicks = 0;
byte projMissTicks = 0;
int projDrawX = 0, projDrawY = 0;       // last drawn triangle position
bool projDrawnValid = false;

bool buttonPressed = false;

// Screen refresh
unsigned long lastRadarRefresh = 0;
const unsigned long refreshInterval = 5000;
bool forceInfoRedraw = true;

// Information panel
unsigned long lastTextUpdate = 0;
const unsigned long TEXT_UPDATE_INTERVAL = 100;

const int INFO_Y   = 90;
const int LINE_H   = 9;
const int VALUE_X  = 57;   // after "Distance:"

enum InfoState {
  S_NONE,
  S_IN_RANGE,
  S_OUT_NOLAUNCH,
  S_LAUNCHED,
  S_TRAJ,
  S_REACHED,
  S_OUT_LAUNCHED,
  S_OUT_TRAJ,
  S_OUT_REACHED,
  S_SWAYED
};

int infoY = INFO_Y;
int angleY = 0, distY = 0;

// Setup
void setup() {
  Serial.begin(9600);
  link.begin(57600);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(SOLENOID_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  digitalWrite(TRIG_PIN, LOW);
  digitalWrite(SOLENOID_PIN, LOW);

  tft.initR(INITR_BLACKTAB);
  tft.setRotation(2);

  for (int i = 0; i < 5; i++) {
    trail[i].valid = false;
  }

  drawStaticScreen();
}

// Main loop
void loop() {
  receiveData();

  distanceCM = readDistance();
  sendDistance();

  updateSweepSmoothing();
  updateSolenoid();
  classifyTarget();
  handleButton();
  updateProjectile();

  drawSweep();
  drawTrail();
  drawTarget();
  drawProjectile();
  updateInfo();

  if (millis() - lastRadarRefresh >= refreshInterval) {
    drawStaticScreen();
    lastRadarRefresh = millis();
  }
}

// Button: one launch per press, only when an object is in range
void handleButton() {
  static bool lastPressed = false;
  static unsigned long lastEdge = 0;

  bool pressed = (digitalRead(BUTTON_PIN) == LOW);
  buttonPressed = pressed;

  if (pressed != lastPressed && millis() - lastEdge > 30) {
    lastEdge = millis();
    if (pressed && targetDetected && projState == PROJ_IDLE) {
      launchProjectile();
    }
    lastPressed = pressed;
  }
}

void launchProjectile() {
  // Lock the target position (O-centred, cm)
  float th = radians((float)angle);
  projTargetX = distanceCM * cos(th);
  projTargetY = distanceCM * sin(th);

  float dx = projTargetX - LAUNCHER_X;
  float dy = projTargetY;
  projTotal = sqrt(dx * dx + dy * dy);
  if (projTotal < 0.01) projTotal = 0.01;
  projUx = dx / projTotal;
  projUy = dy / projTotal;

  projStart = millis();
  projTicks = 0;
  lastProjSeen = 0;
  projOnTrack = false;
  projDraw = false;
  projOnTrackTicks = 0;
  projMissTicks = 0;
  projDrawnValid = false;
  projState = PROJ_LAUNCHED;

  // Solenoid fires for one second
  digitalWrite(SOLENOID_PIN, HIGH);
  solenoidPulseActive = true;
  solenoidPulseStart = millis();

  link.println("Missile_launched.");
}

// Projectile tracking (checked every 0.1 s)
float cmToPx(float cm) {
  // same scale as the red target: 4..20 cm -> 10..radius pixels
  float r = 10.0 + (cm - 4.0) * (radius - 10) / 16.0;
  if (r < 0) r = 0;
  return r;
}

void updateProjectile() {
  unsigned long now = millis();

  if (projState == PROJ_IDLE) {
    return;
  }

  if (projState == PROJ_REACHED || projState == PROJ_SWAYED) {
    if (now - projReachedTime >= REACHED_HOLD_MS) {
      projState = PROJ_IDLE;
      projDraw = false;
    }
    return;
  }

  unsigned long ticks = (now - projStart) / PROJ_TICK_MS;
  if (ticks == projTicks) {
    return;                         // not yet the next 0.1 s step
  }
  projTicks = ticks;

  // s(t) = min(30 t, d)  ->  3 cm per tick
  float s = PROJ_STEP_CM * (float)projTicks;
  if (s > projTotal) s = projTotal;

  float ex = LAUNCHER_X + s * projUx;
  float ey = s * projUy;
  float dO = sqrt(ex * ex + ey * ey);          // distance of endpoint from sensor
  float bearing = degrees(atan2(ey, ex));      // direction of endpoint seen from sensor

  if (dO > 0.01) {
    float r = cmToPx(dO);
    projPx = cx + (int)(r * ex / dO);
    projPy = cy - (int)(r * ey / dO);
  }

  if (s >= projTotal) {
    projState = PROJ_REACHED;
    projReachedTime = now;
    projDraw = true;
    return;
  }

  // Does the HC-SR04 currently see it where the model says it should be?
  bool match = (distanceCM > 0 &&
                fabs((float)distanceCM - dO) <= PROJ_DIST_TOL &&
                fabs((float)angle - bearing) <= PROJ_ANGLE_TOL);
  if (match) {
    lastProjSeen = now;
  }

  // The sensor only scans 45..135 deg. Outside that sector the projectile is
  // not visible to it, so the calculated position is trusted there.
  bool visible = (bearing >= RADAR_MIN_ANGLE - PROJ_ANGLE_TOL &&
                  bearing <= RADAR_MAX_ANGLE + PROJ_ANGLE_TOL);

  // Is the sensor currently pointing at the spot where the projectile should be?
  bool looking = visible && fabs((float)angle - bearing) <= PROJ_ANGLE_TOL;
  if (match) {
    projMissTicks = 0;
  } else if (looking && projOnTrackTicks >= SWAY_ARM_TICKS) {
    projMissTicks++;
  }

  if (projMissTicks >= SWAY_MISS_TICKS) {
    // Projectile has swayed away: erase its triangle (if it was drawn)
    if (projDrawnValid) {
      tft.fillRect(projDrawX - 3, projDrawY - 3, 7, 6, ST77XX_BLACK);
      projDrawnValid = false;
    }
    projDraw = false;
    projOnTrack = false;
    projState = PROJ_SWAYED;
    projReachedTime = now;
    return;
  }

  projOnTrack = (!visible) || (lastProjSeen != 0 && now - lastProjSeen <= PROJ_SEEN_HOLD_MS);
  if (projOnTrack && projOnTrackTicks < 255) projOnTrackTicks++;
  projDraw = projOnTrack;

  projState = (projTicks >= LAUNCHED_TICKS && projOnTrack) ? PROJ_TRAJ : PROJ_LAUNCHED;
}

void drawProjectile() {
  if (!projDraw) {
    return;
  }
  // small yellow triangle, about the size of the red dot
  tft.fillTriangle(projPx, projPy - 3, projPx - 3, projPy + 2, projPx + 3, projPy + 2, ST77XX_YELLOW);
  projDrawX = projPx;
  projDrawY = projPy;
  projDrawnValid = true;
}

// Static screen and radar grid
void drawStaticScreen() {
  tft.fillScreen(ST77XX_BLACK);
  drawRadarGrid();

  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(4, 24);
  tft.print("45");

  tft.setCursor(59, 24);
  tft.print("90");

  tft.setCursor(108, 24);
  tft.print("135");

  forceInfoRedraw = true;   // text panel was wiped, redraw it
}

void drawRadarGrid() {
  tft.drawLine(cx - radius, cy, cx + radius, cy, ST77XX_GREEN);

  for (int r = 10; r <= 50; r += 10) {
    drawSemiCircle(r);
  }

  drawSectorBoundary(RADAR_MIN_ANGLE);
  drawSectorBoundary(RADAR_MAX_ANGLE);
}

void drawSemiCircle(int r) {
  for (int a = 0; a <= 180; a++) {
    float rad = radians(a);
    int x = cx + (int)(r * cos(rad));
    int y = cy - (int)(r * sin(rad));
    tft.drawPixel(x, y, ST77XX_GREEN);
  }
}

void drawSectorBoundary(int a) {
  float rad = radians(a);
  int x = cx + (int)(radius * cos(rad));
  int y = cy - (int)(radius * sin(rad));
  tft.drawLine(cx, cy, x, y, tft.color565(0, 100, 0));
}

// Serial communication
//   A<angle>  : angle from the sensor/servo controller
//   D<cm>     : distance sent by this controller
void receiveData() {
  static char buffer[16];
  static byte idx = 0;
  while (link.available()) {
    char c = link.read();
    if (c == '\n' || c == '\r') {
      if (idx == 0) {
        continue;
      }
      buffer[idx] = '\0';
      if (buffer[0] == 'A') {
        int receivedAngle = atoi(buffer + 1);
        angle = constrain(receivedAngle, RADAR_MIN_ANGLE, RADAR_MAX_ANGLE);
      }
      idx = 0;
    } else if (idx < sizeof(buffer) - 1) {
      buffer[idx++] = c;
    } else {
      idx = 0;
    }
  }
}

void sendDistance() {
  link.print("D");
  link.println(distanceCM);
}

// Ultrasonic distance measurement
long readDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 30000UL);

  if (duration == 0) {
    return -1;
  }

  return (long)(duration * 0.0343 / 2.0);
}

// Solenoid timing
void updateSolenoid() {
  if (solenoidPulseActive && millis() - solenoidPulseStart >= SOLENOID_PULSE_MS) {
    digitalWrite(SOLENOID_PIN, LOW);
    solenoidPulseActive = false;
  }
}

// Target classification
void classifyTarget() {
  targetDetected =
    (distanceCM >= 4 && distanceCM <= 20 &&
     angle >= RADAR_MIN_ANGLE && angle <= RADAR_MAX_ANGLE);

  if (targetDetected) {
    everInRange = true;
    lastInRangeTime = millis();
  }
}

// Smooth sweep line
void updateSweepSmoothing() {
  if (millis() - lastSweepStep < SWEEP_STEP_INTERVAL) {
    return;
  }

  lastSweepStep = millis();

  float diff = (float)angle - displayAngle;

  if (fabs(diff) <= SWEEP_STEP_DEG) {
    displayAngle = angle;
  } else if (diff > 0) {
    displayAngle += SWEEP_STEP_DEG;
  } else {
    displayAngle -= SWEEP_STEP_DEG;
  }

  displayAngle = constrain(displayAngle, RADAR_MIN_ANGLE, RADAR_MAX_ANGLE);
}

void drawSweep() {
  float rad = radians(displayAngle);
  int x = cx + (int)(radius * cos(rad));
  int y = cy - (int)(radius * sin(rad));

  tft.drawLine(cx, cy, x, y, ST77XX_CYAN);
}

// Target trail and target marker
void addTrail(int x, int y) {
  for (int i = 4; i > 0; i--) {
    trail[i] = trail[i - 1];
  }

  trail[0].x = x;
  trail[0].y = y;
  trail[0].timeStamp = millis();
  trail[0].valid = true;
}

void drawTrail() {
  for (int i = 0; i < 5; i++) {
    if (!trail[i].valid) {
      continue;
    }

    if (millis() - trail[i].timeStamp > 5000) {
      trail[i].valid = false;
      continue;
    }

    tft.drawPixel(trail[i].x, trail[i].y, ST77XX_RED);
  }
}

void drawTarget() {
  if (!targetDetected) {
    return;
  }

  int r = map(distanceCM, 4, 20, 10, radius);
  float rad = radians(angle);

  int x = cx + (int)(r * cos(rad));
  int y = cy - (int)(r * sin(rad));

  if (millis() - lastTargetTrail >= 100) {
    addTrail(x, y);
    lastTargetTrail = millis();
  }

  tft.fillCircle(x, y, 2, ST77XX_RED);
  tft.drawLine(x - 4, y, x + 4, y, ST77XX_RED);
  tft.drawLine(x, y - 4, x, y + 4, ST77XX_RED);

  if (millis() - lastWarning >= 1000) {
    warning();
    lastWarning = millis();
  }
}

// Information panel
void seg(const char* s, uint16_t color) {
  tft.setTextColor(color);
  tft.print(s);
}

void nl() {
  infoY += LINE_H;
  tft.setCursor(0, infoY);
}

InfoState computeInfoState() {
  if (projState == PROJ_SWAYED) {
    return S_SWAYED;
  }

  if (projState != PROJ_IDLE) {
    if (targetDetected) {
      if (projState == PROJ_LAUNCHED) return S_LAUNCHED;
      if (projState == PROJ_TRAJ)     return S_TRAJ;
      return S_REACHED;
    } else {
      if (projState == PROJ_LAUNCHED) return S_OUT_LAUNCHED;
      if (projState == PROJ_TRAJ)     return S_OUT_TRAJ;
      return S_OUT_REACHED;
    }
  }

  if (targetDetected) {
    return S_IN_RANGE;
  }
  if (everInRange && millis() - lastInRangeTime < OUT_HOLD_MS) {
    return S_OUT_NOLAUNCH;
  }
  return S_NONE;
}

// Draws the heading, the Angle/Distance labels and any footer text.
// Called only when the state changes.
void drawInfoHeader(InfoState s) {
  const uint16_t W = ST77XX_WHITE;
  const uint16_t G = ST77XX_GREEN;
  const uint16_t R = ST77XX_RED;
  const uint16_t C = ST77XX_CYAN;
  const uint16_t Y = ST77XX_YELLOW;
  const uint16_t B = ST77XX_BLUE;
  const uint16_t M = ST77XX_MAGENTA;

  tft.fillRect(0, INFO_Y - 2, 128, 160 - (INFO_Y - 2), ST77XX_BLACK);
  tft.setTextSize(1);
  infoY = INFO_Y;
  tft.setCursor(0, infoY);

  bool footerCyan = false;
  bool footerWhite = false;

  switch (s) {
    case S_NONE:
      seg("NO OBJECT INSIDE", W); nl();
      seg("RANGE", G); seg(".", W); nl();
      return;                                   // no angle/distance for this state

    case S_IN_RANGE:
      seg("OBJECT IN ", W); seg("RANGE", R); seg("!", W); nl();
      footerCyan = true;
      break;

    case S_OUT_NOLAUNCH:
      seg("OBJECT OUT OF", G); nl();
      seg("RANGE!", G); nl();
      break;

    case S_LAUNCHED:
      seg("PROJECTILE IS", Y); nl();
      seg("LAUNCHED!", Y); nl();
      break;

    case S_TRAJ:
      seg("PROJECTILE", G); seg(" IS", Y); nl();
      seg("IN ITS TRAJECTORY!", Y); nl();
      break;

    case S_REACHED:
      seg("PROJECTILE HAS", G); nl();
      seg("REACHED TARGET!", G); nl();
      break;

    case S_SWAYED:
      seg("PROJECTILE HAS", R); nl();
      seg("SWAYED AWAY!", R); nl();
      break;

    case S_OUT_LAUNCHED:
      seg("OBJECT OUT OF RANGE!", B); nl();
      seg("PROJECTILE IS", M); nl();
      seg("LAUNCHED!", M); nl();
      break;

    case S_OUT_TRAJ:
      seg("OBJECT OUT OF RANGE!", B); nl();
      seg("PROJECTILE IS", M); nl();
      seg("IN ITS TRAJECTORY!", M); nl();
      footerWhite = true;
      break;

    case S_OUT_REACHED:
      seg("PROJECTILE HAS", Y); nl();
      seg("REACHED POSITION", Y); nl();
      seg("OF THE BODY!", Y); nl();
      footerWhite = true;
      break;
  }

  // Angle / Distance labels
  angleY = infoY;
  distY = infoY + LINE_H;
  tft.setCursor(0, angleY);
  seg("Angle:", W);
  tft.setCursor(0, distY);
  seg("Distance:", W);

  // Footer
  infoY = distY + LINE_H;
  tft.setCursor(0, infoY);
  if (footerCyan) {
    seg("GIVE THE COMMAND", C); nl();
    seg("TO LAUNCH!", C);
  } else if (footerWhite) {
    seg("GIVE COMMAND", W); nl();
    seg("TO LAUNCH", W);
  }
}

void updateInfo() {
  static InfoState prevState = S_NONE;
  static bool firstDraw = true;
  static int prevAngle = -1;
  static long prevDistanceCM = -2;

  if (millis() - lastTextUpdate < TEXT_UPDATE_INTERVAL) {
    return;
  }
  lastTextUpdate = millis();

  InfoState s = computeInfoState();

  if (forceInfoRedraw || firstDraw || s != prevState) {
    drawInfoHeader(s);
    prevState = s;
    prevAngle = -1;
    prevDistanceCM = -2;
    forceInfoRedraw = false;
    firstDraw = false;
  }

  if (s == S_NONE) {
    return;
  }

  tft.setTextSize(1);

  if (angle != prevAngle) {
    tft.fillRect(VALUE_X, angleY, 128 - VALUE_X, 8, ST77XX_BLACK);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(VALUE_X, angleY);
    tft.print(angle);
    prevAngle = angle;
  }

  if (distanceCM != prevDistanceCM) {
    tft.fillRect(VALUE_X, distY, 128 - VALUE_X, 8, ST77XX_BLACK);
    tft.setTextColor(ST77XX_WHITE);
    tft.setCursor(VALUE_X, distY);
    if (distanceCM > 0) {
      tft.print(distanceCM);
    } else {
      tft.print("---");
    }
    prevDistanceCM = distanceCM;
  }
}

// Buzzer warning
void warning() {
  tone(BUZZER_PIN, 2000, 100);
}
