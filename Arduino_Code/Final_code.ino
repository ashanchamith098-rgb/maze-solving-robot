

#include <AccelStepper.h>

#define TEST_MODE     0
#define DEBUG_PRINT   1       // status over Serial 115200 (set 0 for competition)

// ----- target colour: COLOR_RED, COLOR_GREEN or COLOR_BLUE -----
#define COLOR_RED     0
#define COLOR_GREEN   1
#define COLOR_BLUE    2
#define TARGET_COLOR  COLOR_RED

#define RESUME_AFTER_SPIN  false

#define INVERT_LEFT_MOTOR   false
#define INVERT_RIGHT_MOTOR  false

#define INVERT_TURNS        false

#define SWAP_MOTORS         true

// ---------------- PINS ----------------
#define LEFT_STEP   2
#define LEFT_DIR    3
#define RIGHT_STEP  4
#define RIGHT_DIR   5

#define FRONT_ECHO  9
#define FRONT_TRIG  10
#define LEFT_ECHO   50
#define LEFT_TRIG   51
#define RIGHT_ECHO  48
#define RIGHT_TRIG  49

#define TCS_S0      22
#define TCS_S1      23
#define TCS_S2      24
#define TCS_S3      25
#define TCS_OUT     26

//  ROBOT DIMENSIONS
const float WHEEL_DIAMETER_CM = 6.5;
const float TRACK_CM          = 12.5;     // distance between the wheels
const int   STEPS_PER_REV     = 200;
const int   MICROSTEPS        = 16;

const float WHEEL_CIRC_CM = PI * WHEEL_DIAMETER_CM;
const float STEPS_PER_CM  = (STEPS_PER_REV * (float)MICROSTEPS) / WHEEL_CIRC_CM;   // ~156.7

const float TURN_90_CAL  = 1.00;
const float TURN_180_CAL = 1.00;
const float TURN_360_CAL = 1.00;
const float TURN_720_CAL = 1.00;          // the 720 degree spin

const float LEFT_TURN_DEG  = 180.0;
const float RIGHT_TURN_DEG = 180.0;
const float BACK_TURN_DEG  = 360.0;

//  SPEED / ACCELERATION   (cm/s and cm/s^2 at the wheel)
const float CRUISE_CMS      = 22.0;   // straight-line speed (18 cm/s = ~2800 steps/s)
const float APPROACH_CMS    = 7.0;    // speed when close to a wall in front
const float ACCEL_CMS2      = 40.0;
const float BRAKE_CMS2      = 60.0;   // used by smoothStop()
const float TURN_CMS        = 12.0;   // wheel speed during maze turns
const float TURN_ACCEL_CMS2 = 40.0;
const float SPIN_CMS        = 15.0;   // wheel speed during the 720 spin
const float SPIN_ACCEL_CMS2 = 40.0;
const float MIN_CMS         = 3.0;    // lowest speed inside a profile
const float MAX_STEP_RATE   = 4500;   // safety clamp (steps/s)

//  DISTANCES (cm)

const float LEFT_TARGET_CM   = 7.5;  // wanted distance to the left wall (constant)
const float RIGHT_TARGET_CM  = 7.5;  // distance to the RIGHT wall, used only when there is no left wall
const float RIGHT_FOLLOW_MAX_CM = 35.0; // right reading below this = a right wall exists to steer by
const float FRONT_BLOCKED_CM = 5.0;  // front closer than this = blocked
const float FRONT_SLOW_CM    = 20.0;  // start slowing down inside this distance
const float RIGHT_OPEN_CM    = 20.0;  // right reading above this = open
const float LEFT_OPEN_CM     = 25.0;  // must be well above LEFT_TARGET_CM (otherwise it would flicker)

const float NO_STEER_FRONT_CM   = 30.0; // wall closer than this ahead: no side steering
const float JUNCTION_FORWARD_CM = 25.0; // roll forward after the left wall disappears
const float EXIT_CM             = 25.0; // after a decision: ignore the left opening

// Wall-follow controller
const float KP            = 1.0;   // (cm/s speed correction) per cm of error
const float KD            = 0.5;   // per (cm/s) of change of the error
const float MAX_CORR_CMS  = 6.0;
const float CORR_SLEW     = 15.0;  // how fast the correction may change (cm/s per s)

//  ULTRASONIC SETTINGS

const float         MAX_CM          = 150.0;
const unsigned long SONAR_GAP_MS    = 25;
const unsigned long RISE_TIMEOUT_US = 5000;
const unsigned long FALL_TIMEOUT_US = 9000;
const uint8_t       SETTLE_SAMPLES  = 2;
const unsigned long SETTLE_MIN_MS   = 250;

//  TCS3200 COLOUR SENSOR SETTINGS

#define TCS_SCALE_PCT   2

const uint8_t       COLOR_EDGES         = 8;      // periods averaged per colour channel
const unsigned long COLOR_SETTLE_US     = 400;    // wait after switching the colour filter
const unsigned long COLOR_TIMEOUT_US    = 15000;  // give up on a channel after 15 ms (very dark)
const unsigned long COLOR_CH_GAP_MS     = 3;      // pause between channels
const unsigned long COLOR_FRAME_GAP_MS  = 20;     // pause between R-G-B frames

#define COLOR_BASELINE_AUTO  1
const float WHITE_HZ_FIXED[3] = { 0, 0, 0 };       // R, G, B in Hz (only used if AUTO = 0)
const uint8_t BASELINE_FRAMES = 12;

const float COLOR_RATIO        = 1.6;
const float COLOR_MIN_SIGNAL   = 0.25;

const uint8_t COLOR_PRE_HITS        = 2;   // frames in a row while moving before we stop
const uint8_t COLOR_CONFIRM_FRAMES  = 5;   // frames taken while stopped
const uint8_t COLOR_CONFIRM_NEEDED  = 4;   // how many of them must be the target colour
const uint8_t LOCKOUT_FRAMES        = 8;   // (RESUME_AFTER_SPIN) frames without target to re-arm

//  GLOBALS

#if SWAP_MOTORS
  #define ML_STEP RIGHT_STEP
  #define ML_DIR  RIGHT_DIR
  #define MR_STEP LEFT_STEP
  #define MR_DIR  LEFT_DIR
  #define ML_INV  INVERT_RIGHT_MOTOR
  #define MR_INV  INVERT_LEFT_MOTOR
#else
  #define ML_STEP LEFT_STEP
  #define ML_DIR  LEFT_DIR
  #define MR_STEP RIGHT_STEP
  #define MR_DIR  RIGHT_DIR
  #define ML_INV  INVERT_LEFT_MOTOR
  #define MR_INV  INVERT_RIGHT_MOTOR
#endif

AccelStepper motorL(AccelStepper::DRIVER, ML_STEP, ML_DIR);   // the robot's LEFT wheel
AccelStepper motorR(AccelStepper::DRIVER, MR_STEP, MR_DIR);   // the robot's RIGHT wheel

enum { S_FRONT = 0, S_LEFT = 1, S_RIGHT = 2 };
enum State {
  ST_IDLE, ST_FOLLOW, ST_ADVANCE, ST_STOPPING, ST_SETTLE, ST_TURN, ST_EXIT,
  ST_COLOR_STOP, ST_COLOR_CONFIRM, ST_SPIN720, ST_DONE
};
enum Direction { DIR_LEFT, DIR_STRAIGHT, DIR_RIGHT, DIR_BACK };

struct Sonar {
  uint8_t trig, echo;
  float hist[3];
  float dist;
  unsigned long count;
  unsigned long lastMs;
};

Sonar sonars[3] = {
  { FRONT_TRIG, FRONT_ECHO, { MAX_CM, MAX_CM, MAX_CM }, MAX_CM, 0, 0 },
  { LEFT_TRIG,  LEFT_ECHO,  { MAX_CM, MAX_CM, MAX_CM }, MAX_CM, 0, 0 },
  { RIGHT_TRIG, RIGHT_ECHO, { MAX_CM, MAX_CM, MAX_CM }, MAX_CM, 0, 0 }
};

const uint8_t SONAR_SEQ[] = { S_FRONT, S_LEFT, S_FRONT, S_LEFT, S_RIGHT };
const uint8_t SONAR_SEQ_LEN = sizeof(SONAR_SEQ);

enum SonarPhase { SP_IDLE, SP_WAIT_RISE, SP_WAIT_FALL };
SonarPhase    sonarPhase   = SP_IDLE;
uint8_t       sonarSeqIdx  = 0;
uint8_t       curSonar     = 0;
unsigned long sonarTStart  = 0;
unsigned long sonarTRise   = 0;
unsigned long sonarDoneMs  = 0;

// colour sensor
enum ColorPhase { CP_IDLE, CP_SETTLE, CP_MEASURE };
ColorPhase    colorPhase   = CP_IDLE;
uint8_t       colorChan    = 0;            // 0 = red, 1 = green, 2 = blue
float         colorHz[3]   = { 0, 0, 0 };  // latest raw frequencies
float         colorScaled[3] = { 0, 0, 0 };
float         baseHz[3]    = { 0, 0, 0 };
unsigned long colorFrames  = 0;            // completed R-G-B frames
int8_t        colorSeen    = -1;           // colour identified in the last frame (-1 = none)
bool          colorTargetNow = false;
uint8_t       colorHits    = 0;            // consecutive target frames
bool          colorLockout = false;
uint8_t       lockoutClear = 0;
bool          colorPrev    = false;
uint8_t       colorEdges   = 0;
unsigned long colorTSetUs = 0, colorTStartUs = 0, colorTFirst = 0, colorTLast = 0, colorNextMs = 0;

float tgtL = 0, tgtR = 0, curL = 0, curR = 0;
float rampAcc = 0;                    // wheel ramp rate in steps/s^2 (set in setup)
bool  profileActive = false;          // true when a profiled move wrote the speeds directly

struct Move {
  int   dirL, dirR;
  long  totalSteps, startL, startR;
  float v, vmax, vmin, acc;           // steps/s, steps/s^2
} mv;

long STEPS_TURN_LEFT = 0, STEPS_TURN_RIGHT = 0, STEPS_TURN_BACK = 0;
long STEPS_TURN_90 = 0, STEPS_TURN_180 = 0, STEPS_TURN_360 = 0, STEPS_TURN_720 = 0;

State state = ST_IDLE;
unsigned long stateMs = 0;
unsigned long settleBase[3];
Direction pendingTurn = DIR_STRAIGHT;
long  exitStartPos = 0;
bool  leftWallSeen = false;

// colour confirmation
unsigned long confirmLastFrame = 0;
uint8_t confirmPos = 0, confirmTot = 0;
bool    confirmSkip = true;

// wall-follow memory
float corr = 0, corrTarget = 0, prevErr = 0;
unsigned long lastSteerCount = 0, lastSteerMs = 0, leftValidBase = 0, rightValidBase = 0;
int8_t steerSrc = 0;                 
unsigned long lastTickUs = 0, lastPrintMs = 0;

//  ULTRASONIC SENSORS 

float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) b = c;
  return (a > b) ? a : b;
}

void sonarFinish(float cm) {
  Sonar &s = sonars[curSonar];
  s.hist[2] = s.hist[1];
  s.hist[1] = s.hist[0];
  s.hist[0] = (cm > MAX_CM) ? MAX_CM : cm;
  s.dist    = median3(s.hist[0], s.hist[1], s.hist[2]);
  s.count++;
  s.lastMs  = millis();
  sonarDoneMs = s.lastMs;
  sonarPhase  = SP_IDLE;
}

// Reads front, left and right sensors. Call as often as possible.
void readSensors() {
  switch (sonarPhase) {
    case SP_IDLE:
      if (millis() - sonarDoneMs < SONAR_GAP_MS) return;
      if (digitalRead(sonars[curSonar].echo)) return;      // previous echo still ending
      curSonar = SONAR_SEQ[sonarSeqIdx];
      sonarSeqIdx = (sonarSeqIdx + 1) % SONAR_SEQ_LEN;
      digitalWrite(sonars[curSonar].trig, LOW);
      delayMicroseconds(2);
      digitalWrite(sonars[curSonar].trig, HIGH);
      delayMicroseconds(10);
      digitalWrite(sonars[curSonar].trig, LOW);
      sonarTStart = micros();
      sonarPhase  = SP_WAIT_RISE;
      break;

    case SP_WAIT_RISE:
      if (digitalRead(sonars[curSonar].echo)) {
        sonarTRise = micros();
        sonarPhase = SP_WAIT_FALL;
      } else if (micros() - sonarTStart > RISE_TIMEOUT_US) {
        sonarFinish(MAX_CM);
      }
      break;

    case SP_WAIT_FALL: {
      unsigned long t = micros();
      if (!digitalRead(sonars[curSonar].echo)) {
        sonarFinish((t - sonarTRise) / 58.0);
      } else if (t - sonarTRise > FALL_TIMEOUT_US) {
        sonarFinish(MAX_CM);
      }
      break;
    }
  }
}

inline float frontCm() { return sonars[S_FRONT].dist; }
inline float leftCm()  { return sonars[S_LEFT].dist;  }
inline float rightCm() { return sonars[S_RIGHT].dist; }

bool isPathOpen(uint8_t which) {
  switch (which) {
    case S_FRONT: return frontCm() > FRONT_BLOCKED_CM;
    case S_LEFT:  return leftCm()  > LEFT_OPEN_CM;
    case S_RIGHT: return rightCm() > RIGHT_OPEN_CM;
  }
  return false;
}

void setupColorSensor() {
  pinMode(TCS_S0, OUTPUT);
  pinMode(TCS_S1, OUTPUT);
  pinMode(TCS_S2, OUTPUT);
  pinMode(TCS_S3, OUTPUT);
  pinMode(TCS_OUT, INPUT);
#if TCS_SCALE_PCT == 100
  digitalWrite(TCS_S0, HIGH); digitalWrite(TCS_S1, HIGH);
#elif TCS_SCALE_PCT == 20
  digitalWrite(TCS_S0, HIGH); digitalWrite(TCS_S1, LOW);
#else   // 2 %
  digitalWrite(TCS_S0, LOW);  digitalWrite(TCS_S1, HIGH);
#endif
}

void setColorFilter(uint8_t ch) {
  switch (ch) {
    case 0: digitalWrite(TCS_S2, LOW);  digitalWrite(TCS_S3, LOW);  break;   // red
    case 1: digitalWrite(TCS_S2, HIGH); digitalWrite(TCS_S3, HIGH); break;   // green
    case 2: digitalWrite(TCS_S2, LOW);  digitalWrite(TCS_S3, HIGH); break;   // blue
  }
}

// Which colour do the scaled values show? 0/1/2 = red/green/blue, -1 = white, black or unclear
int8_t identifyColor(const float s[3]) {
  uint8_t m = 0;
  for (uint8_t i = 1; i < 3; i++) if (s[i] > s[m]) m = i;
  float second = 0;
  for (uint8_t i = 0; i < 3; i++) if (i != m && s[i] > second) second = s[i];
  if (s[m] < COLOR_MIN_SIGNAL) return -1;               // too dark
  if (s[m] > COLOR_RATIO * second) return (int8_t)m;    // clearly one colour
  return -1;                                            // white / mixed
}

bool isTargetColor(const float s[3]) {
  return identifyColor(s) == TARGET_COLOR;
}

void processColorFrame() {
  colorFrames++;
  bool baseOk = (baseHz[0] > 50 && baseHz[1] > 50 && baseHz[2] > 50);
  if (!baseOk) {
    colorSeen = -1; colorTargetNow = false; colorHits = 0;
    return;
  }
  for (uint8_t i = 0; i < 3; i++) colorScaled[i] = colorHz[i] / baseHz[i];
  colorSeen = identifyColor(colorScaled);
  colorTargetNow = (colorSeen == TARGET_COLOR);
  if (colorTargetNow) { if (colorHits < 255) colorHits++; }
  else colorHits = 0;

  if (colorLockout) {                      // only used with RESUME_AFTER_SPIN
    if (colorTargetNow) lockoutClear = 0;
    else if (++lockoutClear >= LOCKOUT_FRAMES) colorLockout = false;
  }
}

void colorFinish(float hz) {
  colorHz[colorChan] = hz;
  colorChan++;
  if (colorChan >= 3) {
    colorChan = 0;
    processColorFrame();
    colorNextMs = millis() + COLOR_FRAME_GAP_MS;
  } else {
    colorNextMs = millis() + COLOR_CH_GAP_MS;
  }
  colorPhase = CP_IDLE;
}

// Reads red, green and blue frequencies one after another. Call as often as possible.
void readColorRGB() {
  unsigned long nowUs = micros();
  switch (colorPhase) {
    case CP_IDLE:
      if ((long)(millis() - colorNextMs) < 0) return;
      setColorFilter(colorChan);
      colorTSetUs = nowUs;
      colorPhase  = CP_SETTLE;
      break;

    case CP_SETTLE:
      if (nowUs - colorTSetUs >= COLOR_SETTLE_US) {
        colorPrev    = digitalRead(TCS_OUT);
        colorEdges   = 0;
        colorTStartUs = nowUs;
        colorPhase   = CP_MEASURE;
      }
      break;

    case CP_MEASURE: {
      bool cur = digitalRead(TCS_OUT);
      if (cur && !colorPrev) {                       // rising edge
        if (colorEdges == 0) colorTFirst = nowUs;
        colorTLast = nowUs;
        colorEdges++;
        if (colorEdges > COLOR_EDGES) {              // COLOR_EDGES full periods measured
          colorPrev = cur;
          colorFinish((float)COLOR_EDGES * 1000000.0 / (float)(colorTLast - colorTFirst));
          return;
        }
      }
      colorPrev = cur;
      if (nowUs - colorTStartUs > COLOR_TIMEOUT_US) {
        float hz = 0;
        if (colorEdges >= 2) hz = (float)(colorEdges - 1) * 1000000.0 / (float)(colorTLast - colorTFirst);
        colorFinish(hz);
      }
      break;
    }
  }
}

// Measures the white floor (start cell) once at power-up. Robot must be standing still on white!
void calibrateColorBaseline() {
#if COLOR_BASELINE_AUTO
  float sum[3] = { 0, 0, 0 };
  uint8_t used = 0;
  unsigned long lastF = colorFrames;
  uint8_t skip = 3;                                   // first frames are unreliable
  while (used < BASELINE_FRAMES) {
    readColorRGB();
    if (colorFrames != lastF) {
      lastF = colorFrames;
      if (skip) { skip--; continue; }
      for (uint8_t i = 0; i < 3; i++) sum[i] += colorHz[i];
      used++;
    }
  }
  for (uint8_t i = 0; i < 3; i++) baseHz[i] = sum[i] / used;
#else
  for (uint8_t i = 0; i < 3; i++) baseHz[i] = WHITE_HZ_FIXED[i];
#endif
#if DEBUG_PRINT || TEST_MODE
  Serial.print(F("White baseline Hz  R:")); Serial.print(baseHz[0], 0);
  Serial.print(F(" G:")); Serial.print(baseHz[1], 0);
  Serial.print(F(" B:")); Serial.println(baseHz[2], 0);
  if (baseHz[0] < 50 || baseHz[1] < 50 || baseHz[2] < 50)
    Serial.println(F("WARNING: colour readings too low - check TCS3200 wiring / height / scaling. Colour detection is OFF."));
#endif
}

const __FlashStringHelper* colorName(int8_t c) {
  switch (c) {
    case 0:  return F("RED");
    case 1:  return F("GREEN");
    case 2:  return F("BLUE");
    default: return F("none");
  }
}

// =====================================================================
//  MOTORS
// =====================================================================
inline void sendStepPulses() {
  motorL.runSpeed();
  motorR.runSpeed();
}

float cmsToSteps(float cms) { return cms * STEPS_PER_CM; }

void setWheelSpeedsCms(float left, float right) {
  if (left  < 0) left  = 0;
  if (right < 0) right = 0;
  tgtL = constrain(cmsToSteps(left),  0.0f, MAX_STEP_RATE);
  tgtR = constrain(cmsToSteps(right), 0.0f, MAX_STEP_RATE);
}

void moveForward(float speedCms) { setWheelSpeedsCms(speedCms, speedCms); }

void slewWheels(float dt) {
  float dv = rampAcc * dt;
  curL += constrain(tgtL - curL, -dv, dv);
  curR += constrain(tgtR - curR, -dv, dv);
}

void applySpeeds() {
  motorL.setSpeed(curL);
  motorR.setSpeed(curR);
}

// Smooth stop. Returns true when both wheels have stopped.
bool smoothStop() {
  tgtL = 0;
  tgtR = 0;
  rampAcc = cmsToSteps(BRAKE_CMS2);
  return (fabs(curL) < 1.0 && fabs(curR) < 1.0);
}

long avgPos() { return (motorL.currentPosition() + motorR.currentPosition()) / 2; }

void moveStart(int dirL, int dirR, long steps, float vmaxCms, float accCms2, float startCms) {
  mv.dirL = dirL;
  mv.dirR = dirR;
  mv.totalSteps = steps;
  mv.startL = motorL.currentPosition();
  mv.startR = motorR.currentPosition();
  mv.vmax = cmsToSteps(vmaxCms);
  mv.vmin = cmsToSteps(MIN_CMS);
  mv.acc  = cmsToSteps(accCms2);
  mv.v    = max(cmsToSteps(startCms), mv.vmin);
}

// Trapezoid speed profile: accelerate, cruise, decelerate -> stops exactly at the end.
bool moveUpdate(float dt) {
  profileActive = true;
  long progress  = ((motorL.currentPosition() - mv.startL) * mv.dirL +
                    (motorR.currentPosition() - mv.startR) * mv.dirR) / 2;
  long remaining = mv.totalSteps - progress;
  if (remaining <= 0) {
    tgtL = tgtR = curL = curR = 0;
    return true;
  }
  float v = mv.v + mv.acc * dt;
  if (v > mv.vmax) v = mv.vmax;
  float vdec = sqrt(2.0 * mv.acc * (float)remaining);
  if (v > vdec) v = vdec;
  if (v < mv.vmin) v = mv.vmin;
  mv.v = v;
  curL = tgtL = mv.dirL * v;
  curR = tgtR = mv.dirR * v;
  return false;
}

#if INVERT_TURNS
  const int TURN_SIGN = -1;
#else
  const int TURN_SIGN = +1;
#endif

void turnLeft()  { moveStart(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_LEFT,  TURN_CMS, TURN_ACCEL_CMS2, 0); }
void turnRight() { moveStart(+TURN_SIGN, -TURN_SIGN, STEPS_TURN_RIGHT, TURN_CMS, TURN_ACCEL_CMS2, 0); }
void turn180()   { moveStart(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_BACK,  TURN_CMS, TURN_ACCEL_CMS2, 0); }
void turn360()   { moveStart(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_360,   TURN_CMS, TURN_ACCEL_CMS2, 0); }

// Two full rotations in place (720 degrees), smooth start and stop.
void performSpin720() {
  moveStart(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_720, SPIN_CMS, SPIN_ACCEL_CMS2, 0);
}

// =====================================================================
//  LEFT WALL FOLLOWING
// =====================================================================
void followLeftWall(float dt) {
  // 1) forward speed: slow down smoothly when a wall is ahead
  float v = CRUISE_CMS;
  float f = frontCm();
  if (f < FRONT_SLOW_CM) {
    float k = (f - FRONT_BLOCKED_CM) / (FRONT_SLOW_CM - FRONT_BLOCKED_CM);
    v = APPROACH_CMS + (CRUISE_CMS - APPROACH_CMS) * constrain(k, 0.0f, 1.0f);
  }

  // 2) steering. Normally the LEFT sensor holds LEFT_TARGET_CM from the left wall.
  //    If there is NO wall on the left, the RIGHT sensor holds RIGHT_TARGET_CM from the right wall.
  Sonar &L = sonars[S_LEFT];
  Sonar &R = sonars[S_RIGHT];
  int8_t src = 0;
  if (L.dist < LEFT_OPEN_CM)            src = 1;
  else if (R.dist < RIGHT_FOLLOW_MAX_CM) src = 2;
  Sonar &S = (src == 2) ? R : L;

  if (src != steerSrc) {                          // switched sensor: start fresh
    steerSrc = src;
    prevErr = 0;
    corrTarget = 0;
    lastSteerCount = S.count;
    lastSteerMs = S.lastMs;
  }
  if (S.count != lastSteerCount) {                // only when a NEW reading arrived
    float sdt = (S.lastMs - lastSteerMs) / 1000.0;
    lastSteerCount = S.count;
    lastSteerMs = S.lastMs;
    unsigned long validBase = (src == 2) ? rightValidBase : leftValidBase;
    if (src == 0 || S.count - validBase < 3) {    // no wall, or readings still from before the turn
      corrTarget = 0;
      prevErr = 0;
    } else {
      float target = (src == 1) ? LEFT_TARGET_CM : RIGHT_TARGET_CM;
      float err  = S.dist - target;               
      float derr = (sdt > 0.01 && sdt < 0.5) ? (err - prevErr) / sdt : 0;
      prevErr = err;
      float c = constrain(KP * err + KD * derr, -MAX_CORR_CMS, MAX_CORR_CMS);
      corrTarget = (src == 1) ? c : -c;           
    }
  }
  float step = CORR_SLEW * dt;
  corr += constrain(corrTarget - corr, -step, step);

  
  if (f < NO_STEER_FRONT_CM) {
    corrTarget = 0;
    corr = 0;
  }

  
  rampAcc = cmsToSteps(ACCEL_CMS2);
  setWheelSpeedsCms(v - corr, v + corr);
}

/Direction selectNextDirection() {
  if (isPathOpen(S_LEFT))  return DIR_LEFT;
  if (isPathOpen(S_FRONT)) return DIR_STRAIGHT;
  if (isPathOpen(S_RIGHT)) return DIR_RIGHT;
  return DIR_BACK;
}


void enterState(State s) {
  state = s;
  stateMs = millis();
}

void startExit() {
  exitStartPos = avgPos();
  corr = 0; corrTarget = 0; prevErr = 0;
  leftValidBase  = sonars[S_LEFT].count;       // ignore readings taken before/during the turn
  rightValidBase = sonars[S_RIGHT].count;
  steerSrc = 0;
  enterState(ST_EXIT);
}

// Final colour-detection event: target colour confirmed -> start the 720 spin
void handleColorEvent() {
#if DEBUG_PRINT
  Serial.print(F("TARGET COLOUR CONFIRMED: ")); Serial.println(colorName(TARGET_COLOR));
#endif
  performSpin720();
  enterState(ST_SPIN720);
}

bool colorTriggered() {
  return (!colorLockout) && (colorHits >= COLOR_PRE_HITS);
}

void runStateMachine(float dt) {
  // colour detection has PRIORITY over normal navigation (only while driving)
  if ((state == ST_FOLLOW || state == ST_ADVANCE || state == ST_EXIT) && colorTriggered()) {
    enterState(ST_COLOR_STOP);
  }

  switch (state) {

    case ST_IDLE:
    case ST_DONE:
      tgtL = tgtR = 0;
      break;

    case ST_FOLLOW:
      if (frontCm() < FRONT_BLOCKED_CM) {
        enterState(ST_STOPPING);
      } else if (leftWallSeen && isPathOpen(S_LEFT)) {
        leftWallSeen = false;
        float startCms = (curL + curR) * 0.5 / STEPS_PER_CM;
        moveStart(+1, +1, (long)(JUNCTION_FORWARD_CM * STEPS_PER_CM), CRUISE_CMS, ACCEL_CMS2, startCms);
        enterState(ST_ADVANCE);
      } else {
        if (leftCm() < LEFT_OPEN_CM) leftWallSeen = true;
        followLeftWall(dt);
      }
      break;

    case ST_ADVANCE:
      if (frontCm() < FRONT_BLOCKED_CM) {
        enterState(ST_STOPPING);
      } else if (moveUpdate(dt)) {
        enterState(ST_SETTLE);
        for (uint8_t i = 0; i < 3; i++) settleBase[i] = sonars[i].count;
      }
      break;

    case ST_STOPPING:
      if (smoothStop()) {
        for (uint8_t i = 0; i < 3; i++) settleBase[i] = sonars[i].count;
        enterState(ST_SETTLE);
      }
      break;

    case ST_SETTLE: {
      tgtL = tgtR = 0;
      bool fresh = (millis() - stateMs) > SETTLE_MIN_MS;
      for (uint8_t i = 0; i < 3; i++)
        if (sonars[i].count - settleBase[i] < SETTLE_SAMPLES) fresh = false;
      if (fresh) {
        pendingTurn = selectNextDirection();
        switch (pendingTurn) {
          case DIR_LEFT:     turnLeft();  enterState(ST_TURN); break;
          case DIR_RIGHT:    turnRight(); enterState(ST_TURN); break;
          case DIR_BACK:     turn180();   enterState(ST_TURN); break;
          case DIR_STRAIGHT: startExit();                      break;
        }
      }
      break;
    }

    case ST_TURN:
      if (moveUpdate(dt)) startExit();
      break;

    case ST_EXIT:
      if (frontCm() < FRONT_BLOCKED_CM) {
        enterState(ST_STOPPING);
      } else {
        rampAcc = cmsToSteps(ACCEL_CMS2);
        followLeftWall(dt);                       // straighten up along the left (or right) wall
        if ((avgPos() - exitStartPos) / STEPS_PER_CM >= EXIT_CM) {
          leftWallSeen = false;
          enterState(ST_FOLLOW);
        }
      }
      break;

    // ---------- colour event ----------
    case ST_COLOR_STOP:
      if (smoothStop()) {
        confirmLastFrame = colorFrames;
        confirmSkip = true;                       // the frame running while we stopped is ignored
        confirmPos = 0;
        confirmTot = 0;
        enterState(ST_COLOR_CONFIRM);
      }
      break;

    case ST_COLOR_CONFIRM:
      tgtL = tgtR = 0;
      if (colorFrames != confirmLastFrame) {
        confirmLastFrame = colorFrames;
        if (confirmSkip) {
          confirmSkip = false;
        } else {
          confirmTot++;
          if (colorTargetNow) confirmPos++;
        }
      }
      if (confirmTot >= COLOR_CONFIRM_FRAMES) {
        if (confirmPos >= COLOR_CONFIRM_NEEDED) {
          handleColorEvent();
        } else {                                  // false alarm: carry on with the maze
#if DEBUG_PRINT
          Serial.println(F("Colour false alarm - continuing"));
#endif
          colorHits = 0;
          startExit();
        }
      }
      break;

    case ST_SPIN720:
      if (moveUpdate(dt)) {
        tgtL = tgtR = curL = curR = 0;
#if DEBUG_PRINT
        Serial.println(F("720 degree spin finished"));
#endif
#if RESUME_AFTER_SPIN
        colorLockout = true;                      // do not trigger again on the same patch
        lockoutClear = 0;
        colorHits = 0;
        startExit();
#else
        enterState(ST_DONE);
#endif
      }
      break;
  }
}

// =====================================================================
//  TEST HELPERS
// =====================================================================
void waitSensors(uint8_t samples) {
  unsigned long base[3];
  for (uint8_t i = 0; i < 3; i++) base[i] = sonars[i].count;
  bool ok = false;
  while (!ok) {
    readSensors();
    ok = true;
    for (uint8_t i = 0; i < 3; i++) if (sonars[i].count - base[i] < samples) ok = false;
  }
}

void blockingMove(int dirL, int dirR, long steps, float vmaxCms, float accCms2) {
  moveStart(dirL, dirR, steps, vmaxCms, accCms2, 0);
  unsigned long last = micros();
  while (true) {
    sendStepPulses();
    unsigned long now = micros();
    if (now - last >= 10000UL) {
      float dt = (now - last) * 1e-6;
      last = now;
      bool done = moveUpdate(dt);
      applySpeeds();
      if (done) break;
    }
  }
  curL = curR = 0;
  applySpeeds();
}

void runTests() {
#if TEST_MODE == 1
  while (true) {
    readSensors();
    if (millis() - lastPrintMs > 200) {
      lastPrintMs = millis();
      Serial.print(F("Front: ")); Serial.print(frontCm(), 1);
      Serial.print(F("   Left: ")); Serial.print(leftCm(), 1);
      Serial.print(F("   Right: ")); Serial.println(rightCm(), 1);
    }
  }
#elif TEST_MODE == 2
  Serial.println(F("Motor test: forward 20 cm, wait, backward 20 cm"));
  delay(3000);
  blockingMove(+1, +1, (long)(20 * STEPS_PER_CM), 8.0, 20.0);
  delay(1000);
  blockingMove(-1, -1, (long)(20 * STEPS_PER_CM), 8.0, 20.0);
  Serial.println(F("Done"));
  while (true) {}
#elif TEST_MODE == 3
  Serial.println(F("Turn test: 4x left 90, 4x right 90, 2x 180, 1x 360"));
  delay(3000);
  for (int i = 0; i < 4; i++) { blockingMove(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_90, TURN_CMS, TURN_ACCEL_CMS2); delay(600); }
  delay(2000);
  for (int i = 0; i < 4; i++) { blockingMove(+TURN_SIGN, -TURN_SIGN, STEPS_TURN_90, TURN_CMS, TURN_ACCEL_CMS2); delay(600); }
  delay(2000);
  for (int i = 0; i < 2; i++) { blockingMove(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_180, TURN_CMS, TURN_ACCEL_CMS2); delay(600); }
  delay(2000);
  blockingMove(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_360, TURN_CMS, TURN_ACCEL_CMS2);
  Serial.println(F("Done - the robot should face its start direction"));
  while (true) {}
#elif TEST_MODE == 5
  Serial.println(F("720 spin test in 3 s - mark the robot's heading on the floor"));
  delay(3000);
  blockingMove(-TURN_SIGN, +TURN_SIGN, STEPS_TURN_720, SPIN_CMS, SPIN_ACCEL_CMS2);
  Serial.println(F("Done - the robot should face its start direction"));
  while (true) {}
#endif
}


void colorMonitor() {
#if TEST_MODE == 4
  Serial.print(F("Target colour: ")); Serial.println(colorName(TARGET_COLOR));
  unsigned long lastF = colorFrames;
  while (true) {
    readColorRGB();
    if (colorFrames != lastF && millis() - lastPrintMs > 150) {
      lastF = colorFrames;
      lastPrintMs = millis();
      Serial.print(F("Hz  R:")); Serial.print(colorHz[0], 0);
      Serial.print(F(" G:")); Serial.print(colorHz[1], 0);
      Serial.print(F(" B:")); Serial.print(colorHz[2], 0);
      Serial.print(F("  | scaled  r:")); Serial.print(colorScaled[0], 2);
      Serial.print(F(" g:")); Serial.print(colorScaled[1], 2);
      Serial.print(F(" b:")); Serial.print(colorScaled[2], 2);
      Serial.print(F("  -> ")); Serial.print(colorName(colorSeen));
      Serial.println(colorTargetNow ? F("  *** TARGET ***") : F(""));
    }
  }
#endif
}


void setup() {
  Serial.begin(115200);

  for (uint8_t i = 0; i < 3; i++) {
    pinMode(sonars[i].trig, OUTPUT);
    pinMode(sonars[i].echo, INPUT);
    digitalWrite(sonars[i].trig, LOW);
  }
  setupColorSensor();

  motorL.setPinsInverted(ML_INV, false, false);
  motorR.setPinsInverted(MR_INV, false, false);
  motorL.setMaxSpeed(MAX_STEP_RATE + 500);
  motorR.setMaxSpeed(MAX_STEP_RATE + 500);
  motorL.setMinPulseWidth(4);                 // A4988 needs >= 1 us; 4 us is safe
  motorR.setMinPulseWidth(4);
  motorL.setCurrentPosition(0);
  motorR.setCurrentPosition(0);
  rampAcc = cmsToSteps(ACCEL_CMS2);

  // steps per wheel for an in-place rotation (wheels turn in opposite directions):
  //   arc = pi * track * angle / 360        steps = arc * STEPS_PER_CM
  STEPS_TURN_90  = (long)(TURN_90_CAL  * (PI * TRACK_CM * 90.0  / 360.0) * STEPS_PER_CM + 0.5);
  STEPS_TURN_180 = (long)(TURN_180_CAL * (PI * TRACK_CM * 180.0 / 360.0) * STEPS_PER_CM + 0.5);
  STEPS_TURN_360 = (long)(TURN_360_CAL * (PI * TRACK_CM * 360.0 / 360.0) * STEPS_PER_CM + 0.5);
  STEPS_TURN_720 = (long)(TURN_720_CAL * (PI * TRACK_CM * 720.0 / 360.0) * STEPS_PER_CM + 0.5);
  STEPS_TURN_LEFT  = (long)(TURN_90_CAL  * (PI * TRACK_CM * LEFT_TURN_DEG  / 360.0) * STEPS_PER_CM + 0.5);
  STEPS_TURN_RIGHT = (long)(TURN_90_CAL  * (PI * TRACK_CM * RIGHT_TURN_DEG / 360.0) * STEPS_PER_CM + 0.5);
  STEPS_TURN_BACK  = (long)(TURN_180_CAL * (PI * TRACK_CM * BACK_TURN_DEG  / 360.0) * STEPS_PER_CM + 0.5);

#if DEBUG_PRINT || TEST_MODE
  Serial.print(F("steps/cm: "));       Serial.println(STEPS_PER_CM, 2);
  Serial.print(F("90 deg steps: "));   Serial.println(STEPS_TURN_90);
  Serial.print(F("180 deg steps: "));  Serial.println(STEPS_TURN_180);
  Serial.print(F("360 deg steps: "));  Serial.println(STEPS_TURN_360);
  Serial.print(F("720 deg steps: "));  Serial.println(STEPS_TURN_720);
#endif

  runTests();                                  // modes 1, 2, 3, 5 (never return)

  delay(2000);                                 // put the robot on the WHITE start cell, hands off
  calibrateColorBaseline();
  colorMonitor();                              // mode 4 (never returns)

  waitSensors(3);                              // fill the ultrasonic filters
  lastTickUs = micros();

  enterState(ST_FOLLOW);
}

void loop() {
  sendStepPulses();
  readSensors();
  sendStepPulses();
  readColorRGB();

  unsigned long now = micros();
  if (now - lastTickUs >= 10000UL) {           // 100 Hz control tick
    float dt = (now - lastTickUs) * 1e-6;
    lastTickUs = now;

    profileActive = false;
    runStateMachine(dt);
    if (!profileActive) slewWheels(dt);
    applySpeeds();

#if DEBUG_PRINT
    if (millis() - lastPrintMs > 300) {
      lastPrintMs = millis();
      Serial.print(F("st:")); Serial.print((int)state);
      Serial.print(F(" F:")); Serial.print(frontCm(), 0);
      Serial.print(F(" L:")); Serial.print(leftCm(), 0);
      Serial.print(F(" R:")); Serial.print(rightCm(), 0);
      Serial.print(F(" col:")); Serial.print(colorName(colorSeen));
      Serial.print(F(" v:")); Serial.println((curL + curR) * 0.5 / STEPS_PER_CM, 1);
    }
#endif
  }
}