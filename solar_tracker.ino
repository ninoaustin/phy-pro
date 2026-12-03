/*
  =====================================================================
  DUAL-AXIS SOLAR TRACKER DEMO  (Arduino Uno)
  =====================================================================
  Hardware : Arduino Uno, 180-deg positional servo (D10),
             360-deg CONTINUOUS-ROTATION servo (D9),
             DS3231 RTC + 16x2 I2C LCD (shared I2C: A4 = SDA, A5 = SCL),
             external 5V 3A adapter for the servos only.

  Libraries (Library Manager):
    - Servo                         (built in)
    - RTClib by Adafruit            (also install "Adafruit BusIO" if asked)
    - LiquidCrystal_I2C by Frank de Brabander
    - Wire                          (built in)

  Serial Monitor: 9600 baud, line ending = "Newline"
    HH:MM:SS  -> sets the DS3231 time          (example: 12:30:00)
    STOP      -> stops both motors immediately
    START     -> restarts the run from cycle 1

  ---------------------------------------------------------------------
  WHAT IS REAL AND WHAT IS ESTIMATED
  ---------------------------------------------------------------------
  Servo A (180-deg positional servo):
      Angles are COMMANDED angles. The servo itself holds that angle.
  Servo B (360-deg continuous-rotation servo):
      servo.write() sets SPEED/DIRECTION, never an angle.
      - USE_ENCODER = 0 : angle is a TIMED ESTIMATE (time x calibration).
                          The physical return position is APPROXIMATE and
                          errors accumulate. LCD shows "Be:" (e = estimated).
      - USE_ENCODER = 1 : angle is MEASURED by a quadrature encoder on the
                          output axis. LCD shows "B:" (measured).
  =====================================================================
*/

#include <Wire.h>
#include <Servo.h>
#include <RTClib.h>
#include <LiquidCrystal_I2C.h>

// ===================================================================
//                       USER SETTINGS (EDIT HERE)
// ===================================================================

// ---- Run mode ------------------------------------------------------
// false = INTERVAL DEMO  (MOVEMENT_INTERVAL / TOTAL_CYCLES below)
// true  = RTC SCHEDULE   (SCHEDULE[] table further below)
const bool USE_RTC_SCHEDULE = false;

// ---- Interval demo settings ---------------------------------------
const unsigned long MOVEMENT_INTERVAL = 10000UL;  // ms between cycle STARTS
const int           TOTAL_CYCLES      = 10;       // number of cycles (>= 1)
const unsigned long INITIAL_DELAY_MS  = 3000UL;   // wait after power-up / START
const unsigned long END_HOLD_MS       = 500UL;    // pause at the far end

// ---- Servo A : 180-degree positional servo (ACTUAL commanded angles) ---
const int SERVO_A_START     = 0;     // home angle
const int SERVO_A_END       = 180;   // far angle in the demo
const int SERVO_A_MIN_LIMIT = 0;     // hard software limits
const int SERVO_A_MAX_LIMIT = 180;   // (e.g. use 5 and 175 if it buzzes at the ends)
const unsigned long SERVO_A_STEP_MS = 15;  // ms per 1 degree (15 -> 180 deg in 2.7 s)

// ---- Servo B : 360-degree continuous-rotation servo ----------------
// Angles are relative to HOME = 0. Positive = clockwise.
const int SERVO_B_TARGET    = 180;   // far angle in the demo (approx. unless encoder)
const int SERVO_B_MIN_LIMIT = 0;     // never go below this
const int SERVO_B_MAX_LIMIT = 200;   // never go above this (prevents cable twisting)

// Pulse settings (calibrate: see instructions)
const int  B_STOP_US            = 1500;  // pulse that makes the servo stand still
const int  B_SPEED_US           = 100;   // offset from stop; smaller = slower, more repeatable
const bool B_CW_IS_HIGHER_PULSE = true;  // if it turns the wrong way, flip this
const bool B_DETACH_WHEN_IDLE   = true;  // stop sending pulses when stopped (prevents creeping)

// TIMED-ESTIMATE calibration (used only when USE_ENCODER = 0).
// Milliseconds the servo needs to turn ONE degree at B_SPEED_US.
// These are ESTIMATES you must measure yourself.
const float B_CW_MS_PER_DEG  = 5.0;
const float B_CCW_MS_PER_DEG = 5.0;
const unsigned long B_MAX_RUN_MS = 4000UL;  // safety cap for one timed move

// ---- Optional rotary encoder (position feedback for servo B) --------
// Set to 1 only if a quadrature encoder is fitted to the OUTPUT axis.
#define USE_ENCODER 0
const float ENCODER_COUNTS_PER_REV = 2400.0;  // counts (x4 decoded) per 360 deg of OUTPUT axis
const bool  ENCODER_INVERT         = false;   // flip if angle counts the wrong way
const float B_TOLERANCE_DEG        = 2.0;     // "arrived" window
const float B_SLOW_ZONE_DEG        = 25.0;    // slow down inside this distance
const int   B_SLOW_US              = 50;      // slow-approach speed offset
const unsigned long B_TIMEOUT_MS   = 8000UL;  // stop with fault if a move takes longer

// ---- RTC schedule (used when USE_RTC_SCHEDULE = true) ---------------
// {HOUR, MINUTE, SECOND, ANGLE_A, ANGLE_B}
//   ANGLE_A = ACTUAL commanded angle of the 180-deg servo.
//   ANGLE_B = measured angle (encoder) or TIMED ESTIMATE (no encoder).
// Keep entries in ascending time order within one day.
// After the last entry the tracker returns to home and stops.
struct ScheduleEntry {
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  int     angleA;
  int     angleB;
};

const ScheduleEntry SCHEDULE[] = {
  { 9,  0,  0,  30,  45},
  { 9, 30,  0,  60,  90},
  {10,  0,  0,  90, 135},
  {10, 30,  0, 120, 180},
};
const uint8_t SCHEDULE_COUNT = sizeof(SCHEDULE) / sizeof(SCHEDULE[0]);
const long SCHEDULE_LATE_TOLERANCE_S = 30;  // skip entries already older than this at start-up

// ---- Pins ------------------------------------------------------------
const uint8_t SERVO_A_PIN = 10;   // 180-degree servo signal
const uint8_t SERVO_B_PIN = 9;    // 360-degree servo signal
const uint8_t ENC_PIN_A   = 2;    // encoder channel A (interrupt pin, optional)
const uint8_t ENC_PIN_B   = 3;    // encoder channel B (interrupt pin, optional)

// ---- LCD / timing ------------------------------------------------------
const uint8_t LCD_ADDRESS = 0x27;               // try 0x3F if the LCD stays blank
const unsigned long RTC_READ_INTERVAL = 200UL;  // ms
const unsigned long LCD_INTERVAL      = 100UL;  // ms

// ===================================================================
//                        END OF USER SETTINGS
// ===================================================================

#if USE_ENCODER
  #define B_LABEL "B:"
#else
  #define B_LABEL "Be:"
#endif

Servo servoA;
Servo servoB;
RTC_DS3231 rtc;
LiquidCrystal_I2C lcd(LCD_ADDRESS, 16, 2);

// ---------------- RTC time cache ----------------
int  curH = 0, curM = 0, curS = 0;
long curSecOfDay = 0;
unsigned long lastRtcRead = 0;
unsigned long lastLcdUpdate = 0;

// ---------------- Servo A state ----------------
int aCmd    = constrain(SERVO_A_START, SERVO_A_MIN_LIMIT, SERVO_A_MAX_LIMIT);
int aTarget = aCmd;
unsigned long aLastStep = 0;

// ---------------- Servo B state ----------------
enum BState { B_IDLE, B_MOVING, B_FAULT };
BState bState = B_IDLE;
int   bTarget = 0;
int   bDir = 0;                 // +1 clockwise, -1 anticlockwise
unsigned long bMoveStart = 0;
bool  bDetachPending = false;
unsigned long bStopTime = 0;

#if USE_ENCODER
  volatile long    encCount = 0;
  volatile uint8_t encPrev  = 0;
  void encoderISR() {
    static const int8_t tbl[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
    uint8_t s = (digitalRead(ENC_PIN_A) << 1) | digitalRead(ENC_PIN_B);
    encCount += tbl[(encPrev << 2) | s];
    encPrev = s;
  }
#else
  float bEst = 0.0;             // estimated angle (timed, NOT measured)
  float bStartEst = 0.0;
  float bEndEst = 0.0;
  unsigned long bMoveDuration = 0;
  float bMsPerDeg = 5.0;
#endif

// ---------------- Sequencer state ----------------
enum RunState { RS_WAIT, RS_MOVE_OUT, RS_HOLD, RS_MOVE_BACK, RS_FINISHED };
RunState runState = RS_WAIT;
int cycleNum = 0;
unsigned long nextStartMs = 0;
unsigned long holdUntilMs = 0;
uint8_t schedIndex = 0;

// ---------------- LCD cache ----------------
char lcdShown[2][17];

// ---------------- Serial input ----------------
char serialBuf[24];
uint8_t serialLen = 0;
bool serialOverflow = false;

// ===================================================================
//                              HELPERS
// ===================================================================

void printTime() {
  char b[9];
  snprintf(b, sizeof(b), "%02d:%02d:%02d", curH, curM, curS);
  Serial.print(b);
}

void readRtc() {
  DateTime n = rtc.now();
  curH = n.hour();
  curM = n.minute();
  curS = n.second();
  curSecOfDay = (long)curH * 3600L + (long)curM * 60L + curS;
}

long schedSec(uint8_t i) {
  return (long)SCHEDULE[i].hour * 3600L + (long)SCHEDULE[i].minute * 60L + SCHEDULE[i].second;
}

void syncSchedule() {
  schedIndex = 0;
  while (schedIndex < SCHEDULE_COUNT &&
         schedSec(schedIndex) + SCHEDULE_LATE_TOLERANCE_S < curSecOfDay) {
    schedIndex++;
  }
}

// ===================================================================
//                             SERVO A
// ===================================================================

void setATarget(int deg) {
  aTarget = constrain(deg, SERVO_A_MIN_LIMIT, SERVO_A_MAX_LIMIT);
}

void updateA() {
  if (aCmd == aTarget) return;
  unsigned long now = millis();
  if (now - aLastStep >= SERVO_A_STEP_MS) {
    aLastStep = now;
    aCmd += (aTarget > aCmd) ? 1 : -1;
    servoA.write(aCmd);
  }
}

// ===================================================================
//                             SERVO B
// ===================================================================

float bPositionDeg() {
#if USE_ENCODER
  noInterrupts();
  long c = encCount;
  interrupts();
  float d = (float)c * 360.0 / ENCODER_COUNTS_PER_REV;
  return ENCODER_INVERT ? -d : d;
#else
  return bEst;
#endif
}

void driveB(int dir, int speedUs) {
  if (!servoB.attached()) servoB.attach(SERVO_B_PIN);
  bDetachPending = false;
  int sign = B_CW_IS_HIGHER_PULSE ? 1 : -1;
  int us = B_STOP_US + dir * sign * speedUs;
  us = constrain(us, 1000, 2000);
  servoB.writeMicroseconds(us);
}

void stopB() {
  if (servoB.attached()) {
    servoB.writeMicroseconds(B_STOP_US);
    if (B_DETACH_WHEN_IDLE) {
      bDetachPending = true;
      bStopTime = millis();
    }
  }
}

void finishB() {
  stopB();
  bState = B_IDLE;
#if !USE_ENCODER
  bEst = bEndEst;
#endif
}

void setBTarget(int deg) {
  bTarget = constrain(deg, SERVO_B_MIN_LIMIT, SERVO_B_MAX_LIMIT);
  if (bState == B_FAULT) return;

#if USE_ENCODER
  float err = (float)bTarget - bPositionDeg();
  if (fabs(err) <= B_TOLERANCE_DEG) {
    finishB();
    return;
  }
  bMoveStart = millis();
  bState = B_MOVING;
#else
  float diff = (float)bTarget - bEst;
  if (fabs(diff) < 0.5) {
    bEndEst = bTarget;
    finishB();
    return;
  }
  bDir = (diff > 0) ? 1 : -1;
  bMsPerDeg = (bDir > 0) ? B_CW_MS_PER_DEG : B_CCW_MS_PER_DEG;
  unsigned long dur = (unsigned long)(fabs(diff) * bMsPerDeg);
  if (dur > B_MAX_RUN_MS) {
    dur = B_MAX_RUN_MS;
    Serial.println(F("WARNING: B move shortened by B_MAX_RUN_MS safety cap."));
  }
  bStartEst = bEst;
  bMoveDuration = dur;
  bEndEst = bStartEst + (float)bDir * ((float)dur / bMsPerDeg);
  bMoveStart = millis();
  bState = B_MOVING;
  driveB(bDir, B_SPEED_US);
#endif
}

void updateB() {
  unsigned long now = millis();

  if (bState == B_MOVING) {
#if USE_ENCODER
    float err = (float)bTarget - bPositionDeg();
    if (fabs(err) <= B_TOLERANCE_DEG) {
      finishB();
    } else if (now - bMoveStart > B_TIMEOUT_MS) {
      stopB();
      bState = B_FAULT;
      Serial.println(F("B FAULT: encoder move timed out. Motors stopped."));
    } else {
      int dir = (err > 0) ? 1 : -1;
      int spd = (fabs(err) < B_SLOW_ZONE_DEG) ? B_SLOW_US : B_SPEED_US;
      driveB(dir, spd);
    }
#else
    unsigned long el = now - bMoveStart;
    if (el >= bMoveDuration) {
      finishB();
    } else {
      bEst = bStartEst + (float)bDir * ((float)el / bMsPerDeg);
    }
#endif
  } else if (bDetachPending && (now - bStopTime >= 300UL)) {
    servoB.detach();
    bDetachPending = false;
  }
}

// ===================================================================
//                            SEQUENCER
// ===================================================================

bool motionDone() {
  return (aCmd == aTarget) && (bState != B_MOVING);
}

void goHome() {
  setATarget(SERVO_A_START);
  setBTarget(0);
  runState = RS_MOVE_BACK;
}

void finishRun() {
  runState = RS_FINISHED;
  stopB();
  Serial.println(F("Run complete. Motors stopped (A holds home angle, B stopped)."));
#if !USE_ENCODER
  Serial.println(F("NOTE: B return position is a timed estimate, not guaranteed."));
#endif
}

void startRun() {
  cycleNum = 0;
  if (bState == B_FAULT) bState = B_IDLE;
  syncSchedule();
  nextStartMs = millis() + INITIAL_DELAY_MS;
  runState = RS_WAIT;
  Serial.println(F("Run started."));
}

void stopAllMotors() {
  setATarget(aCmd);          // freeze servo A where it is
  stopB();
  if (bState == B_MOVING) bState = B_IDLE;
  runState = RS_FINISHED;
  Serial.println(F("STOP: motors halted."));
}

void runSequencer() {
  unsigned long now = millis();

  if (bState == B_FAULT && runState != RS_FINISHED) {
    setATarget(aCmd);
    runState = RS_FINISHED;
    Serial.println(F("Run aborted because of B fault. Send START to retry."));
    return;
  }

  switch (runState) {

    case RS_WAIT:
      if (!USE_RTC_SCHEDULE) {
        if ((long)(now - nextStartMs) >= 0) {
          cycleNum++;
          setATarget(SERVO_A_END);
          setBTarget(SERVO_B_TARGET);
          runState = RS_MOVE_OUT;
          Serial.print(F("Cycle "));
          Serial.print(cycleNum);
          Serial.print('/');
          Serial.print(TOTAL_CYCLES);
          Serial.print(F(" started at "));
          printTime();
          Serial.println();
        }
      } else {
        if (schedIndex >= SCHEDULE_COUNT) {
          goHome();
        } else if (curSecOfDay >= schedSec(schedIndex)) {
          setATarget(SCHEDULE[schedIndex].angleA);
          setBTarget(SCHEDULE[schedIndex].angleB);
          runState = RS_MOVE_OUT;
          Serial.print(F("Schedule step "));
          Serial.print(schedIndex + 1);
          Serial.print('/');
          Serial.print(SCHEDULE_COUNT);
          Serial.print(F(" at "));
          printTime();
          Serial.println();
        }
      }
      break;

    case RS_MOVE_OUT:
      if (motionDone()) {
        if (!USE_RTC_SCHEDULE) {
          holdUntilMs = now + END_HOLD_MS;
          runState = RS_HOLD;
        } else {
          schedIndex++;
          runState = RS_WAIT;
        }
      }
      break;

    case RS_HOLD:
      if ((long)(now - holdUntilMs) >= 0) {
        setATarget(SERVO_A_START);
        setBTarget(0);
        runState = RS_MOVE_BACK;
      }
      break;

    case RS_MOVE_BACK:
      if (motionDone()) {
        if (USE_RTC_SCHEDULE || cycleNum >= TOTAL_CYCLES) {
          finishRun();
        } else {
          nextStartMs += MOVEMENT_INTERVAL;
          if ((long)(now - nextStartMs) > 0) {
            nextStartMs = now;
            Serial.println(F("WARNING: cycle takes longer than MOVEMENT_INTERVAL."));
          }
          runState = RS_WAIT;
        }
      }
      break;

    case RS_FINISHED:
      break;
  }
}

// ===================================================================
//                               LCD
// ===================================================================

void padTo16(char *s) {
  size_t n = strlen(s);
  while (n < 16) s[n++] = ' ';
  s[16] = '\0';
}

// Only rewrites characters that changed -> no flicker, no lcd.clear().
void lcdWriteLine(uint8_t row, const char *text) {
  for (uint8_t i = 0; i < 16; i++) {
    if (text[i] != lcdShown[row][i]) {
      lcd.setCursor(i, row);
      lcd.write((uint8_t)text[i]);
      lcdShown[row][i] = text[i];
    }
  }
}

void updateLcd() {
  char l1[20];
  char l2[20];

  snprintf(l1, sizeof(l1), "TIME: %02d:%02d:%02d", curH, curM, curS);
  padTo16(l1);

  if (bState == B_FAULT) {
    snprintf(l2, sizeof(l2), "A:%03d B FAULT", aCmd);
  } else {
    int bShow = (int)(bPositionDeg() + (bPositionDeg() >= 0 ? 0.5 : -0.5));
    bShow = constrain(bShow, -99, 999);
    snprintf(l2, sizeof(l2), "A:%03d %s%03d", aCmd, B_LABEL, bShow);
  }
  padTo16(l2);

  lcdWriteLine(0, l1);
  lcdWriteLine(1, l2);
}

// ===================================================================
//                         SERIAL COMMANDS
// ===================================================================

bool parseTime(const char *s, int &h, int &m, int &sec) {
  long v[3];
  char *end;
  for (int i = 0; i < 3; i++) {
    while (*s == ' ') s++;
    if (*s < '0' || *s > '9') return false;
    v[i] = strtol(s, &end, 10);
    s = end;
    while (*s == ' ') s++;
    if (i < 2) {
      if (*s != ':') return false;
      s++;
    }
  }
  if (*s != '\0') return false;
  if (v[0] < 0 || v[0] > 23 || v[1] < 0 || v[1] > 59 || v[2] < 0 || v[2] > 59) return false;
  h = (int)v[0];
  m = (int)v[1];
  sec = (int)v[2];
  return true;
}

void processCommand(const char *cmd) {
  if (strcasecmp(cmd, "STOP") == 0) {
    stopAllMotors();
    return;
  }
  if (strcasecmp(cmd, "START") == 0) {
    startRun();
    return;
  }

  int h, m, s;
  if (parseTime(cmd, h, m, s)) {
    DateTime n = rtc.now();                       // keep the existing date
    rtc.adjust(DateTime(n.year(), n.month(), n.day(), h, m, s));
    readRtc();
    syncSchedule();
    updateLcd();
    Serial.print(F("RTC set to "));
    printTime();
    Serial.println();
  } else {
    Serial.println(F("Invalid input. Use HH:MM:SS (e.g. 12:30:00), STOP or START."));
  }
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialOverflow) {
        Serial.println(F("Input too long."));
      } else if (serialLen > 0) {
        serialBuf[serialLen] = '\0';
        processCommand(serialBuf);
      }
      serialLen = 0;
      serialOverflow = false;
    } else if (serialLen < sizeof(serialBuf) - 1) {
      serialBuf[serialLen++] = c;
    } else {
      serialOverflow = true;
    }
  }
}

// ===================================================================
//                         SETUP AND LOOP
// ===================================================================

void scanI2C() {
  Serial.println(F("I2C scan:"));
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  found 0x"));
      Serial.println(a, HEX);
    }
  }
}

void setup() {
  Serial.begin(9600);
  Wire.begin();
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);   // prevents an I2C lock-up from freezing the sketch
#endif

  scanI2C();

  lcd.init();
  lcd.backlight();
  lcd.clear();                       // the ONLY full clear

  if (!rtc.begin()) {
    Serial.println(F("ERROR: DS3231 not found. Check SDA/SCL/VCC/GND. Motors disabled."));
    lcd.setCursor(0, 0);
    lcd.print(F("RTC NOT FOUND"));
    while (true) { delay(1000); }    // motors never attached -> safe
  }

  // Set to compile time ONLY if the RTC really lost power (dead/missing battery).
  // A normal restart never changes the stored time.
  if (rtc.lostPower()) {
    Serial.println(F("WARNING: RTC lost power. Set the time: send HH:MM:SS, then check the battery."));
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  lcd.setCursor(0, 0);
  lcd.print(F("SOLAR TRACKER"));
  lcd.setCursor(0, 1);
#if USE_ENCODER
  lcd.print(F("B = measured"));
#else
  lcd.print(F("Be = estimated"));
#endif
  delay(1500);
  lcd.clear();
  for (uint8_t r = 0; r < 2; r++) {
    memset(lcdShown[r], ' ', 16);
    lcdShown[r][16] = '\0';
  }

#if USE_ENCODER
  pinMode(ENC_PIN_A, INPUT_PULLUP);
  pinMode(ENC_PIN_B, INPUT_PULLUP);
  encPrev = (digitalRead(ENC_PIN_A) << 1) | digitalRead(ENC_PIN_B);
  attachInterrupt(digitalPinToInterrupt(ENC_PIN_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_PIN_B), encoderISR, CHANGE);
#endif

  readRtc();
  syncSchedule();

  // Servo A holds its start angle. Servo B stays detached (stopped) until needed.
  servoA.attach(SERVO_A_PIN);
  servoA.write(aCmd);

  nextStartMs = millis() + INITIAL_DELAY_MS;
  runState = RS_WAIT;

  Serial.println(F("Ready. Send HH:MM:SS to set the time, STOP to halt, START to restart."));
  Serial.print(F("Mode: "));
  Serial.println(USE_RTC_SCHEDULE ? F("RTC schedule") : F("Interval demo"));
  Serial.print(F("RTC time: "));
  printTime();
  Serial.println();
}

void loop() {
  unsigned long now = millis();

  handleSerial();

  if (now - lastRtcRead >= RTC_READ_INTERVAL) {
    lastRtcRead = now;
    readRtc();
  }

  runSequencer();
  updateA();
  updateB();

  if (now - lastLcdUpdate >= LCD_INTERVAL) {
    lastLcdUpdate = now;
    updateLcd();
  }
}
