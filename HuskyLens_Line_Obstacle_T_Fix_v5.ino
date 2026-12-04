#include "HUSKYLENS.h"
#include "Wire.h"
#include <SPI.h>
#include <SD.h>
#include <RTClib.h>
// =====================================================
//   Types (must be declared before any function)
// =====================================================
enum State { FOLLOW, OBSTACLE, LOST };
// End-of-line stop is latched until the robot is restarted.
bool lineEnded = false;
unsigned long lineMissingSince = 0;
const unsigned long LINE_END_CONFIRM_MS = 120;
const int MIN_ARROW_LENGTH_PX = 30; // Tune to track/camera; short arrows can also occur on curves
// A T junction may make the HuskyLens arrow point sideways.
// These values are provisional and must be tuned on the actual track.
const int T_HORIZONTAL_MIN_PX = 45;
const int T_VERTICAL_MAX_PX = 25;
const byte T_CONFIRM_FRAMES = 2;
byte tFrames = 0;
bool waitingAfterObstacle = false;
byte resumeFrames = 0;
const byte RESUME_CONFIRM_FRAMES = 3;
const int MAX_ARROW_ORIGIN_ERROR = 145;
struct Sound { const int* notes; const int* durs; byte len; };
// ===== L298N motor driver pins =====
const int ENA = 5; const int IN1 = 6;     const int IN2 = 7;
const int ENB = 9; const int IN3 = 8;     const int IN4 = A2;   // moved from 11 to A2 (SD uses 11)
// ===== Motor direction switches =====
const bool SWAP_SIDES   = true;   // swap left and right motors
const bool INVERT_LEFT = false; // reverse left motor direction
const bool INVERT_RIGHT = false; // reverse right motor direction
// ===== Ultrasonic sensor (HC-SR04) =====
const int TRIG_PIN = 2;
const int ECHO_PIN = 3;
const int STOP_DISTANCE_CM   = 15;
const int RESUME_DISTANCE_CM = 20;
const int OBSTACLE_CONFIRM_READS = 2;
const unsigned long CLEAR_CONFIRM_MS = 500;
// ===== LEDs and buzzer =====
const int GREEN_LED = A0;
const int RED_LED    = A1;
const int BUZZER_PIN = 4;
// ===== SD card =====
const int SD_CS = 10;
// ===== Trip logging =====
const unsigned long TRIP_END_MS    = 1000;   // robot must stay stopped this long to end a trip
const unsigned long MIN_TRIP_MS    = 3000;   // shorter trips are ignored
// ===== Motion tuning =====
const int   BASE_SPEED     = 110;
const int   MIN_SPEED      = 60;
const float KP             = 0.8;
const float TURN_SLOWDOWN = 0.5;
const int   MAX_REVERSE    = 40;
// ===== Line search tuning =====
const unsigned long COAST_TIME_MS = 250;
const unsigned long SEARCH_TIME_MS = 800;
const int   SEARCH_SPEED     = 80;
const int   SEARCH_MIN_ERROR = 40;
const int SCREEN_CENTER_X = 160;
HUSKYLENS huskylens;
RTC_DS3231 rtc;
State state = LOST;
unsigned long lastLineSeen = 0;
bool everSawLine = false;
int lastError = 0;
int lastLeft = 0, lastRight = 0;
unsigned long lastDebug = 0;
// Ultrasonic debounce
bool obstacleActive = false;
int nearCount = 0;
unsigned long clearSince = 0;
// Trips
bool sdReady = false;
bool rtcReady = false;
bool tripActive = false;
unsigned long tripStartMs = 0;
unsigned long stoppedSince = 0;
DateTime tripStartTime;
int tripsToday = 0;
char todayFile[13] = "TRIPS.CSV";
// =====================================================
//                    Sounds
// =====================================================
const int startN[] = {523, 659, 784, 1047};       const int startD[] = {120, 120, 120, 300};
const int readyN[] = {1047, 0, 1047};             const int readyD[] = {80, 60, 80};
const int alarmN[] = {1200, 0, 1200, 0, 1200};    const int alarmD[] = {150, 80, 150, 80, 300};
const int clearN[] = {784, 1047, 1319};           const int clearD[] = {100, 100, 250};
const Sound SND_START = {startN, startD, 4};
const Sound SND_READY = {readyN, readyD, 3};
const Sound SND_ALARM = {alarmN, alarmD, 5};
const Sound SND_CLEAR = {clearN, clearD, 3};
const Sound* curSound = nullptr;
byte curNote = 0;
unsigned long noteStart = 0;
void startNote() {
  int f = curSound->notes[curNote];
  if (f > 0) tone(BUZZER_PIN, f); else noTone(BUZZER_PIN);
  noteStart = millis();
}
void playSound(const Sound& s) {
  curSound = &s;
  curNote = 0;
  startNote();
}
void updateSound() {
  if (!curSound) return;
  if (millis() - noteStart >= (unsigned long)curSound->durs[curNote]) {
    curNote++;
    if (curNote >= curSound->len) {
      noTone(BUZZER_PIN);
      curSound = nullptr;
    } else {
      startNote();
    }
  }
}
void playSoundAndWait(const Sound& s) {
  playSound(s);
  while (curSound) updateSound();
}
// =====================================================
//                     Trip logging
// =====================================================
void makeFileName(const DateTime& d, char* buf) {
   sprintf(buf, "%04d%02d%02d.CSV", d.year(), d.month(), d.day());
}
int countTripsInFile(const char* name) {
  if (!SD.exists(name)) return 0;
  File f = SD.open(name, FILE_READ);
  if (!f) return 0;
  int lines = 0;
  while (f.available()) {
    if (f.read() == '\n') lines++;
  }
  f.close();
  return (lines > 0) ? lines - 1 : 0;    // minus the header line
}
void checkNewDay(const DateTime& now) {
  if (!rtcReady) return;
    char name[13];
    makeFileName(now, name);
    if (strcmp(name, todayFile) != 0) {
      strcpy(todayFile, name);
      tripsToday = countTripsInFile(todayFile);
    }
}
void formatTime(const DateTime& d, char* buf) {
  sprintf(buf, "%02d:%02d:%02d", d.hour(), d.minute(), d.second());
}
void logTrip(unsigned long durationMs, const char* reason) {
  DateTime endTime = rtcReady ? rtc.now() : DateTime((uint32_t)0);
  checkNewDay(endTime);
  tripsToday++;
    char startStr[9] = "--:--:--";
    char endStr[9]   = "--:--:--";
    if (rtcReady) {
      formatTime(tripStartTime, startStr);
      formatTime(endTime, endStr);
    }
    Serial.print(F(">> Trip #")); Serial.print(tripsToday);
    Serial.print(F(" saved: ")); Serial.print(durationMs / 1000);
    Serial.print(F("s ("));       Serial.print(reason); Serial.println(F(")"));
    if (!sdReady) return;
    bool isNew = !SD.exists(todayFile);
    File f = SD.open(todayFile, FILE_WRITE);
    if (!f) {
      Serial.println(F("!! SD write failed"));
      return;
    }
    if (isNew) f.println(F("trip,start,end,seconds,reason"));
    f.print(tripsToday);        f.print(',');
    f.print(startStr);          f.print(',');
    f.print(endStr);            f.print(',');
    f.print(durationMs / 1000); f.print(',');
    f.println(reason);
    f.close();
}
void updateTrip(bool moving) {
  unsigned long now = millis();
    if (moving) {
      stoppedSince = 0;
      if (!tripActive) {
        tripActive = true;
        tripStartMs = now;
        if (rtcReady) tripStartTime = rtc.now();
        Serial.println(F(">> Trip started"));
      }
    } else if (tripActive) {
      if (stoppedSince == 0) stoppedSince = now;
      if (now - stoppedSince >= TRIP_END_MS) {
        tripActive = false;
        unsigned long duration = stoppedSince - tripStartMs;
        if (duration >= MIN_TRIP_MS) {
          logTrip(duration, (state == OBSTACLE) ? "OBSTACLE" : "LINE_END");
        } else {
          Serial.println(F(">> Too short, not counted"));
        }
        stoppedSince = 0;
      }
    }
}
// =====================================================
//                     States
// =====================================================
void setState(State s) {
   if (s == state) return;
   State oldState = state;
    state = s;
    if (s == OBSTACLE) {
      playSound(SND_ALARM);
      Serial.println(F(">> OBSTACLE - stop"));
    } else if (oldState == OBSTACLE) {
      playSound(SND_CLEAR);
      Serial.println(F(">> Obstacle removed - go"));
    }
}
void updateIndicators() {
  switch (state) {
    case FOLLOW:
      digitalWrite(GREEN_LED, HIGH);
      digitalWrite(RED_LED, LOW);
      break;
    case OBSTACLE:
      digitalWrite(GREEN_LED, LOW);
      digitalWrite(RED_LED, (millis() / 150) % 2);
      break;
    case LOST:
      digitalWrite(GREEN_LED, LOW);
      digitalWrite(RED_LED, HIGH);
      break;
  }
}
// =====================================================
//                     Motors
// =====================================================
void setMotor(int en, int inA, int inB, int speed) {
   speed = constrain(speed, -255, 255);
   if (speed > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
   else if (speed < 0) { digitalWrite(inA, LOW); digitalWrite(inB, HIGH); }
   else                { digitalWrite(inA, LOW); digitalWrite(inB, LOW); }
   analogWrite(en, abs(speed));
}
void drive(int left, int right) {
  if (INVERT_LEFT) left = -left;
  if (INVERT_RIGHT) right = -right;
    if (SWAP_SIDES) {
      setMotor(ENA, IN1, IN2, right);
      setMotor(ENB, IN3, IN4, left);
    } else {
      setMotor(ENA, IN1, IN2, left);
      setMotor(ENB, IN3, IN4, right);
    }
}
void stopMotors() {
  analogWrite(ENA, 0); analogWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}
// =====================================================
//                     Distance
// =====================================================
long readDistanceCm() {
   digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
   digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
   digitalWrite(TRIG_PIN, LOW);
   long duration = pulseIn(ECHO_PIN, HIGH, 25000);
   if (duration == 0) return 999;
   return duration * 0.0343 / 2;
}
bool updateObstacle(long distance) {
  if (!obstacleActive) {
    if (distance < STOP_DISTANCE_CM) nearCount++;
    else                             nearCount = 0;
    if (nearCount >= OBSTACLE_CONFIRM_READS) {
      obstacleActive = true;
      clearSince = 0;
    }
    } else {
      if (distance >= RESUME_DISTANCE_CM) {
        if (clearSince == 0) clearSince = millis();
        if (millis() - clearSince >= CLEAR_CONFIRM_MS) {
          obstacleActive = false;
          nearCount = 0;
          clearSince = 0;
        }
      } else {
        clearSince = 0;
      }
    }
    return obstacleActive;
}
// =====================================================
//                     SETUP
// =====================================================
void setup() {
   pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
   pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
   pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
   pinMode(GREEN_LED, OUTPUT); pinMode(RED_LED, OUTPUT);
   pinMode(BUZZER_PIN, OUTPUT);
   stopMotors();
    Serial.begin(115200);
    Wire.begin();
    digitalWrite(GREEN_LED, HIGH);
    digitalWrite(RED_LED, HIGH);
    playSoundAndWait(SND_START);
    digitalWrite(GREEN_LED, LOW);
    // ===== RTC =====
    if (rtc.begin()) {
      rtcReady = true;
      if (rtc.lostPower()) {
        rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
        Serial.println(F("RTC time set from computer"));
      }
      makeFileName(rtc.now(), todayFile);
      Serial.println(F("RTC OK"));
    } else {
      Serial.println(F("!! RTC not found -> saving to TRIPS.CSV"));
    }
    // ===== SD card =====
    if (SD.begin(SD_CS)) {
      sdReady = true;
      tripsToday = countTripsInFile(todayFile);
      Serial.print(F("SD OK, file: ")); Serial.println(todayFile);
    } else {
      Serial.println(F("!! SD card not found -> trips will NOT be saved"));
    }
    Serial.print(F("Trips today so far: ")); Serial.println(tripsToday);
    // ===== Camera =====
    while (!huskylens.begin(Wire)) {
      Serial.println(F("HUSKYLENS not found... check wiring"));
      digitalWrite(RED_LED, !digitalRead(RED_LED));
      delay(500);
    }
    Serial.println(F("HUSKYLENS connected!"));
    huskylens.writeAlgorithm(ALGORITHM_LINE_TRACKING);
    playSoundAndWait(SND_READY);
    digitalWrite(RED_LED, HIGH);
    delay(500);
}
// =====================================================
//                    LOOP
// =====================================================
void loop() {
  updateSound();
  long distance = readDistanceCm();
  bool blocked = updateObstacle(distance);
  bool lineFound = false;
  bool shouldMove = false;
  bool shortArrow = false;
  bool tCandidate = false;
  int xTarget = -1;
  int xOrigin = -1;
  int leftSpeed = 0, rightSpeed = 0;

  // An obstacle is temporary; the confirmed end of the track is permanent.
  if (lineEnded) {
    setState(LOST);
    stopMotors();
  } else if (blocked) {
    waitingAfterObstacle = true;
    resumeFrames = 0;
    tFrames = 0;
    lineMissingSince = 0;
    setState(OBSTACLE);
    stopMotors();
  } else {
    // Keep checking the obstacle every loop, including after it has cleared.
    if (huskylens.request()) {
      while (huskylens.available()) {
        HUSKYLENSResult result = huskylens.read();
        if (result.command != COMMAND_RETURN_ARROW) continue;
        long dx = (long)result.xTarget - result.xOrigin;
        long dy = (long)result.yTarget - result.yOrigin;
        long lengthSq = dx * dx + dy * dy;
        shortArrow = lengthSq < (long)MIN_ARROW_LENGTH_PX * MIN_ARROW_LENGTH_PX;
        tCandidate = (abs(dx) >= T_HORIZONTAL_MIN_PX &&
                      abs(dy) <= T_VERTICAL_MAX_PX);
        lineFound = !shortArrow;
        xTarget = result.xTarget;
        xOrigin = result.xOrigin;
        break;
      }
    }

    // Stop before steering sideways when the camera sees the T bar.
    if (tCandidate && everSawLine) {
      if (tFrames < T_CONFIRM_FRAMES) tFrames++;
    } else {
      tFrames = 0;
    }

    if (tFrames >= T_CONFIRM_FRAMES) {
      lineEnded = true;
      waitingAfterObstacle = false;
      setState(LOST);
      Serial.println(F(">> T MARKER - permanent stop"));
      stopMotors();
    } else if (tCandidate) {
      // Hold still while confirming; never turn toward the horizontal bar.
      setState(LOST);
      stopMotors();
    } else if (lineFound) {
      // After an obstacle, require several consecutive fresh camera arrows
      // before enabling the motors. Never reuse previous motor speeds.
      if (waitingAfterObstacle) {
        if (abs(xOrigin - SCREEN_CENTER_X) > MAX_ARROW_ORIGIN_ERROR) {
          resumeFrames = 0;
          setState(LOST);
          stopMotors();
          updateIndicators();
          updateTrip(false);
          delay(20);
          return;
        }
        if (resumeFrames < RESUME_CONFIRM_FRAMES) resumeFrames++;
        if (resumeFrames < RESUME_CONFIRM_FRAMES) {
          setState(LOST);
          stopMotors();
          updateIndicators();
          updateTrip(false);
          delay(20);
          return;
        }
        waitingAfterObstacle = false;
        resumeFrames = 0;
      }
      lineMissingSince = 0;
      lastLineSeen = millis();
      everSawLine = true;
      // Combine near-field line position with forward arrow direction.
      // This prevents driving straight when the arrow tip remains centred
      // but the line has shifted under the camera.
      int error = ((xTarget - SCREEN_CENTER_X) * 2 +
                   (xOrigin - SCREEN_CENTER_X)) / 3;
      lastError = error;
      int speed = BASE_SPEED - abs(error) * TURN_SLOWDOWN;
      if (speed < MIN_SPEED) speed = MIN_SPEED;
      int correction = KP * error;
      leftSpeed = constrain(speed + correction, -MAX_REVERSE, 255);
      rightSpeed = constrain(speed - correction, -MAX_REVERSE, 255);
      lastLeft = leftSpeed;
      lastRight = rightSpeed;
      shouldMove = true;
      setState(FOLLOW);
      drive(leftSpeed, rightSpeed);
    } else {
      resumeFrames = 0;
      setState(LOST);
      stopMotors();
      // A missing line right after obstacle removal is not a route end.
      if (everSawLine && !waitingAfterObstacle) {
        if (lineMissingSince == 0) lineMissingSince = millis();
        if (millis() - lineMissingSince >= LINE_END_CONFIRM_MS) {
          lineEnded = true;
          Serial.println(F(">> LINE LOST - permanent stop"));
        }
      }
    }
  }

  updateIndicators();
  updateTrip(shouldMove);
  if (millis() - lastDebug > 300) {
    lastDebug = millis();
    Serial.print(F("dist=")); Serial.print(distance);
    Serial.print(F(" blocked=")); Serial.print(blocked);
    Serial.print(F(" T=")); Serial.print(tCandidate);
    Serial.print(F(" end=")); Serial.print(lineEnded);
    Serial.print(F(" line=")); Serial.print(lineFound);
    Serial.print(F(" x=")); Serial.println(xTarget);
  }
  delay(20);
}
