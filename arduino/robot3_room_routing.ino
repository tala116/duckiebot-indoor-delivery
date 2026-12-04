#define PWMA 5
#define PWMB 6
#define AIN1 7
#define BIN1 8
#define STBY 3

#define LINE_R A0
#define LINE_M A1
#define LINE_L A2

#define TRIG_PIN 13
#define ECHO_PIN 12

// Motion and room settings
const int baseSpeed     = 80;     // Base speed for angled/curved lines
const int maxSpeed      = 175;
const int stopDistCm    = 20;     // Stop if obstacle is within 20 cm
const int lineThreshold = 550;    // Adjust per surface vs. dark tape reading
const bool darkLineHigher = true;

// Target room (1 or 2)
const int targetRoom = 2;

// PD line-following gains
float Kp = 32.0;
float Kd = 14.0;
float lastError = 0;

int intersectionCount = 0;
bool onIntersection   = false;
bool arrived          = false;

long readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 25000);
  if (duration == 0) return 999;
  return duration * 0.034 / 2;
}

void setMotors(int leftSpd, int rightSpd) {
  digitalWrite(AIN1, rightSpd >= 0 ? HIGH : LOW);
  digitalWrite(BIN1, leftSpd  >= 0 ? HIGH : LOW);

  analogWrite(PWMA, constrain(abs(rightSpd), 0, maxSpeed));
  analogWrite(PWMB, constrain(abs(leftSpd),  0, maxSpeed));
}

void stopMotors() {
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

void setup() {
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  delay(1500); // Startup delay before moving
}

void loop() {
  if (arrived) {
    stopMotors();
    return;
  }

  long dist = readDistanceCm();
  if (dist > 0 && dist <= stopDistCm) {
    stopMotors();
    delay(40);
    return;
  }

  int lRaw = analogRead(LINE_L);
  int mRaw = analogRead(LINE_M);
  int rRaw = analogRead(LINE_R);

  bool lHit = darkLineHigher ? (lRaw > lineThreshold) : (lRaw < lineThreshold);
  bool mHit = darkLineHigher ? (mRaw > lineThreshold) : (mRaw < lineThreshold);
  bool rHit = darkLineHigher ? (rRaw > lineThreshold) : (rRaw < lineThreshold);

  // Detect intersection / room marker (all three sensors triggered)
  if (lHit && mHit && rHit) {
    if (!onIntersection) {
      onIntersection = true;
      intersectionCount++;

      if (intersectionCount >= targetRoom) {
        arrived = true;
        stopMotors();
        return;
      }
    }
    setMotors(baseSpeed, baseSpeed);
    return;
  } else {
    onIntersection = false;
  }

  // Compute line error for angled tracks and turns
  float error = 0;
  if (!lHit && !mHit && !rHit) {
    error = (lastError >= 0) ? 2.8 : -2.8;
  } else {
    float weightedSum = 0;
    int count = 0;
    if (lHit) { weightedSum += -2.0; count++; }
    if (mHit) { weightedSum +=  0.0; count++; }
    if (rHit) { weightedSum +=  2.0; count++; }
    error = weightedSum / count;
  }

  float derivative = error - lastError;
  float correction = (Kp * error) + (Kd * derivative);
  lastError = error;

  int leftMotor  = baseSpeed + (int)correction;
  int rightMotor = baseSpeed - (int)correction;

  setMotors(leftMotor, rightMotor);
}
