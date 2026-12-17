#include <Servo.h>

const byte TRIG_PIN = 10;
const byte ECHO_PIN = 11;
const byte SERVO_PIN = 12;

const int MIN_ANGLE = 0;
const int MAX_ANGLE = 180;
const int STEP_DEG = 2;          // degrees per step (1 = smoother but slower)

const float MIN_CM = 2.0;
const float MAX_CM = 400.0;

const unsigned long MIN_INTERVAL = 40;
const unsigned long MAX_INTERVAL = 1000;

const byte BURST = 3;
const unsigned long BURST_GAP_MS = 15;

float tempC = 20.0;
unsigned long pingInterval = 80;

float speedCmPerUs;
unsigned long timeoutUs;

float lastRaw = NAN;
unsigned long lastEchoUs = 0;
byte lastConfidence = 0;

bool paused = false;
unsigned long lastPing = 0;

Servo radar;
int angle = MIN_ANGLE;
int dir = 1;

char commandBuffer[24];
byte commandLength = 0;

void updateSpeed() {
  speedCmPerUs = (331.3 + 0.606 * tempC) / 10000.0;
  timeoutUs = (unsigned long)(2.0 * MAX_CM / speedCmPerUs) + 2000UL;
}

bool waitEchoLow() {
  unsigned long start = micros();
  while (digitalRead(ECHO_PIN) == HIGH) {
    if (micros() - start > timeoutUs) {
      return false;
    }
  }
  return true;
}

void unstickSensor() {
  pinMode(ECHO_PIN, OUTPUT);
  digitalWrite(ECHO_PIN, LOW);
  delayMicroseconds(200);
  pinMode(ECHO_PIN, INPUT);
}

unsigned long pingOnce() {
  if (!waitEchoLow()) {
    unstickSensor();
    return 0;
  }

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  return pulseIn(ECHO_PIN, HIGH, timeoutUs);
}

float sortedMiddle(float *v, byte n) {
  for (byte i = 1; i < n; i++) {
    float key = v[i];
    int j = i - 1;
    while (j >= 0 && v[j] > key) {
      v[j + 1] = v[j];
      j--;
    }
    v[j + 1] = key;
  }
  if (n % 2 == 1) {
    return v[n / 2];
  }
  return (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

float readDistance() {
  float valid[BURST];
  unsigned long echoes[BURST];
  byte n = 0;

  for (byte i = 0; i < BURST; i++) {
    unsigned long d = pingOnce();
    if (d > 0) {
      float cm = d * speedCmPerUs / 2.0;
      if (cm >= MIN_CM && cm <= MAX_CM) {
        valid[n] = cm;
        echoes[n] = d;
        n++;
      }
    }
    if (i < BURST - 1) {
      delay(BURST_GAP_MS);
    }
  }

  lastConfidence = (byte)(n * 100 / BURST);

  if (n == 0) {
    lastRaw = NAN;
    lastEchoUs = 0;
    return NAN;
  }

  float tmp[BURST];
  for (byte i = 0; i < n; i++) {
    tmp[i] = valid[i];
  }
  float mid = sortedMiddle(tmp, n);

  unsigned long bestEcho = echoes[0];
  float bestDiff = fabs(valid[0] - mid);
  for (byte i = 1; i < n; i++) {
    float diff = fabs(valid[i] - mid);
    if (diff < bestDiff) {
      bestDiff = diff;
      bestEcho = echoes[i];
    }
  }

  lastRaw = mid;
  lastEchoUs = bestEcho;

  if (n < 2 && BURST > 1) {
    return NAN;
  }

  return mid;
}

void printValue(float value) {
  if (isnan(value)) {
    Serial.print("-1");
  } else {
    Serial.print(value, 1);
  }
}

void sendData(int a, float distance) {
  Serial.print("D,");
  Serial.print(a);
  Serial.print(",");
  printValue(distance);
  Serial.print(",");
  printValue(lastRaw);
  Serial.print(",");
  Serial.print(lastEchoUs);
  Serial.print(",");
  Serial.println(lastConfidence);
}

void sendInfo() {
  Serial.print("I,0,0,");
  Serial.print(paused ? 1 : 0);
  Serial.print(",");
  Serial.print(tempC, 1);
  Serial.print(",");
  Serial.print(speedCmPerUs * 10000.0, 1);
  Serial.print(",");
  Serial.println(pingInterval);
}

void resetSweep() {
  angle = MIN_ANGLE;
  dir = 1;
  radar.write(angle);
}

void stepServo() {
  int next = angle + dir * STEP_DEG;
  if (next > MAX_ANGLE) {
    dir = -1;
    next = angle - STEP_DEG;
  } else if (next < MIN_ANGLE) {
    dir = 1;
    next = angle + STEP_DEG;
  }
  angle = next;
  radar.write(angle);
}

void runCommand(char *command) {
  switch (toupper(command[0])) {
    case 'T':
      tempC = constrain(atof(command + 1), -40.0, 60.0);
      updateSpeed();
      break;
    case 'P':
      paused = atoi(command + 1) != 0;
      break;
    case 'R':
      resetSweep();
      break;
    case 'N':
      pingInterval = constrain(atol(command + 1), (long)MIN_INTERVAL, (long)MAX_INTERVAL);
      break;
    case 'H':
      break;
    default:
      return;
  }
  sendInfo();
}

void handleSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (commandLength > 0) {
        commandBuffer[commandLength] = '\0';
        runCommand(commandBuffer);
        commandLength = 0;
      }
    } else if (commandLength < sizeof(commandBuffer) - 1) {
      commandBuffer[commandLength++] = c;
    } else {
      commandLength = 0;
    }
  }
}

void measure() {
  float distance = readDistance();   // servo has settled since the last step
  sendData(angle, distance);
  stepServo();                       // move now, it settles before next ping
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  radar.attach(SERVO_PIN);
  radar.write(angle);
  updateSpeed();
  delay(500);
  sendInfo();
}

void loop() {
  handleSerial();

  if (paused) {
    return;
  }

  unsigned long now = millis();
  if (now - lastPing >= pingInterval) {
    lastPing = now;
    measure();
  }
}