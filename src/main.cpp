#include <Arduino.h>
#include <WiFi.h>
#include <string>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "servoController/servo.h"

const char* ap_ssid = "robot-master";
const char* ap_pass = "12345678";
const uint16_t port = 8080;
IPAddress serverIP(192, 168, 4, 1);

WiFiClient client;
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire);

unsigned long lastConnectAttempt = 0;
const unsigned long RECONNECT_INTERVAL = 2000;

// ---- Motor control ----
// Front motor pins
const int fenaPin = 23;
const int fin1Pin = 15;  // H-Bridge input pins
const int fin2Pin = 2;
const int fenbPin = 13;
const int fin3Pin = 4;  // H-Bridge pins for second motor
const int fin4Pin = 5;

// Back motor pins
const int benaPin = 12;
const int bin1Pin = 18;  // H-Bridge input pins
const int bin2Pin = 19;
const int benbPin = 14;
const int bin3Pin = 21;  // H-Bridge pins for second motor
const int bin4Pin = 22;

// Motor speed (PWM on ENA/ENB, 0-255)
const int FULL_SPEED = 150;  // normal driving speed (max 255)
const int TURN_SPEED = 0;          // inner side while turning (0 = stop that side, sharper turn)
const int TURN_OUTER_SPEED = 220;  // outer side while turning (higher = more push to swing the robot)
const int SPIN_SPEED = 140;  // speed when turning on the spot (robot stopped + left/right)

// Soft start / soft stop: speed changes a little at a time instead of jumping
const int MIN_SPEED = 80;                      // lowest PWM where ALL 4 motors turn (raise if one starts late)
const int RAMP_UP_STEP = 5;                    // PWM added per step when speeding up
const int RAMP_DOWN_STEP = 4;                  // PWM removed per step when slowing down
const unsigned long RAMP_INTERVAL = 30;        // ms between steps
                                               // start: 80 -> 150 ~0.4 s, stop: 150 -> 80 ~0.55 s
int currentLeftSpeed = 0;                      // what the motors get right now
int currentRightSpeed = 0;
int currentLeftDir = 0;
int currentRightDir = 0;
int targetLeftSpeed = 0;                       // what the buttons ask for
int targetRightSpeed = 0;
int targetLeftDir = 0;
int targetRightDir = 0;
bool rampActive = false;
unsigned long lastRampStep = 0;

// Assumed sides (swap if the robot turns the wrong way):
//   fena + fin1/fin2 = front LEFT,  fenb + fin3/fin4 = front RIGHT
//   bena + bin1/bin2 = back LEFT,   benb + bin3/bin4 = back RIGHT

// Buttons held on the dashboard (movement/1..4)
bool moveForward = false;
bool moveBackward = false;
bool turnLeft = false;
bool turnRight = false;

// Camera servos on the PCA9685 (camera-movement/1..4, held like the movement buttons)
const uint8_t CAM_PAN_CH = 0;    // left / right
const uint8_t CAM_TILT_CH = 1;   // top / bottom
const int CAM_START_ANGLE = 90;  // centre on boot
const int CAM_MIN_ANGLE = 0;
const int CAM_MAX_ANGLE = 180;
const int CAM_STEP = 2;                      // degrees per step while a button is held
const unsigned long CAM_STEP_INTERVAL = 20;  // ms between steps (higher = slower)

bool camUp = false;
bool camDown = false;
bool camLeft = false;
bool camRight = false;
int camPanAngle = CAM_START_ANGLE;
int camTiltAngle = CAM_START_ANGLE;
unsigned long lastCamStep = 0;

// Truck door servo on the PCA9685 (truck-door/1: true = open, false = close)
const uint8_t TRUCK_CH = 2;
const int TRUCK_CLOSE_ANGLE = 0;   // adjust to your door
const int TRUCK_OPEN_ANGLE = 90;   // adjust to your door

// Moves the camera a little while a direction is held (swap the +/- if a direction is reversed)
void updateCamera() {
  if (millis() - lastCamStep < CAM_STEP_INTERVAL) return;
  lastCamStep = millis();

  int pan = camPanAngle;
  int tilt = camTiltAngle;
  if (camLeft && !camRight) pan += CAM_STEP;
  if (camRight && !camLeft) pan -= CAM_STEP;
  if (camUp && !camDown) tilt -= CAM_STEP;
  if (camDown && !camUp) tilt += CAM_STEP;
  pan = constrain(pan, CAM_MIN_ANGLE, CAM_MAX_ANGLE);
  tilt = constrain(tilt, CAM_MIN_ANGLE, CAM_MAX_ANGLE);

  if (pan != camPanAngle) {
    camPanAngle = pan;
    setServoAngle(pwm, CAM_PAN_CH, camPanAngle);
  }
  if (tilt != camTiltAngle) {
    camTiltAngle = tilt;
    setServoAngle(pwm, CAM_TILT_CH, camTiltAngle);
  }
}

// dir: 1 = forward, -1 = backward, 0 = stop  (same pin levels as the '-' / '+' test below)
// Flip a motor here if it spins the wrong way (instead of swapping its wires)
const bool FRONT_LEFT_REVERSED = true;
const bool FRONT_RIGHT_REVERSED = true;
const bool BACK_LEFT_REVERSED = true;
const bool BACK_RIGHT_REVERSED = true;

void writeMotorDir(int pinA, int pinB, int dir, bool reversed) {
  if (reversed) dir = -dir;
  digitalWrite(pinA, dir > 0 ? HIGH : LOW);
  digitalWrite(pinB, dir < 0 ? HIGH : LOW);
}

void setDirection(int leftDir, int rightDir) {
  writeMotorDir(fin1Pin, fin2Pin, leftDir, FRONT_LEFT_REVERSED);    // front left
  writeMotorDir(bin1Pin, bin2Pin, leftDir, BACK_LEFT_REVERSED);     // back left
  writeMotorDir(fin3Pin, fin4Pin, rightDir, FRONT_RIGHT_REVERSED);  // front right
  writeMotorDir(bin3Pin, bin4Pin, rightDir, BACK_RIGHT_REVERSED);   // back right
}

void setSpeed(int leftSpeed, int rightSpeed) {
  analogWrite(fenaPin, leftSpeed);
  analogWrite(benaPin, leftSpeed);
  analogWrite(fenbPin, rightSpeed);
  analogWrite(benbPin, rightSpeed);
  currentLeftSpeed = leftSpeed;
  currentRightSpeed = rightSpeed;
}

// Stops at once (used on boot and when the master is lost)
void stopMotors() {
  rampActive = false;
  targetLeftSpeed = targetRightSpeed = 0;
  targetLeftDir = targetRightDir = 0;
  currentLeftDir = currentRightDir = 0;
  setDirection(0, 0);
  setSpeed(0, 0);
}

// Moves one side's speed one step toward what it should be
int rampStep(int current, int target) {
  if (target == 0) {                                   // slowing to a stop
    int next = current - RAMP_DOWN_STEP;
    return next < MIN_SPEED ? 0 : next;                // below MIN_SPEED the motors stall, so cut
  }
  if (current == 0) return min(MIN_SPEED, target);     // start every motor together at MIN_SPEED
  if (current < target) return min(current + RAMP_UP_STEP, target);
  if (current > target) return max(current - RAMP_DOWN_STEP, target);
  return current;
}

// Called every loop: moves both sides toward the target at the same moment so they stay in sync
void updateMotorRamp() {
  if (!rampActive) return;
  if (millis() - lastRampStep < RAMP_INTERVAL) return;
  lastRampStep = millis();

  // A side that must change direction slows to 0 first, then turns the other way
  int wantLeft = (currentLeftDir != targetLeftDir && currentLeftSpeed > 0) ? 0 : targetLeftSpeed;
  int wantRight = (currentRightDir != targetRightDir && currentRightSpeed > 0) ? 0 : targetRightSpeed;

  int left = rampStep(currentLeftSpeed, wantLeft);
  int right = rampStep(currentRightSpeed, wantRight);

  // Only switch direction pins on a side that is stopped
  int leftDir = currentLeftSpeed == 0 ? targetLeftDir : currentLeftDir;
  int rightDir = currentRightSpeed == 0 ? targetRightDir : currentRightDir;
  if (left == 0 && targetLeftSpeed == 0) leftDir = 0;     // fully stopped: release the pins
  if (right == 0 && targetRightSpeed == 0) rightDir = 0;
  if (leftDir != currentLeftDir || rightDir != currentRightDir) {
    currentLeftDir = leftDir;
    currentRightDir = rightDir;
    setDirection(currentLeftDir, currentRightDir);
  }
  setSpeed(left, right);  // all 4 enable pins written together

  if (left == targetLeftSpeed && right == targetRightSpeed &&
      currentLeftDir == targetLeftDir && currentRightDir == targetRightDir) {
    rampActive = false;
    if (left == 0 && right == 0) Serial.println("Motors stopped");
  }
}

// Sets where the motors should go; updateMotorRamp() gets them there gradually
void setTarget(int leftDir, int rightDir, int leftSpeed, int rightSpeed) {
  targetLeftDir = leftSpeed > 0 ? leftDir : 0;
  targetRightDir = rightSpeed > 0 ? rightDir : 0;
  targetLeftSpeed = leftSpeed;
  targetRightSpeed = rightSpeed;
  rampActive = true;
}

// Work out motor output from the buttons that are held
void updateMovement() {
  int dir = 0;
  if (moveForward && !moveBackward) dir = 1;
  else if (moveBackward && !moveForward) dir = -1;

  if (dir == 0) {
    if (turnLeft && !turnRight) {          // stopped + left: spin on the spot to the left
      setTarget(-1, 1, SPIN_SPEED, SPIN_SPEED);
      Serial.println("Spin left");
    } else if (turnRight && !turnLeft) {   // stopped + right: spin on the spot to the right
      setTarget(1, -1, SPIN_SPEED, SPIN_SPEED);
      Serial.println("Spin right");
    } else {
      setTarget(0, 0, 0, 0);               // slow down to a stop
      Serial.println("Slowing down");
    }
    return;
  }

  int leftSpeed = FULL_SPEED;
  int rightSpeed = FULL_SPEED;
  if (turnLeft && !turnRight) {          // turn left: ease off the left side, push harder on the right
    leftSpeed = TURN_SPEED;
    rightSpeed = TURN_OUTER_SPEED;
  }
  if (turnRight && !turnLeft) {          // turn right: ease off the right side, push harder on the left
    rightSpeed = TURN_SPEED;
    leftSpeed = TURN_OUTER_SPEED;
  }

  setTarget(dir, dir, leftSpeed, rightSpeed);
  Serial.printf("%s  left=%d right=%d\n", dir > 0 ? "Forward" : "Backward", leftSpeed, rightSpeed);
}

void wifiConnectSetup() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);          // lower latency
  WiFi.setAutoReconnect(true);
  WiFi.begin(ap_ssid, ap_pass);

  Serial.print("Connecting to AP");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.print("\nConnected! IP: ");
  Serial.println(WiFi.localIP());
}

bool wifiCheckConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    if (client.connected()) client.stop();
    return false;                // wait for auto-reconnect
  }

  if (client.connected()) return true;

  // Non-blocking retry
  if (millis() - lastConnectAttempt < RECONNECT_INTERVAL) return false;
  lastConnectAttempt = millis();

  client.stop();
  Serial.println("Connecting to server...");
  if (client.connect(serverIP, port)) {
    client.setNoDelay(true);
    client.setTimeout(50);       // ms, for readStringUntil
    Serial.println("Connected to server!");
    return true;
  }
  Serial.println("Connection failed!");
  return false;
}

// cmd from master looks like: "fertbot/robot1/cmd/movement/1,true"
//                          or: "fertbot/robot1/cmd/camera-movement/1,true"
void handleCommand(const String& cmd) {
  Serial.println(cmd);

  int comma = cmd.lastIndexOf(',');
  if (comma < 0) return;
  String topic = cmd.substring(0, comma);
  String value = cmd.substring(comma + 1);
  value.trim();
  value.toLowerCase();
  bool on = (value == "true" || value == "1" || value == "on");

  int slash = topic.lastIndexOf('/');
  if (slash < 0) return;
  String device = topic.substring(0, slash);
  int channel = topic.substring(slash + 1).toInt();

  if (device.endsWith("/camera-movement")) {
    switch (channel) {
      case 1: camUp = on; break;     // tilt up
      case 2: camDown = on; break;   // tilt down
      case 3: camLeft = on; break;   // pan left
      case 4: camRight = on; break;  // pan right
    }
    return;
  }

  if (device.endsWith("/truck-door")) {
    if (channel == 1) {
      setServoAngle(pwm, TRUCK_CH, on ? TRUCK_OPEN_ANGLE : TRUCK_CLOSE_ANGLE);
      Serial.println(on ? "Truck open" : "Truck close");
    }
    return;
  }

  if (!device.endsWith("/movement")) return;

  switch (channel) {
    case 1: moveForward = on; break;   // up
    case 2: moveBackward = on; break;  // down
    case 3: turnLeft = on; break;      // left
    case 4: turnRight = on; break;     // right
    default: return;
  }
  updateMovement();
}

void wifiReceiveData() {
  while (client.available()) {
    String data = client.readStringUntil('\n');
    data.trim();
    if (data.length() > 0) handleCommand(data);
  }
}

void setup() {
  pinMode(fin1Pin, OUTPUT);  
  pinMode(fin2Pin, OUTPUT);
  pinMode(fin3Pin, OUTPUT);
  pinMode(fin4Pin, OUTPUT);
  pinMode(bin1Pin, OUTPUT);
  pinMode(bin2Pin, OUTPUT);
  pinMode(bin3Pin, OUTPUT);
  pinMode(bin4Pin, OUTPUT);
  pinMode(fenaPin, OUTPUT);
  pinMode(fenbPin, OUTPUT);
  pinMode(benaPin, OUTPUT);
  pinMode(benbPin, OUTPUT);
  stopMotors();

  Serial.begin(115200);
  // servos first, so they get a valid position right away instead of waiting for WiFi
  servoPWMSetup(pwm);
  setServoAngle(pwm, CAM_PAN_CH, camPanAngle);
  setServoAngle(pwm, CAM_TILT_CH, camTiltAngle);
  setServoAngle(pwm, TRUCK_CH, TRUCK_CLOSE_ANGLE);  // truck closed on boot
  wifiConnectSetup();
}

void loop() {
  if (Serial.available()) {
    char ch = Serial.read();
    if (ch == '+')
    {
      Serial.println("Backward");
      setSpeed(FULL_SPEED, FULL_SPEED);
      // first motor
      digitalWrite(fin1Pin,LOW);
      digitalWrite(fin2Pin,HIGH);
      digitalWrite(fin3Pin,LOW);
      digitalWrite(fin4Pin,HIGH);

      // second motor
      digitalWrite(bin1Pin,LOW);
      digitalWrite(bin2Pin,HIGH);
      digitalWrite(bin3Pin,LOW);
      digitalWrite(bin4Pin,HIGH);
    }

    else if (ch == '-')
    {
      Serial.println("Forward");
      setSpeed(FULL_SPEED, FULL_SPEED);
      digitalWrite(fin1Pin,HIGH);
      digitalWrite(fin2Pin,LOW);
      digitalWrite(fin3Pin,HIGH);
      digitalWrite(fin4Pin,LOW);

      digitalWrite(bin1Pin,HIGH);
      digitalWrite(bin2Pin,LOW);
      digitalWrite(bin3Pin,HIGH);
      digitalWrite(bin4Pin,LOW);
    }

    // Motor test: 1..4 spin ONE motor "forward" (uses the *_REVERSED settings), any other key stops
    //   1 = front left, 2 = back left, 3 = front right, 4 = back right
    //   5 = all 4 forward together (same as the dashboard forward button)
    else if (ch >= '1' && ch <= '5')
    {
      stopMotors();
      if (ch == '1') writeMotorDir(fin1Pin, fin2Pin, 1, FRONT_LEFT_REVERSED);
      if (ch == '2') writeMotorDir(bin1Pin, bin2Pin, 1, BACK_LEFT_REVERSED);
      if (ch == '3') writeMotorDir(fin3Pin, fin4Pin, 1, FRONT_RIGHT_REVERSED);
      if (ch == '4') writeMotorDir(bin3Pin, bin4Pin, 1, BACK_RIGHT_REVERSED);
      if (ch == '5') setDirection(1, 1);
      setSpeed(FULL_SPEED, FULL_SPEED);
      const char* names[] = {"front left", "back left", "front right", "back right", "all forward"};
      Serial.printf("Test: %s\n", names[ch - '1']);
    }

    else if (ch != '\n' && ch != '\r')
    {
      Serial.println("Stop motors");
      setSpeed(0, 0);
      digitalWrite(fin1Pin,LOW);
      digitalWrite(fin2Pin,LOW);
      digitalWrite(fin3Pin,LOW);
      digitalWrite(fin4Pin,LOW);

      digitalWrite(bin1Pin,LOW);
      digitalWrite(bin2Pin,LOW);
      digitalWrite(bin3Pin,LOW);
      digitalWrite(bin4Pin,LOW);
    }
  }

  static bool wasConnected = false;
  if (wifiCheckConnection()) {
    wasConnected = true;
    wifiReceiveData();
  } else if (wasConnected) {
    // lost connection to master: stop so the robot doesn't keep driving
    wasConnected = false;
    moveForward = moveBackward = turnLeft = turnRight = false;
    camUp = camDown = camLeft = camRight = false;
    stopMotors();
    Serial.println("Lost master, motors stopped");
  }

  updateCamera();
  updateMotorRamp();
}
