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
const int FULL_SPEED = 170;  // normal driving speed (max 255)
const int TURN_SPEED = 70;   // speed of the inner side while turning (lower = sharper turn)
const int SPIN_SPEED = 140;  // speed when turning on the spot (robot stopped + left/right)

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
void setDirection(int leftDir, int rightDir) {
  int la = leftDir > 0 ? HIGH : LOW,  lb = leftDir < 0 ? HIGH : LOW;
  int ra = rightDir > 0 ? HIGH : LOW, rb = rightDir < 0 ? HIGH : LOW;
  digitalWrite(fin1Pin, la); digitalWrite(fin2Pin, lb);   // front left
  digitalWrite(bin1Pin, la); digitalWrite(bin2Pin, lb);   // back left
  digitalWrite(fin3Pin, ra); digitalWrite(fin4Pin, rb);   // front right
  digitalWrite(bin3Pin, ra); digitalWrite(bin4Pin, rb);   // back right
}

void setSpeed(int leftSpeed, int rightSpeed) {
  analogWrite(fenaPin, leftSpeed);
  analogWrite(benaPin, leftSpeed);
  analogWrite(fenbPin, rightSpeed);
  analogWrite(benbPin, rightSpeed);
}

void stopMotors() {
  setDirection(0, 0);
  setSpeed(0, 0);
}

// Work out motor output from the buttons that are held
void updateMovement() {
  int dir = 0;
  if (moveForward && !moveBackward) dir = 1;
  else if (moveBackward && !moveForward) dir = -1;

  if (dir == 0) {
    if (turnLeft && !turnRight) {          // stopped + left: spin on the spot to the left
      setDirection(-1, 1);
      setSpeed(SPIN_SPEED, SPIN_SPEED);
      Serial.println("Spin left");
    } else if (turnRight && !turnLeft) {   // stopped + right: spin on the spot to the right
      setDirection(1, -1);
      setSpeed(SPIN_SPEED, SPIN_SPEED);
      Serial.println("Spin right");
    } else {
      stopMotors();
      Serial.println("Stop motors");
    }
    return;
  }

  int leftSpeed = FULL_SPEED;
  int rightSpeed = FULL_SPEED;
  if (turnLeft && !turnRight) leftSpeed = TURN_SPEED;    // slow left side -> turn left
  if (turnRight && !turnLeft) rightSpeed = TURN_SPEED;   // slow right side -> turn right

  setDirection(dir, dir);
  setSpeed(leftSpeed, rightSpeed);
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
  wifiConnectSetup();
  servoPWMSetup(pwm);
  setServoAngle(pwm, CAM_PAN_CH, camPanAngle);
  setServoAngle(pwm, CAM_TILT_CH, camTiltAngle);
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
}
