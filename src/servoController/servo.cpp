#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define SERVO_MIN  150     // Pulse น้อยสุด กำหนด 150 จาก 4096
#define SERVO_MAX  1000    // Pulse มากสุด กำหนด 1000 จาก 4096
#define SDA_PIN 27
#define SCL_PIN 26

void servoPWMSetup(Adafruit_PWMServoDriver &pwm) {
    Wire.begin(SDA_PIN, SCL_PIN);
    pwm.begin();
    pwm.setOscillatorFrequency(27000000);
    pwm.setPWMFreq(60);
} 

void setServoAngle(
    Adafruit_PWMServoDriver &pwm,
    uint8_t channel,
    int angle
) {
    angle = constrain(angle, 0, 180);

    int pulse = map(
        angle,
        0,
        180,
        SERVO_MIN,
        SERVO_MAX
    );

    pwm.setPWM(channel, 0, pulse);
}

