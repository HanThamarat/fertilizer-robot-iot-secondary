#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define SERVO_MIN  150     // Pulse น้อยสุด กำหนด 150 จาก 4096
#define SERVO_MAX  600     // Pulse มากสุด กำหนด 600 จาก 4096 (~2.44 ms @ 60Hz; 1000 = 4 ms was past the servo end stop)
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

