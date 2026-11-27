#include <Adafruit_PWMServoDriver.h>

#ifndef SERVO_H
#define SERVO_H

void servoPWMSetup(Adafruit_PWMServoDriver &pwm);
void setServoAngle(
    Adafruit_PWMServoDriver &pwm,
    uint8_t channel,
    int angle
);

#endif
