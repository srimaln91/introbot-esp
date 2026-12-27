#ifndef ESP_PINS_H
#define ESP_PINS_H

#include "hal/gpio_types.h"

// Single source of truth for wiring. Change pins here and nowhere else.

// Motor speed PWM (LEDC)
#define LR_PWM  GPIO_NUM_22
#define LF_PWM  GPIO_NUM_21
#define RF_PWM  GPIO_NUM_18
#define RR_PWM  GPIO_NUM_19

// Motor driver enable, one per side
#define LEFT_EN  GPIO_NUM_14
#define RIGHT_EN GPIO_NUM_13

// 74HC595 shift register (motor direction bits)
#define SR_DATA  GPIO_NUM_33
#define SR_LATCH GPIO_NUM_26
#define SR_CLOCK GPIO_NUM_25
#define SR_OE    GPIO_NUM_27

// HC-SR04 ultrasonic module
#define USS_ECHO GPIO_NUM_23
#define USS_TRIG GPIO_NUM_4

// SG90 servo that pans the ultrasonic sensor
#define SERVO_GPIO GPIO_NUM_32

#endif
