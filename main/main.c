#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "hal/gpio_types.h"
#include "iot_servo.h"
#include "rom/ets_sys.h" 
#include <stdint.h>
#include "esp_timer.h"

#define LR_PWM  GPIO_NUM_22
#define LF_PWM  GPIO_NUM_21

#define RF_PWM  GPIO_NUM_18
#define RR_PWM  GPIO_NUM_19

#define LEFT_EN  GPIO_NUM_14
#define RIGHT_EN GPIO_NUM_13

// 74HC595 pins
#define SR_DATA  GPIO_NUM_33
#define SR_LATCH GPIO_NUM_26
#define SR_CLOCK GPIO_NUM_25
#define SR_OE GPIO_NUM_27

// HC-SR04 Ultrasonic Module
#define USS_ECHO GPIO_NUM_23
#define USS_TRIG GPIO_NUM_4

#define SERVO_GPIO GPIO_NUM_32

#define SERVO_MIN_US 700
#define SERVO_MAX_US 2200

const char *TAG = "ROBOT";

servo_handle_t servo = NULL;

typedef struct {
    int left;
    int right;
} obstacle_distance;

static void shift_out(uint8_t value)
{
    gpio_set_level(SR_LATCH, 0);
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(SR_CLOCK, 0);
        gpio_set_level(SR_DATA, (value >> i) & 0x01);
        gpio_set_level(SR_CLOCK, 1);
    }

    gpio_set_level(SR_LATCH, 1);
    vTaskDelay(pdMS_TO_TICKS(1000));
    gpio_set_level(SR_LATCH, 0);

}

void turn_right()
{
    uint8_t direction =
        (1 << 0) |  // Left AIN1
        (1 << 2) |  // Left BIN1
        (1 << 5) |  // Right AIN1
        (1 << 6);   // Right BIN1

    shift_out(direction);
    ESP_LOGI(TAG, "direction configured to right");
}

void turn_left()
{
    uint8_t direction =
        (1 << 1) |  // Left AIN2
        (1 << 3) |  // Left BIN2
        (1 << 4) |  // Right AIN2
        (1 << 7);   // Right BIN2

    shift_out(direction);
    ESP_LOGI(TAG, "direction configured to left");
}

void forward()
{
    uint8_t direction =
        (1 << 0) |  // Left AIN1
        (1 << 2) |  // Left BIN1
        (1 << 4) |  // Right AIN2
        (1 << 7);   // Right BIN2

    shift_out(direction);
    ESP_LOGI(TAG, "direction configured to forward");
}

void stop()
{
    gpio_set_level(LEFT_EN, 0);
    gpio_set_level(RIGHT_EN, 0);
    gpio_set_level(SR_OE, 1);
}

void start()
{
    gpio_set_level(LEFT_EN, 1);
    gpio_set_level(RIGHT_EN, 1);
    gpio_set_level(SR_OE, 0);
}

float read_ultrasonic_cm(void){
    gpio_set_level(USS_TRIG,  0);
    ets_delay_us(2);

    gpio_set_level(USS_TRIG, 1);
    ets_delay_us(10);

    gpio_set_level(USS_TRIG, 0);

    uint32_t timeout = 50000; // 50ms timeout
    while(gpio_get_level(USS_ECHO) == 0){
        --timeout;
        if (timeout == 0) {
            // sensor timeout
            return -1.0;
        }
    }

    // start timing
    int64_t start_time = esp_timer_get_time();
    
    // wait for echo pin to go low
    timeout = 50000;
    while(gpio_get_level(USS_ECHO) == 1) {
        --timeout;
        if(timeout == 0){
            return -1.0;
        }
    }

    // end timing
    int64_t end_time = esp_timer_get_time();
    int64_t duration = end_time - start_time;

    // calculate distance in centimetres
    // speed of sound = 0.0343 cm/us. Divide by 2 for the round-trip journey.
    float distance = (duration*0.0343f)/ 2.0f;

    return distance;
}

float get_left_distance(void){
    float dist = 0;

    iot_servo_write_angle(servo, 180);
    vTaskDelay(pdMS_TO_TICKS(10));
    
    dist = read_ultrasonic_cm();

    // reset servo
    iot_servo_write_angle(servo, 90);

    return dist;
}

float get_right_distance(void){
    float dist = 0;

    iot_servo_write_angle(servo, 0);
    vTaskDelay(pdMS_TO_TICKS(10));

    // measure
    dist = read_ultrasonic_cm();

    //reset servo
    iot_servo_write_angle(servo, 90);

    return dist;
}

obstacle_distance getDistance(void){
    obstacle_distance dist;

    //get left distance
    dist.left = get_left_distance();

    //get right distance
    dist.right = get_right_distance();

    return dist;
}


void app_main(void)
{
    ESP_LOGI(TAG, "app started");

     gpio_config_t io_out_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask =
            (1ULL << LR_PWM) |
            (1ULL << LF_PWM) |
            (1ULL << RF_PWM) |
            (1ULL << RR_PWM) |
            (1ULL << LEFT_EN) |
            (1ULL << RIGHT_EN) |
            (1ULL << SR_DATA) |
            (1ULL << SR_CLOCK) |
            (1ULL << SR_LATCH) |
            (1ULL << SR_OE) |
            (1ULL << USS_TRIG)
    };
 
    gpio_config(&io_out_conf);

         gpio_config_t io_in_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask =
            (1ULL << USS_ECHO)
    };
 
    gpio_config(&io_in_conf);

    // full speed
    gpio_set_level(LR_PWM, 1);
    gpio_set_level(LF_PWM, 1);
    gpio_set_level(RF_PWM, 1);
    gpio_set_level(RR_PWM, 1);

    // enable both motors
    gpio_set_level(LEFT_EN, 1);
    gpio_set_level(RIGHT_EN, 1);
    gpio_set_level(SR_OE, 1);

    ESP_LOGI(TAG, "levels set");

    /*
    // byte mapping
    0 -> LEFT AIN1
    1 -> LEFT AIN2
    2 -> LEFT BIN1
    3 -> LEFT BIN2
    4 -> RIGHT AIN2
    5 -> RIGHT AIN1
    6 -> RIGHT BIN1
    7 -> RIGHT BIN2
    
    uint8_t direction =
        (1 << 0) |  // Left AIN1
        (1 << 2) |  // Left BIN1
        (1 << 5) |  // Right AIN1
        (1 << 6);   // Right BIN1

    shift_out(direction);

    */

    // init servo
    servo_config_t servo_cfg = {
        .max_angle = 180,
        .min_width_us = SERVO_MIN_US,
        .max_width_us = SERVO_MAX_US,
        .freq = 50,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_number = LEDC_TIMER_0,
        .channel = LEDC_CHANNEL_0,
        .gpio_num = SERVO_GPIO,
    };

    // init servo
    ESP_ERROR_CHECK(iot_servo_new(&servo_cfg, &servo));

    // Centre first and let it settle before asking for any travel
    ESP_ERROR_CHECK(iot_servo_write_angle(servo, 90));
    ESP_LOGI(TAG, "servo centred on GPIO%d (%d-%dus)",
             SERVO_GPIO, SERVO_MIN_US, SERVO_MAX_US);
    vTaskDelay(pdMS_TO_TICKS(1000));

    start();

    while (1) {
        //check distance
        float distance = read_ultrasonic_cm();
        if (distance < 30) {
            //check right
            obstacle_distance dist = getDistance();

            if (dist.right < dist.left) {
                turn_left();
            } else {
                turn_right();
            }

            // delay to allow vehicle to turn
            vTaskDelay(pdMS_TO_TICKS(1000));
        }

        forward();
        
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}
