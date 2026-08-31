#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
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

// Motor speed PWM: LEDC timer 1
// Timer 0 / channel 0 belongs to the servo
#define MOTOR_PWM_FREQ_HZ 20000  // 20 kHz
#define MOTOR_PWM_MAX_DUTY 1023  // 10-bit duty resolution
#define MOTOR_SPEED_PCT 50       // cruising speed, % of full

#define DBG_SR_OE 1

const char *TAG = "ROBOT";

servo_handle_t servo = NULL;

typedef struct {
    float left;
    float right;
} obstacle_distance;

static void shift_out(uint8_t value)
{
    gpio_set_level(SR_LATCH, 0);
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(SR_CLOCK, 0);
        gpio_set_level(SR_DATA, (value >> i) & 0x01);
        gpio_set_level(SR_CLOCK, 1);
    }

    // Latch shift register
    gpio_set_level(SR_LATCH, 1);
    gpio_set_level(SR_LATCH, 0);
}

void stop()
{
    gpio_set_level(LEFT_EN, 0);
    gpio_set_level(RIGHT_EN, 0);
    gpio_set_level(SR_OE, 1);
}

void move()
{
    gpio_set_level(LEFT_EN, 1);
    gpio_set_level(RIGHT_EN, 1);
    gpio_set_level(SR_OE, 0 || !DBG_SR_OE);
}

void on()
{
    gpio_set_level(SR_OE, 0 || !DBG_SR_OE);
}

static void motor_pwm_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    const gpio_num_t pwm_pins[4] = { LR_PWM, LF_PWM, RF_PWM, RR_PWM };
    for (int i = 0; i < 4; i++) {
        ESP_ERROR_CHECK(ledc_bind_channel_timer(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i, LEDC_TIMER_1));
        ledc_channel_config_t ch_cfg = {
            .gpio_num = pwm_pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_1 + i,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_1,
            .duty = 0, // motors stay off until set_motor_speed()
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
}

void set_motor_speed(uint8_t percent)
{
    if (percent > 100) percent = 100;
    uint32_t duty = (percent * MOTOR_PWM_MAX_DUTY) / 100;
    for (int i = 0; i < 4; i++) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i);
    }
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

void backward()
{
    uint8_t direction =
        (1 << 1) |  // Left AIN2
        (1 << 3) |  // Left BIN2
        (1 << 5) |  // Right AIN1
        (1 << 6);   // Right BIN1

    shift_out(direction);
    ESP_LOGI(TAG, "direction configured to backward");
}

float read_ultrasonic_cm(void) {
    // 1. Ensure clean low state
    gpio_set_level(USS_TRIG, 0);
    ets_delay_us(2);

    // 2. Trigger the sensor with a clean 10us High pulse
    gpio_set_level(USS_TRIG, 1);
    ets_delay_us(10);
    gpio_set_level(USS_TRIG, 0);

    // 3. Wait for Echo pin to go HIGH (with a real 50ms timestamped timeout)
    int64_t start_wait = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 0) {
        if ((esp_timer_get_time() - start_wait) > 50000) { 
            ESP_LOGE(TAG, "Timeout waiting for Echo HIGH");
            return -1.0f; 
        }
    }

    // 4. Echo pin is HIGH, capture the start time
    int64_t echo_start = esp_timer_get_time();
    
    // 5. Wait till the ECHO pin goes low
    while (gpio_get_level(USS_ECHO) == 1) {
        if ((esp_timer_get_time() - echo_start) > 50000) { 
            ESP_LOGE(TAG, "Timeout waiting for Echo LOW (Out of range)");
            return -1.0f; 
        }
    }

    // 6. Capture the finish time and measure duration
    int64_t echo_end = esp_timer_get_time();
    int64_t duration = echo_end - echo_start;

    // Calculate distance: (duration_us * speed_of_sound) / 2
    float distance = (duration * 0.0343f) / 2.0f;

    return distance;
}


float get_left_distance(void){
    float dist = 0;

    iot_servo_write_angle(servo, 180);
    vTaskDelay(pdMS_TO_TICKS(300)); 
    
    dist = read_ultrasonic_cm();

    ESP_LOGI(TAG, "left distance: %.2f cm", dist);

    iot_servo_write_angle(servo, 90);
    vTaskDelay(pdMS_TO_TICKS(300));

    return dist;
}

float get_right_distance(void){
    float dist = 0;

    iot_servo_write_angle(servo, 0);
    vTaskDelay(pdMS_TO_TICKS(300));

    dist = read_ultrasonic_cm();

    ESP_LOGI(TAG, "right distance: %.2f cm", dist);

    iot_servo_write_angle(servo, 90);
    vTaskDelay(pdMS_TO_TICKS(300));

    return dist;
}

float get_front_distance(void){
    float dist = 0;
    float current_angle = 90;

    iot_servo_read_angle(servo, &current_angle);
    if (current_angle != 90) {
        ESP_LOGI(TAG, "servo not centred, centering now");
        iot_servo_write_angle(servo, 90);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    dist = read_ultrasonic_cm();
    ESP_LOGI(TAG, "front distance: %.2f cm", dist);

    return dist;
}

obstacle_distance getDistance(void){
    obstacle_distance dist;

    //get left distance
    dist.left = get_left_distance();

    //get right distance
    dist.right = get_right_distance();

    // A timeout (-1.0) means "no echo" = open space, not a wall at 0 cm.
    // Map invalid readings to a large distance so the turn decision
    // favours the genuinely open side.
    if (dist.left <= 0)  dist.left = 999.0f;
    if (dist.right <= 0) dist.right = 999.0f;

    return dist;
}


void app_main(void)
{
    ESP_LOGI(TAG, "app started");

     gpio_config_t io_out_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask =
            // the four *_PWM pins are claimed by LEDC in motor_pwm_init()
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

    // motor speed: PWM the drivers' speed inputs (was static full speed)
    motor_pwm_init();
    set_motor_speed(MOTOR_SPEED_PCT);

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

    on();

    while (1) {
        float distance = get_front_distance();
        if (distance > 0 && distance < 50) { // >0 rejects the -1.0 timeout reading
            stop();

            // move back a bit to give space for pivot turn
            backward();
            move();
            vTaskDelay(pdMS_TO_TICKS(500));
            stop();

            obstacle_distance dist = getDistance();
            if (dist.right < dist.left) {
                turn_left();
            } else {
                turn_right();
            }

            move();
            // Delay to allow vehicle to complete its pivot turn frame
            vTaskDelay(pdMS_TO_TICKS(1000));
            stop();
        }

        // Resume moving forward
        forward();
        move();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
