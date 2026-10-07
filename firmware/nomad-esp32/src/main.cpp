#include <stdio.h>
#include <math.h>
#include <cmath>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "freertos/queue.h"
#include "bno055.h"
#include "driver/rmt_tx.h"

// Global Instance Handle for BNO
bno055_t bno055 = {};

// Define Quaternion Struct
typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quaternion_t;
Quaternion_t Quat;

// Handle for Quaternion Queue
static QueueHandle_t quaternionQueue = NULL;

static const char *TAG = "nomad_motors";

// Configure Stepper Motors
#define STEP_01 GPIO_NUM_25
#define DIR_01  GPIO_NUM_26
#define STEP_02 GPIO_NUM_33
#define DIR_02  GPIO_NUM_32

#define MIN_STEP_FREQ_HZ 50

#define STEPPER01_FORWARD 1
#define STEPPER01_BACKWARD !STEPPER01_FORWARD
#define STEPPER02_FORWARD 0
#define STEPPER02_BACKWARD !STEPPER02_FORWARD

#define STEPPER01_RESOLUTION_HZ 1000000 // 1MHz resolution
#define STEPPER02_RESOLUTION_HZ 1000000 // 1MHz resolution

// PID tick period, must match readBNO's notification period (10ms -> 100Hz)
#define PID_DT_S 0.01f
#define PID_RATE_HZ (1.0f / PID_DT_S)

// Acceleration limit for commanded step frequency. Set high enough that a
// full 0 -> max-realistic-speed swing completes within a single PID tick,
// making the ramp effectively instant while keeping the slew-limit code path
// in place in case it ever needs dialing back down (e.g. if skipped steps
// reappear under real chassis load vs. the bare bench test).
#define ACCEL_STEPS_PER_SEC2 500000.0f

// Symbol buffer size -- one rmt_symbol_word_t per step pulse, built and sent
// each PID tick. Independent of hardware loop support since the copy encoder
// transmits the array directly rather than relying on hardware repetition.
#define MOTOR_STEP_BUF_LEN 64
static rmt_symbol_word_t step_symbols_01[MOTOR_STEP_BUF_LEN];
static rmt_symbol_word_t step_symbols_02[MOTOR_STEP_BUF_LEN];

// RMT Channel and Encoder Handles
rmt_channel_handle_t motor_chan_01 = NULL;
rmt_channel_handle_t motor_chan_02 = NULL;
rmt_encoder_handle_t copy_encoder_01 = NULL;
rmt_encoder_handle_t copy_encoder_02 = NULL;

// Task Handles
TaskHandle_t pidTaskHandle = NULL;
TaskHandle_t communicationTaskHandle = NULL;

// Queue Handle
static QueueHandle_t linearVelocityCommandsQueue = NULL;
static QueueHandle_t angularVelocityCommandsQueue = NULL;
 
// Build `count` step-pulse symbols at the given frequency into the buffer
static void fill_step_symbols(rmt_symbol_word_t *buf, uint32_t count, uint32_t resolution_hz, uint32_t freq_hz) {
    uint32_t half_period = resolution_hz / freq_hz / 2;
    for (uint32_t i = 0; i < count; i++) {
        buf[i].level0 = 0;
        buf[i].duration0 = half_period;
        buf[i].level1 = 1;
        buf[i].duration1 = half_period;
    }
}

// BNO055 Value Packing Helper Function
inline uint32_t valuePacker(float pitch, float yaw) {
    // Round and cast to signed 16-bit integers
    int16_t intPitch = static_cast<int16_t>(std::roundf(pitch * 100));
    int16_t intYaw = static_cast<int16_t>(std::roundf(yaw * 100));

    // Convert to Unsigned Integers
    uint16_t uintPitch = static_cast<uint16_t>(intPitch);
    uint16_t uintYaw = static_cast<uint16_t>(intYaw);

    return (static_cast<uint32_t>(uintPitch) << 16) | (uintYaw & 0xFFFF);
}

// BNO055 Value Unpacker Helper Function
inline void valueUnpacker(uint32_t bnoValues, float *pitch, float *yaw) {
    // Isolate the upper and lower halves
    int16_t rawPitch = static_cast<int16_t>(bnoValues >> 16);
    int16_t rawYaw = static_cast<int16_t>(bnoValues & 0xFFFF);

    // Convert back to floating-point numbers
    *pitch = static_cast<float>(rawPitch) / 100;
    *yaw = static_cast<float>(rawYaw) / 100;
}

// Task: Read IMU BNO055 and Communicate Values to PID Task and Communication Task
void readBNO(void *parameter) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10); // 100Hz
    
    // Create Quaternion Queue
    quaternionQueue = xQueueCreate(4,sizeof(Quaternion_t));

    while (1) {
        // Read BNO Euler Angle and Linear Acceleration
        if (bno055_get_readings(&bno055, EULER_ANGLE) == ESP_OK && bno055_get_readings(&bno055, QUATERNION) == ESP_OK) {
            // Pack Pitch and Yaw into a single uint32_t
            uint32_t bnoValues = valuePacker(bno055.euler_angle.pitch, bno055.euler_angle.yaw);
            //printf("Pitch: %6.2f | Linear Acceleration: %6.2f\r", bno055.euler_angle.pitch, bno055.linear_acceleration.x);
            //fflush(stdout);

            // Notify PID Task of a New Value
            if (pidTaskHandle != NULL) {
                xTaskNotify(pidTaskHandle, bnoValues, eSetValueWithOverwrite);
                xTaskNotify(communicationTaskHandle, bnoValues, eSetValueWithOverwrite);
            }

            // Pass Quaternion to Quaternion Queue
            if (communicationTaskHandle != NULL) {
                Quat.w = bno055.quaternion.w;
                Quat.x = bno055.quaternion.x;
                Quat.y = bno055.quaternion.y;
                Quat.z = bno055.quaternion.z;
                
                xQueueSend(quaternionQueue, &Quat, 0);
            }

        } else {
            ESP_LOGW(TAG, "BNO055 Read Failed");
        }
        // 10ms Delay Between Cycles
        vTaskDelayUntil(&xLastWakeTime, period);
    }
}

// Task: Run PID Algorithm
void pidAlgorithm(void *parameter) {
    // Received PID Values
    uint32_t bnoValues;
    float pitch = 0.0f;
    float yaw = 0.0f;

    // Tilt PID Loop Values
    static float ideal = 0.0;
    static float newIdeal = 0.0;
    static float turn = 0.0;
    static float newTurn = 0.0f;
    static float actual = 0.0;
    static float error = 0.0;
    
    static float Kp = 26.0;
    static float Ki = 100.0;
    static float Kd = 0.35;

    float proportional = 0.0;
    float integral = 0.0;
    float derivative = 0.0;
    float output = 0.0;

    static float previous_error = 0.0f;

    // Timing Values
    float dt = PID_DT_S;
    
    // Ramped (slew-rate-limited) commanded frequency per motor, persists across ticks
    static float freq_commanded_01 = 0.0f;
    static float freq_commanded_02 = 0.0f;
    const float max_delta = ACCEL_STEPS_PER_SEC2 * PID_DT_S; // max frequency change allowed this tick

    while (1) {
        // Take BNO Readings and Run Task
        if (xTaskNotifyWait(0x00, ULONG_MAX, &bnoValues, 100) == pdTRUE) {
            // Unpack BNO Values 
            valueUnpacker(bnoValues, &pitch, &yaw);
            actual = pitch;

            // Ramp Up to New Ideal Tilt Based on Linear Velocity Command
            xQueueReceive(linearVelocityCommandsQueue, &newIdeal, pdMS_TO_TICKS(0));
            if (ideal < newIdeal && fabsf(newIdeal - ideal) >= 0.1) {
                ideal += 0.1;
            } else if (ideal > newIdeal && fabsf(ideal - newIdeal) >= 0.1) {
                ideal -= 0.1;
            } else { 
                ideal = newIdeal;
            }

            // Ramp Up to New Ideal Turn Based on Angular Velocity Command
            xQueueReceive(angularVelocityCommandsQueue, &newTurn, pdMS_TO_TICKS(0));
            if (turn < newTurn && fabsf(newTurn - turn) >= 10) {
                turn += 10;
            } else if (turn > newTurn && fabsf(turn - newTurn) >= 10) {
                turn -= 10;
            } else { 
                turn = newTurn;
            }

            // Calculate Tilt Error
            error = actual - ideal;

            // Proportional
            float boost = exp(0.015 * fabs(error));
            proportional = boost * error;

            // Integral - Trapezoidal Rule
            integral += (previous_error + error) * 0.5 * dt;
            if (integral > 100.0) {
                integral = 100.0f;
            } else if (integral < -100) {
                integral = -100.0f;
            }

            // Derivative
            derivative = (error - previous_error) / dt;
            previous_error = error;

            // PID Output
            output = Kp * proportional + Ki * integral + Kd * derivative;

            // Set Motor Speed
            int SCALE_FACTOR = 10;
            float motor_speed = SCALE_FACTOR * output;

            if (motor_speed > 5000.0) {
                motor_speed = 5000.0f;
            } else if (motor_speed < -5000) {
                motor_speed = -5000.0f;
            }

            // Safety Stop
            if (actual >= 45.0 || actual <= -45.0) {
                motor_speed = 0.0f;
                integral = 0.0f;
            }

            float freq_target_01 = fabsf(motor_speed + turn);
            float freq_target_02 = fabsf(motor_speed - turn); // same magnitude — adjust if mixing in turn correction

            // Ramp toward target frequency
            if (freq_target_01 > freq_commanded_01 + max_delta) {
                freq_commanded_01 += max_delta;
            } else if (freq_target_01 < freq_commanded_01 - max_delta) {
                freq_commanded_01 -= max_delta;
            } else {
                freq_commanded_01 = freq_target_01;
            }

            if (freq_target_02 > freq_commanded_02 + max_delta) {
                freq_commanded_02 += max_delta;
            } else if (freq_target_02 < freq_commanded_02 - max_delta) {
                freq_commanded_02 -= max_delta;
            } else {
                freq_commanded_02 = freq_target_02;
            }

            float freq_01 = freq_commanded_01;
            float freq_02 = freq_commanded_02;

            gpio_set_level(DIR_01, motor_speed >= 0 ? STEPPER01_FORWARD : STEPPER01_BACKWARD);
            gpio_set_level(DIR_02, motor_speed >= 0 ? STEPPER02_FORWARD : STEPPER02_BACKWARD);

            // Motor 01: build the step-pulse symbol array for this tick and transmit
            // it directly via the copy encoder -- one real rmt_symbol_word_t per step,
            // no dependence on hardware loop_count or the broken uniform encoder.
            if (freq_01 > (float)MIN_STEP_FREQ_HZ) {
                uint32_t step_freq_01 = (uint32_t)freq_01;
                uint32_t steps_01 = step_freq_01 / (uint32_t)PID_RATE_HZ;
                if (steps_01 < 1) steps_01 = 1;
                if (steps_01 > MOTOR_STEP_BUF_LEN) steps_01 = MOTOR_STEP_BUF_LEN; // clamp to buffer size

                fill_step_symbols(step_symbols_01, steps_01, STEPPER01_RESOLUTION_HZ, step_freq_01);

                rmt_transmit_config_t tx_conf_01 = {};
                ESP_ERROR_CHECK(rmt_transmit(motor_chan_01, copy_encoder_01,
                                              step_symbols_01, steps_01 * sizeof(rmt_symbol_word_t), &tx_conf_01));
            }

            // Motor 02: same pattern, independent buffer
            if (freq_02 > (float)MIN_STEP_FREQ_HZ) {
                uint32_t step_freq_02 = (uint32_t)freq_02;
                uint32_t steps_02 = step_freq_02 / (uint32_t)PID_RATE_HZ;
                if (steps_02 < 1) steps_02 = 1;
                if (steps_02 > MOTOR_STEP_BUF_LEN) steps_02 = MOTOR_STEP_BUF_LEN;

                fill_step_symbols(step_symbols_02, steps_02, STEPPER02_RESOLUTION_HZ, step_freq_02);

                rmt_transmit_config_t tx_conf_02 = {};
                ESP_ERROR_CHECK(rmt_transmit(motor_chan_02, copy_encoder_02,
                                              step_symbols_02, steps_02 * sizeof(rmt_symbol_word_t), &tx_conf_02));
            }

            printf("Ideal: %6.2f | Actual: %6.2f | Turn: %6.2f | Motor Speed: %6.2f\r", ideal, actual, turn, motor_speed);
            fflush(stdout);
        }
    }
}


// Task: Communicate With Pi 5 Over UART
void piCommunication(void *parameter) {
    // UART Port Used
    const uart_port_t uart_num = UART_NUM_2;

    // Values Recieved from BNO
    uint32_t bnoValues = 0;
 
    //Values to Communicate to Pi
    float pitch = 0.0f;
    float yaw = 0.0f;

    // Velocity Commands
    float velocityCommands[2];
    float linearVelocityCommand = 0.0f;
    float angularVelocityCommand = 0.0f;
    linearVelocityCommandsQueue = xQueueCreate(4, sizeof(float));
    angularVelocityCommandsQueue = xQueueCreate(4, sizeof(float));
    static uint32_t lastRX = 0;

    while (1) {
        if (xTaskNotifyWait(0x00, ULONG_MAX, &bnoValues, pdMS_TO_TICKS(20)) == pdTRUE) {
            // Unpack Values from BNO
            valueUnpacker(bnoValues, &pitch, &yaw);

            // Transmit Tilt Readings to Pi Over UART
            if(xQueueReceive(quaternionQueue, &Quat, pdMS_TO_TICKS(0))){
                uart_write_bytes(uart_num, (uint8_t*)&Quat, sizeof(Quaternion_t));
            }

            if (uart_read_bytes(uart_num, (uint8_t*)velocityCommands, sizeof(velocityCommands), 0) == sizeof(velocityCommands)) {
                float linearVelocityCommand = velocityCommands[0];
                float angularVelocityCommand = velocityCommands[1] * 100.0;
                xQueueSend(linearVelocityCommandsQueue, &linearVelocityCommand, 0);
                xQueueSend(angularVelocityCommandsQueue, &angularVelocityCommand, 0);
                lastRX = xTaskGetTickCount();
                //printf("Linear Velocity Command: %6.2f | Angular Velocity Command: %6.2f\r", linearVelocityCommand, angularVelocityCommand);
                //fflush(stdout);
            } else {
                //printf("Error Reading UART Commands\r");
                //fflush(stdout);
            }

            if ((xTaskGetTickCount() - lastRX) > pdMS_TO_TICKS(250)) {
                linearVelocityCommand = 0.0f;
                angularVelocityCommand = 0.0f;
                xQueueSend(linearVelocityCommandsQueue, &linearVelocityCommand, 0);
                xQueueSend(angularVelocityCommandsQueue, &angularVelocityCommand, 0);
                //printf("Linear Velocity Command: %6.2f | Angular Velocity Command: %6.2f\r", linearVelocityCommand, angularVelocityCommand);
                //fflush(stdout);
            }
        }
    }
}

// Entry Point for ESP-IDF
extern "C" void app_main(void) {
    //Install UART Driver
    const int uart_buffer_size = (1024 * 2);
    QueueHandle_t uart_queue;
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_2, uart_buffer_size, uart_buffer_size, 10, &uart_queue, 0));

    //Configure UART Parameters
    const uart_port_t uart_num = UART_NUM_2;
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
        .flags = 0,
    };
    ESP_ERROR_CHECK(uart_param_config(uart_num, &uart_config));

    //Specify UART Pins
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_2, 17, 16, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // Configure I2C Master Bus
    i2c_master_bus_config_t i2c_master_conf = {};
    i2c_master_conf.i2c_port = I2C_NUM_0;
    i2c_master_conf.sda_io_num = (gpio_num_t)21;
    i2c_master_conf.scl_io_num = (gpio_num_t)22;
    i2c_master_conf.clk_source = I2C_CLK_SRC_DEFAULT;
    i2c_master_conf.glitch_ignore_cnt = 7;
    i2c_master_conf.intr_priority = 0;
    i2c_master_conf.trans_queue_depth = 0;
    i2c_master_conf.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t i2c_master_bus = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_master_conf, &i2c_master_bus));

    // Attach BNO to I2C Master Bus
    i2c_device_config_t bno055_conf = {};
    bno055_conf.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    bno055_conf.device_address = 0x28;
    bno055_conf.scl_speed_hz = 400000; // 400kHz Fast mode
    bno055_conf.scl_wait_us = 0xffff;
    bno055_conf.flags.disable_ack_check = 0;

    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_master_bus, &bno055_conf, &bno055.config.slave_handle));

    // Initialize/Configure IMU and Load Absolute NDOF Fusion Mode
    ESP_ERROR_CHECK(bno055_initialize(&bno055));
    ESP_ERROR_CHECK(bno055_configure(&bno055, NDOF_MODE, (ACC_MG | GY_RPS | EUL_DEG)));

    // Initialize DIR GPIO's for Motors
    ESP_LOGI(TAG, "Initialize DIR GPIO Pins for Motors");
    gpio_config_t dir_gpio_config = {};
    dir_gpio_config.pin_bit_mask = 1ULL << DIR_01 | 1ULL << DIR_02;
    dir_gpio_config.mode = GPIO_MODE_OUTPUT;
    dir_gpio_config.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&dir_gpio_config));

    // Create RMT TX Motor Channel for Stepper Motor 01
    ESP_LOGI(TAG, "Create RMT TX channel 01");
    rmt_tx_channel_config_t tx_chan_config_01 = {};
    tx_chan_config_01.gpio_num = STEP_01;
    tx_chan_config_01.clk_src = RMT_CLK_SRC_DEFAULT;
    tx_chan_config_01.resolution_hz = STEPPER01_RESOLUTION_HZ;
    tx_chan_config_01.mem_block_symbols = 64;
    tx_chan_config_01.trans_queue_depth = 10; // pending transactions queued in background -> gapless updates
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config_01, &motor_chan_01));

    // Create RMT TX Motor Channel for Stepper Motor 02
    ESP_LOGI(TAG, "Create RMT TX channel 02");
    rmt_tx_channel_config_t tx_chan_config_02 = {};
    tx_chan_config_02.gpio_num = STEP_02;
    tx_chan_config_02.clk_src = RMT_CLK_SRC_DEFAULT;
    tx_chan_config_02.resolution_hz = STEPPER02_RESOLUTION_HZ;
    tx_chan_config_02.mem_block_symbols = 64;
    tx_chan_config_02.trans_queue_depth = 10;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_config_02, &motor_chan_02));

    // Copy encoders -- transmit raw rmt_symbol_word_t arrays as-is, correctly
    // handling arrays that span multiple hardware memory-block refills.
    rmt_copy_encoder_config_t copy_encoder_config_01 = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_encoder_config_01, &copy_encoder_01));

    rmt_copy_encoder_config_t copy_encoder_config_02 = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_encoder_config_02, &copy_encoder_02));

    // Enable RMT Channels
    ESP_LOGI(TAG, "Enable RMT channel 01");
    ESP_ERROR_CHECK(rmt_enable(motor_chan_01));
    ESP_LOGI(TAG, "Enable RMT channel 02");
    ESP_ERROR_CHECK(rmt_enable(motor_chan_02));

    // Task: Read IMU BNO055
    xTaskCreatePinnedToCore(
        readBNO,              // Function Called
        "Read IMU BNO055",    // Task Name
        4096,                 // Stack Size in Bytes
        NULL,                 // Parameter to Pass
        20,                   // Task Priority
        NULL,                 // Task Handle
        0                     // Core Assignment
    );

    // Task: Run Nested PID Algorithm
    xTaskCreatePinnedToCore(
        pidAlgorithm,         // Function Called
        "Run PID Algorithm",  // Task Name
        4096,                 // Stack Size in Bytes
        NULL,                 // Parameter to Pass
        10,                   // Task Priority
        &pidTaskHandle,       // Task Handle
        1                     // Core Assignment
    );

    // Task: Communicate With Pi 5 Over UART
    xTaskCreatePinnedToCore(
        piCommunication,
        "Communicate Tilt and Acceleration Values to Pi and Recieve Commands",
        4096,
        NULL,
        5,
        &communicationTaskHandle,
        0
    );
}