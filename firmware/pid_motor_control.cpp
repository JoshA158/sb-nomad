#include <stdio.h>
#include <math.h>
#include <cmath>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/queue.h"
#include "driver/rmt_tx.h"

static const char *TAG = "nomad_pid_motor";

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

// ---------------------------------------------------------------------------
// Cross-task handles / queues
//
// pidAlgorithm() is fed from two other FreeRTOS tasks that live outside this
// file:
//   - readBNO() (imu.cpp) calls xTaskNotify(pidTaskHandle, bnoValues,
//     eSetValueWithOverwrite) once per IMU sample (100Hz). pidAlgorithm()
//     blocks on xTaskNotifyWait() below and unpacks that value into
//     pitch/yaw every tick -- this is the tilt-loop's only sensor input.
//   - piCommunication() (uart_bridge.cpp) receives linear/angular velocity
//     setpoints from the Raspberry Pi over UART and pushes them into
//     linearVelocityCommandsQueue / angularVelocityCommandsQueue.
//     pidAlgorithm() drains those queues (non-blocking) each tick to ramp
//     its "ideal" tilt and "turn" targets toward the latest commanded
//     values.
//
// In the full firmware, pidTaskHandle is defined once (e.g. in a shared
// tasks.h) and populated by the xTaskCreatePinnedToCore() call that spins up
// pidAlgorithm -- the same handle is what imu.cpp notifies. The two command
// queues are likewise created once, in piCommunication(), and referenced
// here by extern-style declaration. They're stubbed/created locally in this
// file's app_main() purely so the file compiles and links standalone.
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

// BNO055 Value Unpacker Helper Function
//
// Mirrors valuePacker() in imu.cpp -- readBNO() packs pitch/yaw into a
// single uint32_t before notifying this task, and this is the matching
// unpack step run on the receiving end.
inline void valueUnpacker(uint32_t bnoValues, float *pitch, float *yaw) {
    // Isolate the upper and lower halves
    int16_t rawPitch = static_cast<int16_t>(bnoValues >> 16);
    int16_t rawYaw = static_cast<int16_t>(bnoValues & 0xFFFF);

    // Convert back to floating-point numbers
    *pitch = static_cast<float>(rawPitch) / 100;
    *yaw = static_cast<float>(rawYaw) / 100;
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
        // Blocks here until readBNO() (imu.cpp) delivers the next notification;
        // the notification's value IS the packed pitch/yaw payload (see
        // valueUnpacker below), so no separate queue read is needed for IMU data.
        if (xTaskNotifyWait(0x00, ULONG_MAX, &bnoValues, 100) == pdTRUE) {
            // Unpack BNO Values 
            valueUnpacker(bnoValues, &pitch, &yaw);
            actual = pitch;

            // Ramp Up to New Ideal Tilt Based on Linear Velocity Command
            // Non-blocking read: pulls the latest setpoint pushed by
            // piCommunication() (uart_bridge.cpp) from the Pi over UART.
            xQueueReceive(linearVelocityCommandsQueue, &newIdeal, pdMS_TO_TICKS(0));
            if (ideal < newIdeal && fabsf(newIdeal - ideal) >= 0.1) {
                ideal += 0.1;
            } else if (ideal > newIdeal && fabsf(ideal - newIdeal) >= 0.1) {
                ideal -= 0.1;
            } else { 
                ideal = newIdeal;
            }

            // Ramp Up to New Ideal Turn Based on Angular Velocity Command
            // Same pattern as above, drained from angularVelocityCommandsQueue.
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

// Standalone entry point -- brings up just enough of the system (DIR GPIOs,
// RMT TX channels/encoders for both steppers, and the pidAlgorithm task) to
// run this module on its own. In the full firmware this init logic lives in
// the shared app_main() in main.cpp alongside IMU/UART setup; it's
// reproduced here only so this file is independently buildable and
// flashable. The command queues are created locally too, standing in for
// the ones normally created inside piCommunication() (uart_bridge.cpp).
extern "C" void app_main(void) {
    // Stand-in for the queues piCommunication() (uart_bridge.cpp) normally
    // creates and feeds from UART-received velocity commands.
    linearVelocityCommandsQueue = xQueueCreate(4, sizeof(float));
    angularVelocityCommandsQueue = xQueueCreate(4, sizeof(float));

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
}
