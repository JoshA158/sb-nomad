#include <stdio.h>
#include <math.h>
#include <cmath>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "freertos/queue.h"
#include "bno055.h"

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

static const char *TAG = "nomad_imu";

// ---------------------------------------------------------------------------
// Cross-task handles
//
// readBNO() fans its readings out to two other FreeRTOS tasks via direct
// task notifications: the PID task (pidAlgorithm, in pid_control.cpp) and
// the UART bridge task (piCommunication, in uart_bridge.cpp). Those tasks
// own their own handles and register them here so this module can notify
// them without a hard compile-time dependency on their source files.
//
// In the full firmware these two handles live in a shared header
// (e.g. tasks.h) and are defined once by main.cpp / the task-creation code
// that spins up pidAlgorithm and piCommunication. They're defined as NULL
// here only so this file can compile and link standalone; readBNO() already
// guards every notification with a NULL check, so running this file alone
// will read the IMU and skip the notify step harmlessly.
// ---------------------------------------------------------------------------

TaskHandle_t pidTaskHandle = NULL;
TaskHandle_t communicationTaskHandle = NULL;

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
//
// Summary of IMU Integration in Full System:
//   - Euler pitch/yaw are packed into a single uint32_t (valuePacker) and
//     pushed via xTaskNotify() with eSetValueWithOverwrite to both
//     pidTaskHandle and communicationTaskHandle. Using the notification
//     value itself as the payload (rather than a queue) means each
//     receiving task always sees only the latest reading with minimal overhead between message transmission. 
//     If a task is busy and misses a cycle, the next notification simply overwrites the
//     pending value instead of backing up a queue of stale readings.
//   - pidAlgorithm() (pid_control.cpp) unpacks this value every tick to
//     drive the tilt-control inner loop.
//   - piCommunication() (uart_bridge.cpp) unpacks the same value to relay
//     pitch/yaw to the Raspberry Pi over UART.
//   - The full orientation quaternion is sent separately, via
//     quaternionQueue, to piCommunication() only (the PID loop only needs
//     pitch/yaw, not the full quaternion).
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

// Standalone entry point -- brings up just enough of the system (I2C bus,
// BNO055 device, and the readBNO task) to run this module on its own.
// In the full firmware this init logic lives in the shared app_main() in
// main.cpp alongside motor/UART setup; it's reproduced here only so this
// file is independently buildable and flashable.
extern "C" void app_main(void) {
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
}
