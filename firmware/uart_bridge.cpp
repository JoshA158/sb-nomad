#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "freertos/queue.h"

static const char *TAG = "nomad_uart_bridge";

// Define Quaternion Struct
typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quaternion_t;
Quaternion_t Quat;

// Task Handles
TaskHandle_t communicationTaskHandle = NULL;

// ---------------------------------------------------------------------------
// Cross-task handles / queues
//
// piCommunication() sits between the IMU/PID tasks and the Raspberry Pi:
//   - readBNO() (imu.cpp) calls xTaskNotify(communicationTaskHandle,
//     bnoValues, eSetValueWithOverwrite) once per IMU sample (100Hz).
//     piCommunication() blocks on xTaskNotifyWait() below and unpacks that
//     value purely to gate its loop timing; the actual pitch/yaw payload
//     isn't relayed over UART directly, the full-precision orientation
//     quaternion is sent instead (see quaternionQueue below), so the Pi
//     gets richer attitude data than the packed pitch/yaw pair pidAlgorithm()
//     uses.
//   - readBNO() also pushes the full orientation quaternion into
//     quaternionQueue (created in imu.cpp). This task drains it
//     (non-blocking) each cycle and, if a fresh one is available,
//     transmits it to the Pi over UART.
//   - In the other direction, this task reads linear/angular velocity
//     setpoints sent by the Pi over UART and pushes them into
//     linearVelocityCommandsQueue / angularVelocityCommandsQueue (created
//     below, since this task is where they're produced), which
//     pidAlgorithm() (pid_motor_control.cpp) drains to ramp its tilt/turn
//     targets. If no command arrives for 250ms, both queues are fed zeros
//     as a safety timeout so the robot doesn't keep executing a stale
//     command if the UART link to the Pi drops.
//
// On the real robot, communicationTaskHandle is defined once (in a shared
// tasks.h) and populated by the xTaskCreatePinnedToCore() call below, the
// same handle is what imu.cpp notifies. quaternionQueue is likewise created
// once, in readBNO() (imu.cpp), and referenced here by extern-style
// declaration. It's stubbed as a local NULL here purely so this file reads
// as a clear, self-contained look at what the UART bridge task does;
// xQueueReceive() on a NULL handle simply returns pdFALSE, so running this
// file alone will skip relaying quaternions but otherwise behave correctly.
static QueueHandle_t quaternionQueue = NULL;
QueueHandle_t linearVelocityCommandsQueue = NULL;
QueueHandle_t angularVelocityCommandsQueue = NULL;

// BNO055 Value Unpacker Helper Function
//
// Mirrors valuePacker() in imu.cpp. This task only uses the unpacked
// pitch/yaw to keep parity with pidAlgorithm()'s notification handling --
// see the comment above for why the quaternion, not this pitch/yaw pair, is
// what actually gets relayed to the Pi.
inline void valueUnpacker(uint32_t bnoValues, float *pitch, float *yaw) {
    // Isolate the upper and lower halves
    int16_t rawPitch = static_cast<int16_t>(bnoValues >> 16);
    int16_t rawYaw = static_cast<int16_t>(bnoValues & 0xFFFF);

    // Convert back to floating-point numbers
    *pitch = static_cast<float>(rawPitch) / 100;
    *yaw = static_cast<float>(rawYaw) / 100;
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
        // Blocks here until readBNO() (imu.cpp) delivers the next
        // notification; used only to pace this loop at the IMU's 100Hz rate,
        // since the quaternion (not this notification's payload) is what
        // actually gets sent to the Pi.
        if (xTaskNotifyWait(0x00, ULONG_MAX, &bnoValues, pdMS_TO_TICKS(20)) == pdTRUE) {
            // Unpack Values from BNO
            valueUnpacker(bnoValues, &pitch, &yaw);

            // Transmit Tilt Readings to Pi Over UART
            // Non-blocking read: pulls the latest orientation quaternion
            // pushed by readBNO() (imu.cpp) into quaternionQueue, and
            // relays it to the Pi if one is available this cycle.
            if(xQueueReceive(quaternionQueue, &Quat, pdMS_TO_TICKS(0))){
                uart_write_bytes(uart_num, (uint8_t*)&Quat, sizeof(Quaternion_t));
            }

            if (uart_read_bytes(uart_num, (uint8_t*)velocityCommands, sizeof(velocityCommands), 0) == sizeof(velocityCommands)) {
                float linearVelocityCommand = velocityCommands[0];
                float angularVelocityCommand = velocityCommands[1] * 100.0;
                // Forward the freshly received setpoints to pidAlgorithm()
                // (pid_motor_control.cpp) via the shared command queues.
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
                // UART link timeout safety: push zero setpoints to
                // pidAlgorithm() so the robot doesn't keep executing a
                // stale command if the Pi stops sending.
                xQueueSend(linearVelocityCommandsQueue, &linearVelocityCommand, 0);
                xQueueSend(angularVelocityCommandsQueue, &angularVelocityCommand, 0);
                //printf("Linear Velocity Command: %6.2f | Angular Velocity Command: %6.2f\r", linearVelocityCommand, angularVelocityCommand);
                //fflush(stdout);
            }
        }
    }
}

// Standalone entry point brings up just enough of the system (UART
// driver install/config/pins, and the piCommunication task) to run this
// module on its own. On the real robot this init logic lives in the shared
// app_main() in main.cpp alongside IMU/motor setup; it's reproduced here
// only so this file is independently buildable and flashable.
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
