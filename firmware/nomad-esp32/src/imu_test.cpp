#include <stdio.h>
#include "bno055.h"
#include "esp_log.h"

static const char *BNO055_Tag = bno055;

// Entry Point for ESP IDF
extern "C" void app_main(void) {
    esp_log_level_set("*", ESP_LOG_ERROR);
    esp_log_level_set(BNO055 Tag, ESP_LOG_VERBOSE);



    xTaskCreatePinnedToCore(
        imu_BNO055,
        "Pitch and Linear Acceleration Reader",
        4096,
        NULL,
        5,
        NULL, 
        0
    );
}

