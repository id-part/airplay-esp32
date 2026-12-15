// SPDX-FileCopyrightText: 2026 airplay-esp32 contributors
// SPDX-License-Identifier: GPL-3.0-or-later

/* Compiled into the TinyUSB target (see main/CMakeLists.txt). */

#include "usb_bus.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tusb.h"

static const char *TAG = "usb_bus";

void usb_bus_reconnect(uint32_t off_ms) {
  if (!tud_disconnect()) {
    ESP_LOGW(TAG, "Controller cannot detach; host keeps the old device");
    return;
  }
  vTaskDelay(pdMS_TO_TICKS(off_ms));
  tud_connect();
  ESP_LOGI(TAG, "Reattached after %u ms off the bus", (unsigned)off_ms);
}
