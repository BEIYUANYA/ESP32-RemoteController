#pragma once

#include "esp_err.h"
#include <stdint.h>

esp_err_t at24c02_init(void);
esp_err_t at24c02_read(uint16_t addr, uint8_t *buf, size_t len);
esp_err_t at24c02_write(uint16_t addr, const uint8_t *buf, size_t len);

uint32_t at24c02_boot_count(void);
esp_err_t at24c02_reset_boot_count(void);