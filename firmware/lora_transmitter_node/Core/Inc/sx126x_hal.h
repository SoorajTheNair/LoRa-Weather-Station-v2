#ifndef SX126X_HAL_H
#define SX126X_HAL_H

#include <stdint.h>

typedef enum {
    SX126X_HAL_STATUS_OK    = 0,
    SX126X_HAL_STATUS_ERROR = 1,
} sx126x_hal_status_t;

sx126x_hal_status_t sx126x_hal_write  (const void* context,
                                        const uint8_t* cmd,  uint16_t cmd_len,
                                        const uint8_t* data, uint16_t data_len);

sx126x_hal_status_t sx126x_hal_read   (const void* context,
                                        const uint8_t* cmd,  uint16_t cmd_len,
                                        uint8_t* data,       uint16_t data_len);

sx126x_hal_status_t sx126x_hal_reset  (const void* context);
sx126x_hal_status_t sx126x_hal_wakeup (const void* context);

#endif /* SX126X_HAL_H */
