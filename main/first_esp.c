#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "hal/uart_ll.h"
#include "soc/uart_struct.h"

static const char *TAG = "BNO055";
#define BNO055_ADDR         0x28
#define I2C_SCL             22
#define I2C_SDA             21
#define I2C_SPEED_HZ        50000
#define RECALIB_PIN         GPIO_NUM_0

#define REG_CHIP_ID         0x00
#define REG_OPR_MODE        0x3D
#define REG_UNIT_SEL        0x3B
#define REG_EULER_H_LSB     0x1A
#define REG_QUAT_W_LSB      0x20
#define REG_CALIB_STAT      0x35
#define REG_SYS_TRIGGER     0x3F
#define REG_CALIB_DATA      0x55

#define MODE_CONFIG         0x00
#define MODE_NDOF           0x0C

#define OUTPUT_INTERVAL_MS  50    // 20 hz

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;

static esp_err_t bno_read(uint8_t reg, uint8_t *buf, size_t len) {
    return i2c_master_transmit_receive(dev, &reg, 1, buf, len, 200);
}

static esp_err_t bno_write(uint8_t reg, uint8_t val) {
    uint8_t data[2] = {reg, val};
    esp_err_t ret = i2c_master_transmit(dev, data, 2, 200);
    vTaskDelay(pdMS_TO_TICKS(10));
    return ret;
}


static void calib_save(void) {
    bno_write(REG_OPR_MODE, MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(25));
    uint8_t calib[22];
    bno_read(REG_CALIB_DATA, calib, 22);
    nvs_handle_t handle;
    if (nvs_open("bno055", NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_blob(handle, "calib", calib, 22);
        nvs_commit(handle);
        nvs_close(handle);
        ESP_LOGI(TAG, "Calibration saved to flash");
    }
    bno_write(REG_OPR_MODE, MODE_NDOF);
    vTaskDelay(pdMS_TO_TICKS(20));
}

static bool calib_load(void) {
    nvs_handle_t handle;
    uint8_t calib[22];
    size_t len = 22;
    if (nvs_open("bno055", NVS_READONLY, &handle) != ESP_OK) return false;
    esp_err_t ret = nvs_get_blob(handle, "calib", calib, &len);
    nvs_close(handle);
    if (ret != ESP_OK) return false;
    bno_write(REG_OPR_MODE, MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(25));
    for (int i = 0; i < 22; i++) bno_write(REG_CALIB_DATA + i, calib[i]);
    bno_write(REG_OPR_MODE, MODE_NDOF);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_LOGI(TAG, "Calibration loaded from flash");
    return true;
}

static void calib_erase(void) {
    nvs_handle_t handle;
    if (nvs_open("bno055", NVS_READWRITE, &handle) == ESP_OK) {
        nvs_erase_key(handle, "calib");
        nvs_commit(handle);
        nvs_close(handle);
        ESP_LOGW(TAG, "Saved calibration erased");
    }
}


typedef struct { uint8_t sys, gyro, acc, mag; } calib_status_t;

static calib_status_t get_calib_status(void) {
    uint8_t stat;
    bno_read(REG_CALIB_STAT, &stat, 1);
    return (calib_status_t){
        .sys  = (stat >> 6) & 0x03,
        .gyro = (stat >> 4) & 0x03,
        .acc  = (stat >> 2) & 0x03,
        .mag  = (stat >> 0) & 0x03,
    };
}

static bool is_fully_calibrated(void) {
    calib_status_t s = get_calib_status();
    return (s.sys == 3 && s.gyro == 3 && s.acc == 3 && s.mag == 3);
}


typedef struct { float heading, pitch, roll; } euler_t;
typedef struct { float w, x, y, z; } quat_t;

static euler_t get_euler(void) {
    uint8_t raw[6];
    bno_read(REG_EULER_H_LSB, raw, 6);
    return (euler_t){
        .heading = (int16_t)((raw[1] << 8) | raw[0]) / 16.0f,
        .pitch   = (int16_t)((raw[3] << 8) | raw[2]) / 16.0f,
        .roll    = (int16_t)((raw[5] << 8) | raw[4]) / 16.0f,
    };
}

static quat_t get_quat(void) {
    uint8_t raw[8];
    bno_read(REG_QUAT_W_LSB, raw, 8);
    const float scale = 1.0f / (1 << 14);
    return (quat_t){
        .w = (int16_t)((raw[1] << 8) | raw[0]) * scale,
        .x = (int16_t)((raw[3] << 8) | raw[2]) * scale,
        .y = (int16_t)((raw[5] << 8) | raw[4]) * scale,
        .z = (int16_t)((raw[7] << 8) | raw[6]) * scale,
    };
}


static quat_t quat_normalize(quat_t q) {
    float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (n < 0.0001f) return q;
    return (quat_t){ q.w/n, q.x/n, q.y/n, q.z/n };
}

static float quat_to_heading(quat_t q) {
    // Standard yaw extraction from quaternion
    // atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    float yaw_rad = atan2f(
        2.0f * (q.w * q.z + q.x * q.y),
        1.0f - 2.0f * (q.y * q.y + q.z * q.z)
    );

    // Convert radians to degrees
    float yaw_deg = yaw_rad * (180.0f / (float)M_PI);

    // Normalize to 0-360
    if (yaw_deg < 0.0f)    yaw_deg += 360.0f;
    if (yaw_deg >= 360.0f) yaw_deg -= 360.0f;

    return yaw_deg;
}


static esp_err_t bno055_init(void) {
    vTaskDelay(pdMS_TO_TICKS(700));
    uint8_t id = 0;
    bno_read(REG_CHIP_ID, &id, 1);
    if (id != 0xA0) {
        ESP_LOGE(TAG, "BNO055 not found ID=0x%02X", id);
        return ESP_FAIL;
    }
    bno_write(REG_SYS_TRIGGER, 0x20);
    vTaskDelay(pdMS_TO_TICKS(700));
    bno_write(REG_OPR_MODE, MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(25));
    bno_write(REG_UNIT_SEL, 0x00);
    if (calib_load()) {
        ESP_LOGI(TAG, "already saved calibration");
    } else {
        ESP_LOGW(TAG, "No saved calibration, calibrate");
    }
    bno_write(REG_OPR_MODE, MODE_NDOF);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_LOGI(TAG, "BNO055 in NDOF mode");
    return ESP_OK;
}


static void check_serial_command(bool *calib_saved) {
    uint8_t cmd[16] = {0};
    int idx = 0;
    while (idx < (int)sizeof(cmd) - 1) {
        if (uart_ll_get_rxfifo_len(&UART0) == 0) break;
        uart_ll_read_rxfifo(&UART0, &cmd[idx], 1);
        idx++;
    }
    if (idx == 0) return;

    if (strstr((char *)cmd, "RECALIB")) {
        ESP_LOGW(TAG, "Re-calibration requested");
        calib_erase();
        *calib_saved = false;
        bno_write(REG_SYS_TRIGGER, 0x20);
        vTaskDelay(pdMS_TO_TICKS(700));
        bno_write(REG_OPR_MODE, MODE_NDOF);
        ESP_LOGI(TAG, "move to recalibrate");
    } else if (strstr((char *)cmd, "SAVECALIB")) {
        calib_save();
        *calib_saved = true;
    } else if (strstr((char *)cmd, "STATUS")) {
        calib_status_t s = get_calib_status();
        ESP_LOGI(TAG, "Calib SYS:%d GYRO:%d ACC:%d MAG:%d",
                 s.sys, s.gyro, s.acc, s.mag);
    }
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    gpio_reset_pin(GPIO_NUM_21);
    gpio_reset_pin(GPIO_NUM_22);

    gpio_set_direction(RECALIB_PIN, GPIO_MODE_INPUT);
    if (gpio_get_level(RECALIB_PIN) == 0) {
        ESP_LOGW(TAG, "BOOT -> erasing saved calibration");
        calib_erase();
    }

    i2c_master_bus_config_t bus_cfg = {
        .clk_source            = I2C_CLK_SRC_DEFAULT,
        .i2c_port              = I2C_NUM_0,
        .scl_io_num            = I2C_SCL,
        .sda_io_num            = I2C_SDA,
        .glitch_ignore_cnt     = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = BNO055_ADDR,
        .scl_speed_hz    = I2C_SPEED_HZ,
        .scl_wait_us     = 1000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &dev));
    ESP_ERROR_CHECK(bno055_init());

    ESP_LOGI(TAG, "Free stack: %d bytes", uxTaskGetStackHighWaterMark(NULL));

    bool calib_saved = false;
    int  count = 0;

    while (1) {
        euler_t e = get_euler();
        quat_t  q = quat_normalize(get_quat());

        // Heading derived from quaternion — smooth, no jumps
        // Pitch and roll still from Euler — they are stable
        float heading = quat_to_heading(q);

        printf("E:%.2f,%.2f,%.2f Q:%.4f,%.4f,%.4f,%.4f\n",
               heading, e.pitch, e.roll,
               q.w, q.x, q.y, q.z);

        if (++count % (2000 / OUTPUT_INTERVAL_MS) == 0) {
            calib_status_t s = get_calib_status();
            ESP_LOGI(TAG, "Calib SYS:%d GYRO:%d ACC:%d MAG:%d",
                     s.sys, s.gyro, s.acc, s.mag);
            if (!calib_saved && is_fully_calibrated()) {
                calib_save();
                calib_saved = true;
            }
        }

        check_serial_command(&calib_saved);
        vTaskDelay(pdMS_TO_TICKS(OUTPUT_INTERVAL_MS));
    }
}