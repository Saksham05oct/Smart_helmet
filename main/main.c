#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "lwip/inet.h"

static const char *TAG = "SMART_HELMET";

// --- Pin Definitions ---
#define PIN_MPU_SDA         GPIO_NUM_21
#define PIN_MPU_SCL         GPIO_NUM_22
// GPS wiring: GPS TX (Yellow) → GPIO16 (ESP32 RX2), GPS RX (White) → GPIO17 (ESP32 TX2)
#define PIN_GPS_RX_FROM_GPS GPIO_NUM_16  // GPIO16 ← GPS module TX (ESP32 receives here)
#define PIN_GPS_TX_TO_GPS   GPIO_NUM_17  // GPIO17 → GPS module RX (ESP32 transmits here)
#define PIN_MQ3_AO          GPIO_NUM_34  // MQ-3 analog output (ADC1_CH6, input-only pin)
#define PIN_IR_SENSOR       GPIO_NUM_26  // IR proximity sensor OUT (LOW = object detected = helmet worn)
#define PIN_BUZZER          GPIO_NUM_25
#define PIN_BUTTON          GPIO_NUM_27  // Reset button, pulled HIGH internally, pressed = LOW

#define MPU9250_ADDR        0x68
#define ACCEL_XOUT_H        0x3B
#define PWR_MGMT_1          0x6B

#define GPS_I2C_ADDR        0x42  // u-blox NEO-M9N I2C address
#define GPS_I2C_LEN_REG     0xFD  // Register holding number of bytes available (2 bytes, big-endian)
#define GPS_I2C_DATA_REG    0xFF  // Data stream register

#define UART_PORT_NUM       UART_NUM_2   // UART2: GPIO16(RX)/GPIO17(TX)

// --- MQ-3 Alcohol Sensor ---
#define MQ3_ADC_CHANNEL     ADC_CHANNEL_6  // GPIO34 = ADC1_CH6
#define MQ3_WARMUP_MS       20000          // 20-second warmup period
#define MQ3_SAMPLE_INTERVAL_MS  2000       // Read every 2 seconds
#define MQ3_SAMPLES_PER_READ    10         // Average 10 samples per reading
#define MQ3_THRESHOLD_MARGIN    30         // ADC counts above baseline = alcohol detected
#define MQ3_CONFIRM_COUNT       3          // Consecutive hits needed to confirm detection

// --- Thresholds ---
#define ACCIDENT_ACCEL_THRESH  1.2f // g (highly sensitive for prototyping)
#define ACCIDENT_BUZZER_TIMEOUT_MS  30000  // Auto-reset after 30 seconds
#define BUTTON_DEBOUNCE_MS  200  // Debounce time for push button
#define IR_DEBOUNCE_MS      500  // Debounce time for IR sensor state changes
#define WIFI_SSID "SmartHelmet_AP"
#define WIFI_PASS "12345678"

// System States
typedef struct {
    int overall_state;     // 0=Normal, 1=Warning, 2=Emergency
    int accident_state;    // 0=No Impact, 1=Waiting, 2=Confirmed
    int alcohol_detected;  // 0=Sober, 1=Alcohol Detected
    int alcohol_raw;       // Latest averaged ADC reading
    int alcohol_baseline;  // Calibrated clean-air baseline
    int helmet_on;         // 0=Not worn, 1=Helmet is being worn (IR sensor detects head)
    float lat;
    float lon;
    uint32_t accident_timestamp;  // tick count when accident was confirmed
    int accident_count;           // number of confirmed accidents
} SystemState_t;

volatile SystemState_t g_state = {0, 0, 0, 0, 0, 0, 0.0, 0.0, 0, 0};
static int gps_bytes_received = 0;  // debug counter for GPS data

// Handles
i2c_master_dev_handle_t mpu_handle;
i2c_master_dev_handle_t gps_i2c_handle = NULL;  // NULL = GPS not found on I2C
static bool gps_use_i2c = false;                 // true if GPS is on I2C instead of UART
static adc_oneshot_unit_handle_t adc_handle = NULL;
static bool mq3_warmed_up = false;
static int mq3_consecutive_hits = 0;
static i2c_master_bus_handle_t i2c_bus_handle;   // Shared bus handle

// Embedded file
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[] asm("_binary_index_html_end");

// ======================= PERIPHERALS ======================= //

static void init_nvs(){
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

static void init_buzzer() {
    gpio_reset_pin(PIN_BUZZER);  // Release DAC ownership on GPIO25 (ESP-IDF v6.0)
    gpio_set_direction(PIN_BUZZER, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_BUZZER, 0);
}

static void init_button() {
    gpio_set_direction(PIN_BUTTON, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_BUTTON, GPIO_PULLUP_ONLY);  // Internal pull-up, button press = LOW
    ESP_LOGI(TAG, "Push button configured on GPIO%d (pull-up, active LOW)", PIN_BUTTON);
}

static void init_ir_sensor() {
    // 3-pin IR sensor: VCC=3.3V, GND=GND, OUT=GPIO26
    // OUT is LOW when object detected (helmet worn), HIGH when no object
    gpio_set_direction(PIN_IR_SENSOR, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_IR_SENSOR, GPIO_PULLUP_ONLY);  // Pull-up so unconnected reads HIGH (not worn)
    int initial = gpio_get_level(PIN_IR_SENSOR);
    g_state.helmet_on = (initial == 0) ? 1 : 0;  // LOW = object detected = helmet worn
    ESP_LOGI(TAG, "IR sensor configured on GPIO%d — Helmet %s",
             PIN_IR_SENSOR, g_state.helmet_on ? "ON (detected)" : "OFF (not detected)");
}

static void init_mq3() {
    // Configure ADC1 for MQ-3 analog reading on GPIO34
    adc_oneshot_unit_init_cfg_t adc_config = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc_config, &adc_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .atten = ADC_ATTEN_DB_12,    // Full range 0–3.3V
        .bitwidth = ADC_BITWIDTH_12, // 0–4095
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, MQ3_ADC_CHANNEL, &chan_config));
    ESP_LOGI(TAG, "MQ-3 ADC configured on GPIO%d (ADC1_CH%d, 12-bit, 12dB atten)", PIN_MQ3_AO, MQ3_ADC_CHANNEL);
    ESP_LOGI(TAG, "MQ-3 warmup: waiting %d seconds for sensor to stabilize...", MQ3_WARMUP_MS / 1000);
}

// Read averaged ADC value from MQ-3 (call after warmup)
static int mq3_read_averaged() {
    int sum = 0;
    int valid = 0;
    for (int i = 0; i < MQ3_SAMPLES_PER_READ; i++) {
        int raw = 0;
        if (adc_oneshot_read(adc_handle, MQ3_ADC_CHANNEL, &raw) == ESP_OK) {
            sum += raw;
            valid++;
        }
        esp_rom_delay_us(500); // Small delay between samples
    }
    return (valid > 0) ? (sum / valid) : 0;
}

// Calibrate MQ-3 baseline in clean air (call once after warmup)
static int mq3_calibrate_baseline() {
    ESP_LOGI(TAG, "MQ-3 calibrating baseline in clean air...");
    int sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += mq3_read_averaged();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    int baseline = sum / 10;
    ESP_LOGI(TAG, "MQ-3 baseline = %d (threshold = %d)", baseline, baseline + MQ3_THRESHOLD_MARGIN);
    return baseline;
}

static void init_uart() {
    // GPS UART2: ESP32 RX (GPIO16) ← GPS TX (Yellow wire)
    //            ESP32 TX (GPIO17) → GPS RX (White wire)
    //
    // Auto-baud detection: NEO-M9N defaults to 38400, but some modules
    // use 9600 or 115200. We try each and pick the one that produces
    // valid NMEA data (lines starting with '$').

    uart_config_t uart_config = {
        .baud_rate = 9600,  // Will be overwritten during auto-detect
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT_NUM, 1024 * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT_NUM, PIN_GPS_TX_TO_GPS, PIN_GPS_RX_FROM_GPS, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // --- Auto-baud detection ---
    // Try common GPS baud rates; count '$' characters (NMEA sentence markers)
    const int baud_rates[] = {38400, 9600, 115200, 4800};
    const int num_rates = sizeof(baud_rates) / sizeof(baud_rates[0]);
    int best_baud = 9600;
    int best_score = 0;

    ESP_LOGW(TAG, "=== GPS AUTO-BAUD DETECTION ===");

    uint8_t probe[256];
    for (int b = 0; b < num_rates; b++) {
        // Reconfigure baud rate
        uart_set_baudrate(UART_PORT_NUM, baud_rates[b]);
        uart_flush_input(UART_PORT_NUM);
        vTaskDelay(pdMS_TO_TICKS(100));  // Let UART settle

        ESP_LOGI(TAG, "  Trying %d baud...", baud_rates[b]);

        int dollar_count = 0;
        int total_bytes = 0;

        // Listen for 2 seconds at this baud rate
        for (int i = 0; i < 10; i++) {
            int n = uart_read_bytes(UART_PORT_NUM, probe, sizeof(probe), 200 / portTICK_PERIOD_MS);
            if (n > 0) {
                total_bytes += n;
                for (int j = 0; j < n; j++) {
                    if (probe[j] == '$') dollar_count++;
                }
            }
        }

        ESP_LOGI(TAG, "    → %d bytes, %d NMEA '$' markers", total_bytes, dollar_count);

        if (dollar_count > best_score) {
            best_score = dollar_count;
            best_baud = baud_rates[b];
        }

        // If we found a strong match, stop early
        if (dollar_count >= 5) break;
    }

    // Lock in the best baud rate
    if (best_score > 0) {
        uart_set_baudrate(UART_PORT_NUM, best_baud);
        uart_flush_input(UART_PORT_NUM);
        ESP_LOGW(TAG, "=== GPS LOCKED: %d baud (%d NMEA markers) ===", best_baud, best_score);
    } else {
        // No valid data at any rate — default to 38400 (NEO-M9N default)
        best_baud = 38400;
        uart_set_baudrate(UART_PORT_NUM, best_baud);
        uart_flush_input(UART_PORT_NUM);
        ESP_LOGW(TAG, "=== NO GPS DATA DETECTED — defaulting to %d baud ===", best_baud);
        ESP_LOGW(TAG, "  Check wiring: GPS TX → GPIO%d, GPS RX → GPIO%d", PIN_GPS_RX_FROM_GPS, PIN_GPS_TX_TO_GPS);
    }

    ESP_LOGI(TAG, "UART%d configured: %d baud, RX=GPIO%d (←GPS TX), TX=GPIO%d (→GPS RX)",
             UART_PORT_NUM, best_baud, PIN_GPS_RX_FROM_GPS, PIN_GPS_TX_TO_GPS);
}

static bool mpu_available = false;

static void i2c_bus_recovery(void) {
    // Manual I2C bus recovery: toggle SCL 9+ times to unstick a slave holding SDA low.
    // This is the standard I2C bus recovery procedure (NXP AN10216).
    ESP_LOGW(TAG, "Performing I2C bus recovery on SDA=%d, SCL=%d...", PIN_MPU_SDA, PIN_MPU_SCL);

    gpio_reset_pin(PIN_MPU_SDA);
    gpio_reset_pin(PIN_MPU_SCL);

    // Configure SCL as output, SDA as input (open-drain with pull-up)
    gpio_set_direction(PIN_MPU_SCL, GPIO_MODE_OUTPUT_OD);
    gpio_set_pull_mode(PIN_MPU_SCL, GPIO_PULLUP_ONLY);
    gpio_set_direction(PIN_MPU_SDA, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_MPU_SDA, GPIO_PULLUP_ONLY);

    // Toggle SCL 16 times (more than the 9 minimum) to release any stuck slave
    for (int i = 0; i < 16; i++) {
        gpio_set_level(PIN_MPU_SCL, 0);
        esp_rom_delay_us(5);
        gpio_set_level(PIN_MPU_SCL, 1);
        esp_rom_delay_us(5);
    }

    // Generate a STOP condition: SDA LOW→HIGH while SCL is HIGH
    gpio_set_direction(PIN_MPU_SDA, GPIO_MODE_OUTPUT_OD);
    gpio_set_level(PIN_MPU_SDA, 0);
    esp_rom_delay_us(5);
    gpio_set_level(PIN_MPU_SCL, 1);
    esp_rom_delay_us(5);
    gpio_set_level(PIN_MPU_SDA, 1);
    esp_rom_delay_us(5);

    // Check SDA — should be HIGH (released) now
    gpio_set_direction(PIN_MPU_SDA, GPIO_MODE_INPUT);
    int sda_level = gpio_get_level(PIN_MPU_SDA);
    if (sda_level) {
        ESP_LOGI(TAG, "I2C bus recovery: SDA is HIGH — bus recovered.");
    } else {
        ESP_LOGW(TAG, "I2C bus recovery: SDA still LOW — device may be stuck. Check wiring!");
    }

    // Reset pins so I2C driver can claim them cleanly
    gpio_reset_pin(PIN_MPU_SDA);
    gpio_reset_pin(PIN_MPU_SCL);
}

static void init_i2c() {
    // Perform bus recovery BEFORE creating the I2C driver.
    i2c_bus_recovery();

    // ============================================================
    // DIAGNOSTIC: Check GPIO levels BEFORE I2C driver takes over.
    // Both SDA and SCL should read HIGH when pulled up and nothing
    // is holding them low. This tells us about wiring issues.
    // ============================================================
    gpio_set_direction(PIN_MPU_SDA, GPIO_MODE_INPUT);
    gpio_set_direction(PIN_MPU_SCL, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_MPU_SDA, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(PIN_MPU_SCL, GPIO_PULLUP_ONLY);
    vTaskDelay(pdMS_TO_TICKS(10));
    int sda_level = gpio_get_level(PIN_MPU_SDA);
    int scl_level = gpio_get_level(PIN_MPU_SCL);
    ESP_LOGW(TAG, "=== I2C WIRE DIAGNOSTIC ===");
    ESP_LOGW(TAG, "  SDA (GPIO%d) = %s", PIN_MPU_SDA, sda_level ? "HIGH ✓" : "LOW ✗ — PROBLEM!");
    ESP_LOGW(TAG, "  SCL (GPIO%d) = %s", PIN_MPU_SCL, scl_level ? "HIGH ✓" : "LOW ✗ — PROBLEM!");
    if (!sda_level || !scl_level) {
        ESP_LOGE(TAG, "  One or both I2C lines are stuck LOW!");
        ESP_LOGE(TAG, "  Possible causes:");
        ESP_LOGE(TAG, "    - Wire not connected or broken");
        ESP_LOGE(TAG, "    - SDA/SCL swapped");
        ESP_LOGE(TAG, "    - Short to GND");
        ESP_LOGE(TAG, "    - MPU module not powered (check VCC→3.3V)");
    } else {
        ESP_LOGI(TAG, "  Both lines HIGH — pull-ups working, bus looks OK electrically.");
    }
    gpio_reset_pin(PIN_MPU_SDA);
    gpio_reset_pin(PIN_MPU_SCL);

    // ============================================================
    // Create I2C bus
    // ============================================================
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_MPU_SDA,
        .scl_io_num = PIN_MPU_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t bus_err = i2c_new_master_bus(&bus_config, &i2c_bus_handle);
    if (bus_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C bus: %s", esp_err_to_name(bus_err));
        return;
    }
    ESP_LOGI(TAG, "I2C bus created on SDA=%d, SCL=%d", PIN_MPU_SDA, PIN_MPU_SCL);

    // Give MPU time to boot after power-on (datasheet says 100ms max)
    vTaskDelay(pdMS_TO_TICKS(200));

    // ============================================================
    // FULL I2C BUS SCAN: 0x01 to 0x7F
    // This will find the MPU even if AD0 is floating or wrong address.
    // ============================================================
    ESP_LOGW(TAG, "=== FULL I2C BUS SCAN (0x01–0x7F) ===");
    bool found_any = false;
    uint8_t found_addr = 0;
    for (uint8_t addr = 0x01; addr < 0x78; addr++) {
        esp_err_t err = i2c_master_probe(i2c_bus_handle, addr, 100);
        if (err == ESP_OK) {
            const char *name = "Unknown";
            if (addr == 0x68) name = "MPU9250 (AD0=LOW)";
            else if (addr == 0x69) name = "MPU9250 (AD0=HIGH)";
            else if (addr == 0x42) name = "GPS NEO-M9N";
            else if (addr == 0x1E) name = "HMC5883L";
            else if (addr == 0x77) name = "BMP280/BME280";
            else if (addr == 0x76) name = "BMP280/BME280 (alt)";
            ESP_LOGI(TAG, "  --> FOUND device at 0x%02X (%s)", addr, name);
            found_any = true;
            if (addr == 0x68 || addr == 0x69) found_addr = addr;
        }
    }
    if (!found_any) {
        ESP_LOGE(TAG, "  NO DEVICES FOUND ON ENTIRE I2C BUS!");
        ESP_LOGE(TAG, "  ╔══════════════════════════════════════════════╗");
        ESP_LOGE(TAG, "  ║  HARDWARE WIRING CHECK REQUIRED             ║");
        ESP_LOGE(TAG, "  ╠══════════════════════════════════════════════╣");
        ESP_LOGE(TAG, "  ║  1. VCC → 3.3V (NOT 5V!)                    ║");
        ESP_LOGE(TAG, "  ║  2. GND → GND                               ║");
        ESP_LOGE(TAG, "  ║  3. SDA → GPIO21                            ║");
        ESP_LOGE(TAG, "  ║  4. SCL → GPIO22                            ║");
        ESP_LOGE(TAG, "  ║  5. Add 4.7kΩ pull-ups SDA,SCL → 3.3V      ║");
        ESP_LOGE(TAG, "  ║  6. Try swapping SDA ↔ SCL wires            ║");
        ESP_LOGE(TAG, "  ║  7. Verify MPU LED is on (if board has one) ║");
        ESP_LOGE(TAG, "  ╚══════════════════════════════════════════════╝");
    }
    ESP_LOGW(TAG, "=== I2C SCAN COMPLETE ===");

    // ============================================================
    // Add MPU9250 device — use found address or default 0x68
    // ============================================================
    uint8_t mpu_addr = found_addr ? found_addr : MPU9250_ADDR;
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = mpu_addr,
        .scl_speed_hz = 100000,
    };
    esp_err_t dev_err = i2c_master_bus_add_device(i2c_bus_handle, &dev_config, &mpu_handle);
    if (dev_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add MPU device: %s", esp_err_to_name(dev_err));
        return;
    }

    // ============================================================
    // Try to wake up MPU with multiple retries
    // Some MPU clones need a reset cycle before they respond
    // ============================================================
    for (int attempt = 0; attempt < 5; attempt++) {
        // First: write 0x80 to PWR_MGMT_1 = device reset
        uint8_t reset_buf[2] = {PWR_MGMT_1, 0x80};
        i2c_master_transmit(mpu_handle, reset_buf, 2, 200);
        vTaskDelay(pdMS_TO_TICKS(100));  // Wait for reset to complete

        // Then: write 0x00 to PWR_MGMT_1 = wake up (clear sleep bit)
        uint8_t wake_buf[2] = {PWR_MGMT_1, 0x00};
        esp_err_t err = i2c_master_transmit(mpu_handle, wake_buf, 2, 200);
        if (err == ESP_OK) {
            // Verify: read WHO_AM_I register (0x75)
            // MPU9250 = 0x71, MPU6500 = 0x70, MPU6050 = 0x68
            uint8_t who_reg = 0x75;
            uint8_t who_val = 0;
            esp_err_t who_err = i2c_master_transmit_receive(mpu_handle, &who_reg, 1, &who_val, 1, 200);
            if (who_err == ESP_OK) {
                ESP_LOGI(TAG, "MPU WHO_AM_I = 0x%02X (attempt %d)", who_val, attempt + 1);
                if (who_val == 0x71) ESP_LOGI(TAG, "  → Confirmed: MPU-9250");
                else if (who_val == 0x70) ESP_LOGI(TAG, "  → Confirmed: MPU-6500");
                else if (who_val == 0x68) ESP_LOGI(TAG, "  → Confirmed: MPU-6050");
                else if (who_val == 0x73) ESP_LOGI(TAG, "  → Confirmed: MPU-9255");
                else ESP_LOGW(TAG, "  → Unknown chip ID 0x%02X", who_val);
            }
            ESP_LOGI(TAG, "MPU initialized successfully at 0x%02X!", mpu_addr);
            mpu_available = true;
            break;
        }
        ESP_LOGW(TAG, "MPU wake attempt %d/5 failed (err: %s), retrying...",
                 attempt + 1, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    if (!mpu_available) {
        ESP_LOGE(TAG, "MPU9250 not responding after 5 attempts. Continuing without IMU.");
    }

    // --- Add GPS I2C device (u-blox at 0x42) ---
    esp_err_t gps_probe = i2c_master_probe(i2c_bus_handle, GPS_I2C_ADDR, 100);
    if (gps_probe == ESP_OK) {
        ESP_LOGW(TAG, "*** GPS FOUND ON I2C at 0x%02x! ***", GPS_I2C_ADDR);
        i2c_device_config_t gps_dev_config = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = GPS_I2C_ADDR,
            .scl_speed_hz = 100000,
        };
        esp_err_t gps_err = i2c_master_bus_add_device(i2c_bus_handle, &gps_dev_config, &gps_i2c_handle);
        if (gps_err == ESP_OK) {
            gps_use_i2c = true;
            ESP_LOGI(TAG, "GPS I2C device registered. Will read GPS via I2C instead of UART.");
        } else {
            ESP_LOGE(TAG, "Failed to add GPS I2C device: %s", esp_err_to_name(gps_err));
        }
    } else {
        ESP_LOGI(TAG, "GPS not found on I2C (0x42). Will use UART.");
    }
}

// ======================= WEB SERVER ======================= //

static esp_err_t index_html_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html");
    const size_t len = index_html_end - index_html_start;
    return httpd_resp_send(req, (const char *)index_html_start, len);
}

static esp_err_t api_status_handler(httpd_req_t *req) {
    char json_resp[384];
    snprintf(json_resp, sizeof(json_resp), 
             "{\"overall_state\":%d,\"accident_state\":%d,\"alcohol_detected\":%d,\"alcohol_raw\":%d,\"alcohol_baseline\":%d,\"helmet_on\":%d,\"lat\":%f,\"lon\":%f}",
             g_state.overall_state, 
             g_state.accident_state,
             g_state.alcohol_detected,
             g_state.alcohol_raw,
             g_state.alcohol_baseline,
             g_state.helmet_on,
             g_state.lat,
             g_state.lon);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json_resp, strlen(json_resp));
}

// Reset endpoint — clears accident state so system can detect again
static esp_err_t api_reset_handler(httpd_req_t *req) {
    g_state.accident_state = 0;
    g_state.overall_state = 0;
    g_state.accident_timestamp = 0;
    g_state.accident_count = 0;
    gpio_set_level(PIN_BUZZER, 0);
    ESP_LOGI(TAG, "Accident state and count RESET via web API.");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, "{\"status\":\"reset\"}", HTTPD_RESP_USE_STRLEN);
}

void start_webserver() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t uri_get = { .uri = "/", .method = HTTP_GET, .handler = index_html_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &uri_get);

        httpd_uri_t uri_api = { .uri = "/api/status", .method = HTTP_GET, .handler = api_status_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &uri_api);

        httpd_uri_t uri_reset = { .uri = "/api/reset", .method = HTTP_GET, .handler = api_reset_handler, .user_ctx = NULL };
        httpd_register_uri_handler(server, &uri_reset);
    }
}

static void wifi_init_softap() {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = strlen(WIFI_SSID),
            .password = WIFI_PASS,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "WiFi AP Started: %s", WIFI_SSID);
}

// ======================= LOGIC ======================= //

// VERY basic NMEA parser for GPRMC
void parse_nmea(char *line) {
    if (strncmp(line, "$GNRMC", 6) == 0 || strncmp(line, "$GPRMC", 6) == 0 || strncmp(line, "$GLRMC", 6) == 0) {
        char *token;
        int field = 0;
        char *rest = line;
        char lat_str[15] = {0}, lon_str[15] = {0};
        char lat_dir = 0, lon_dir = 0;
        
        while ((token = strtok_r(rest, ",", &rest))) {
            if (field == 3) strcpy(lat_str, token);
            else if (field == 4) lat_dir = token[0];
            else if (field == 5) strcpy(lon_str, token);
            else if (field == 6) lon_dir = token[0];
            field++;
        }
        
        if (strlen(lat_str) > 0 && strlen(lon_str) > 0) {
            float lat_dm = atof(lat_str);
            float lon_dm = atof(lon_str);
            g_state.lat = (int)(lat_dm/100) + fmod(lat_dm, 100.0)/60.0;
            if (lat_dir == 'S') g_state.lat = -g_state.lat;
            g_state.lon = (int)(lon_dm/100) + fmod(lon_dm, 100.0)/60.0;
            if (lon_dir == 'W') g_state.lon = -g_state.lon;
        }
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting Smart Helmet System...");

    init_nvs();
    init_i2c();      // I2C FIRST — must claim GPIO 21/22 before anything else
    init_uart();
    init_buzzer();
    init_button();   // Reset button on GPIO27
    init_ir_sensor(); // IR proximity sensor on GPIO26
    init_mq3();      // MQ-3 alcohol sensor on GPIO34

    // Startup beep — verify buzzer hardware works
    ESP_LOGI(TAG, "Buzzer test beep...");
    gpio_set_level(PIN_BUZZER, 1);
    vTaskDelay(pdMS_TO_TICKS(200));
    gpio_set_level(PIN_BUZZER, 0);
    
    wifi_init_softap();
    start_webserver();

    ESP_LOGI(TAG, "System Initialized Successfully. Entering Super-Loop...");

    uint8_t mpu_reg[1] = {ACCEL_XOUT_H};
    uint8_t mpu_data[6];
    uint8_t uart_data[256];
    char line[256];
    int line_len = 0;
    uint32_t loop_count = 0;
    uint32_t last_button_tick = 0;  // For debouncing
    uint32_t last_ir_change_tick = 0;  // For IR sensor debounce
    int ir_last_raw = gpio_get_level(PIN_IR_SENSOR);
    uint32_t mq3_warmup_start = xTaskGetTickCount();
    uint32_t last_mq3_tick = 0;    // For periodic MQ-3 sampling

    int nmea_line_count = 0;       // Total NMEA lines parsed
    int last_raw_dump_tick = 0;    // For periodic raw dumps when no NMEA

    while (1) {
        // 1. Process GPS — via I2C or UART depending on what was detected
        int len = 0;

        if (gps_use_i2c && gps_i2c_handle != NULL) {
            // --- I2C GPS Reading ---
            // u-blox I2C protocol:
            //   1. Read 2 bytes from register 0xFD = number of bytes available (big-endian)
            //   2. Read that many bytes from register 0xFF = NMEA/UBX data stream
            uint8_t len_reg = GPS_I2C_LEN_REG;
            uint8_t len_buf[2] = {0};
            esp_err_t r = i2c_master_transmit_receive(gps_i2c_handle, &len_reg, 1, len_buf, 2, 100);
            if (r == ESP_OK) {
                uint16_t avail = (len_buf[0] << 8) | len_buf[1];
                if (avail > 0 && avail < 0xFFFF) {  // 0xFFFF = no data available
                    if (avail > sizeof(uart_data)) avail = sizeof(uart_data);
                    uint8_t data_reg = GPS_I2C_DATA_REG;
                    r = i2c_master_transmit_receive(gps_i2c_handle, &data_reg, 1, uart_data, avail, 200);
                    if (r == ESP_OK) {
                        len = avail;
                        gps_bytes_received += len;
                        if (gps_bytes_received == len) {
                            ESP_LOGW(TAG, "[GPS-I2C] *** First data! %d bytes ***", len);
                            char hex[128] = {0};
                            int dump_len = (len < 32) ? len : 32;
                            for (int j = 0; j < dump_len; j++) sprintf(hex + j*3, "%02X ", uart_data[j]);
                            ESP_LOGI(TAG, "[GPS-I2C] Hex: %s", hex);
                        }
                    }
                }
            }
        } else {
            // --- UART GPS Reading (original) ---
            len = uart_read_bytes(UART_PORT_NUM, uart_data, sizeof(uart_data), 10 / portTICK_PERIOD_MS);
            if (len > 0) {
                gps_bytes_received += len;
                if (gps_bytes_received == len) {
                    ESP_LOGW(TAG, "[GPS-UART] *** First data! %d bytes ***", len);
                }
            }
        }

        // Parse NMEA lines from whichever source provided data
        for(int i=0; i<len; i++) {
            if (uart_data[i] == '\n') {
                line[line_len] = 0;
                nmea_line_count++;
                if (nmea_line_count <= 20) {
                    ESP_LOGI(TAG, "[GPS NMEA #%d] %s", nmea_line_count, line);
                }
                if (strstr(line, "RMC")) {
                    ESP_LOGW(TAG, "[GPS RMC] %s", line);
                }
                parse_nmea(line);
                line_len = 0;
            } else if (uart_data[i] != '\r' && line_len < sizeof(line) - 1) {
                line[line_len++] = uart_data[i];
            }
        }

        // 2. Process IMU
        esp_err_t ret = ESP_FAIL;

        // Hot-plug retry: if MPU not found, try every ~5 seconds
        if (!mpu_available && (loop_count % 50 == 0)) {
            uint8_t wake_buf[2] = {PWR_MGMT_1, 0x00};
            if (i2c_master_transmit(mpu_handle, wake_buf, 2, 100) == ESP_OK) {
                mpu_available = true;
                ESP_LOGI(TAG, "MPU9250 connected! Starting IMU reads.");
            }
        }

        if (mpu_available) {
            ret = i2c_master_transmit_receive(mpu_handle, mpu_reg, 1, mpu_data, 6, 50);
            if (ret == ESP_OK) {
                int16_t ax = (mpu_data[0] << 8) | mpu_data[1];
                int16_t ay = (mpu_data[2] << 8) | mpu_data[3];
                int16_t az = (mpu_data[4] << 8) | mpu_data[5];

                // Convert to g (assuming +-2g config)
                float fx = ax / 16384.0f;
                float fy = ay / 16384.0f;
                float fz = az / 16384.0f;
                float total_accel = sqrt(fx*fx + fy*fy + fz*fz);

                if (g_state.accident_state == 0) {
                    if (total_accel > ACCIDENT_ACCEL_THRESH || total_accel < 0.2f) {
                        ESP_LOGW(TAG, "Impact sequence initiated! (accel=%.2fg)", total_accel);
                        g_state.accident_state = 1;
                        g_state.overall_state = 1;

                        // Wait 5 seconds for things to settle
                        vTaskDelay(pdMS_TO_TICKS(5000));
                        
                        // Take multiple post-impact samples to check if rider is stationary
                        // A stationary (unconscious) person will show ~1g with low variance
                        // A conscious person moving around will show varying acceleration
                        #define CONFIRM_SAMPLES 5
                        float sample_accel[CONFIRM_SAMPLES];
                        bool read_ok = true;
                        
                        for (int s = 0; s < CONFIRM_SAMPLES; s++) {
                            esp_err_t r = i2c_master_transmit_receive(mpu_handle, mpu_reg, 1, mpu_data, 6, 100);
                            if (r == ESP_OK) {
                                int16_t sx = (mpu_data[0] << 8) | mpu_data[1];
                                int16_t sy = (mpu_data[2] << 8) | mpu_data[3];
                                int16_t sz = (mpu_data[4] << 8) | mpu_data[5];
                                sample_accel[s] = sqrt((sx/16384.0f)*(sx/16384.0f) + 
                                                       (sy/16384.0f)*(sy/16384.0f) + 
                                                       (sz/16384.0f)*(sz/16384.0f));
                            } else {
                                read_ok = false;
                                break;
                            }
                            vTaskDelay(pdMS_TO_TICKS(200)); // 200ms between samples
                        }
                        
                        if (read_ok) {
                            // Compute mean and variance of post-impact samples
                            float mean = 0;
                            for (int s = 0; s < CONFIRM_SAMPLES; s++) mean += sample_accel[s];
                            mean /= CONFIRM_SAMPLES;
                            
                            float variance = 0;
                            for (int s = 0; s < CONFIRM_SAMPLES; s++) {
                                float d = sample_accel[s] - mean;
                                variance += d * d;
                            }
                            variance /= CONFIRM_SAMPLES;
                            
                            ESP_LOGI(TAG, "Post-impact check: mean=%.2fg, variance=%.4f", mean, variance);
                            
                            // Stationary person: accel near 1g (0.5-1.8g) and very low variance (<0.05)
                            // This means they're not moving = likely unconscious/incapacitated
                            // ALSO: Check if the post-impact mean is too similar to the impact spike.
                            // If they are almost the same, it wasn't a sharp spike (impact) but a continuous tilt/movement.
                            bool continuous_movement = (fabs(mean - total_accel) < 0.2f);
                            
                            if (mean > 0.5f && mean < 1.8f && variance < 0.05f && !continuous_movement) {
                                ESP_LOGE(TAG, "ACCIDENT CONFIRMED! Rider is stationary after impact.");
                                g_state.accident_state = 2;
                                g_state.overall_state = 2;
                                g_state.accident_timestamp = xTaskGetTickCount();
                                g_state.accident_count++;
                            } else {
                                if (continuous_movement) {
                                    ESP_LOGI(TAG, "False alarm — movement is continuous, no sharp impact (mean=%.2fg, impact=%.2fg).", mean, total_accel);
                                } else {
                                    ESP_LOGI(TAG, "False alarm — rider is moving (mean=%.2fg, var=%.4f).", mean, variance);
                                }
                                g_state.accident_state = 0;
                                g_state.overall_state = 0;
                            }
                        } else {
                            ESP_LOGW(TAG, "IMU read failed during confirmation, resetting.");
                            g_state.accident_state = 0;
                            g_state.overall_state = 0;
                        }
                    }
                }
            }
        }

        // 3. MQ-3 Alcohol Sensor (non-blocking periodic sampling)
        {
            uint32_t now_tick = xTaskGetTickCount();
            uint32_t elapsed_since_boot = (now_tick - mq3_warmup_start) * portTICK_PERIOD_MS;

            if (!mq3_warmed_up && elapsed_since_boot >= MQ3_WARMUP_MS) {
                // Warmup complete — calibrate baseline
                mq3_warmed_up = true;
                g_state.alcohol_baseline = mq3_calibrate_baseline();
                last_mq3_tick = now_tick;
                ESP_LOGI(TAG, "MQ-3 ready! Baseline=%d, Detection threshold=%d",
                         g_state.alcohol_baseline, g_state.alcohol_baseline + MQ3_THRESHOLD_MARGIN);
            }

            if (mq3_warmed_up && (now_tick - last_mq3_tick) * portTICK_PERIOD_MS >= MQ3_SAMPLE_INTERVAL_MS) {
                last_mq3_tick = now_tick;
                int reading = mq3_read_averaged();
                g_state.alcohol_raw = reading;

                int threshold = g_state.alcohol_baseline + MQ3_THRESHOLD_MARGIN;
                if (reading > threshold) {
                    mq3_consecutive_hits++;
                    if (mq3_consecutive_hits >= MQ3_CONFIRM_COUNT && !g_state.alcohol_detected) {
                        g_state.alcohol_detected = 1;
                        if (g_state.overall_state < 1) g_state.overall_state = 1; // Warning
                        ESP_LOGW(TAG, "⚠ ALCOHOL DETECTED! ADC=%d (baseline=%d, threshold=%d, hits=%d)",
                                 reading, g_state.alcohol_baseline, threshold, mq3_consecutive_hits);
                    }
                } else {
                    if (mq3_consecutive_hits > 0) {
                        mq3_consecutive_hits--;
                    }
                    if (mq3_consecutive_hits == 0 && g_state.alcohol_detected) {
                        g_state.alcohol_detected = 0;
                        ESP_LOGI(TAG, "Alcohol level returned to normal. ADC=%d", reading);
                    }
                }
            }
        }

        // 4. IR Sensor — Helmet Wear Detection (debounced)
        {
            int ir_raw = gpio_get_level(PIN_IR_SENSOR);
            if (ir_raw != ir_last_raw) {
                uint32_t now_ir = xTaskGetTickCount();
                if ((now_ir - last_ir_change_tick) * portTICK_PERIOD_MS > IR_DEBOUNCE_MS) {
                    last_ir_change_tick = now_ir;
                    ir_last_raw = ir_raw;
                    int new_state = (ir_raw == 0) ? 1 : 0;  // LOW = object = helmet worn
                    if (new_state != g_state.helmet_on) {
                        g_state.helmet_on = new_state;
                        if (g_state.helmet_on) {
                            ESP_LOGI(TAG, "🪖 Helmet ON — rider detected by IR sensor.");
                        } else {
                            ESP_LOGW(TAG, "⚠ Helmet OFF — no object detected by IR sensor.");
                        }
                    }
                }
            }
        }

        // 5. Check Reset Button (debounced)
        if (gpio_get_level(PIN_BUTTON) == 0) {  // Button pressed (active LOW)
            uint32_t now = xTaskGetTickCount();
            if ((now - last_button_tick) * portTICK_PERIOD_MS > BUTTON_DEBOUNCE_MS) {
                last_button_tick = now;
                if (g_state.accident_state != 0 || g_state.accident_count > 0) {
                    ESP_LOGW(TAG, "RESET BUTTON pressed! Clearing accident state and count.");
                    g_state.accident_state = 0;
                    g_state.overall_state = 0;
                    g_state.accident_timestamp = 0;
                    g_state.accident_count = 0;
                    gpio_set_level(PIN_BUZZER, 0);
                }
            }
        }

        // 6. Drive Buzzer + Auto-reset after timeout
        if (g_state.accident_state == 2) {
            gpio_set_level(PIN_BUZZER, 1);
            
            // Auto-reset after 30 seconds so system can detect new accidents
            uint32_t elapsed = (xTaskGetTickCount() - g_state.accident_timestamp) * portTICK_PERIOD_MS;
            if (elapsed > ACCIDENT_BUZZER_TIMEOUT_MS) {
                ESP_LOGW(TAG, "Accident auto-reset after %d seconds. System ready for new detection.",
                         ACCIDENT_BUZZER_TIMEOUT_MS / 1000);
                g_state.accident_state = 0;
                g_state.overall_state = 0;
                g_state.accident_timestamp = 0;
                gpio_set_level(PIN_BUZZER, 0);
            }
        } else {
            gpio_set_level(PIN_BUZZER, 0);
        }

        // 7. Heartbeat Monitor
        if (loop_count++ % 50 == 0) { // Every ~5 seconds
            ESP_LOGI(TAG, "[HEARTBEAT] Helmet: %s | MPU: %s | Accident: %d | Alcohol: %s (raw=%d, base=%d) | GPS: %.5f, %.5f | bytes: %d | NMEA: %d",
                     g_state.helmet_on ? "ON 🪖" : "OFF",
                     mpu_available ? "OK" : "NOT FOUND",
                     g_state.accident_count,
                     g_state.alcohol_detected ? "YES ⚠" : "NO",
                     g_state.alcohol_raw, g_state.alcohol_baseline,
                     g_state.lat, g_state.lon,
                     gps_bytes_received, nmea_line_count);
        }

        vTaskDelay(pdMS_TO_TICKS(100)); // 10Hz unified loop
    }
}
