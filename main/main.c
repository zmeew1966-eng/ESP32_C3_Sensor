#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "driver/gpio.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_system.h"
#include "esp_sleep.h"
#include "sensor_protocol.h"

#define TAG           "SENSOR"
#define PIN_SDA       GPIO_NUM_4
#define PIN_SCL       GPIO_NUM_5
#define BAT_ADC_CH    ADC_CHANNEL_3
#define BMP_ADDR      0x77
#define AHT_ADDR      0x38
#define PA_PER_MMHG   133.322368f
#define DIVIDER_RATIO 2.0f
#define ADC_CALIBRATION 0.989f
#define STATUS_LED_GPIO 8

typedef struct {
    uint8_t station_mac[6];
    uint8_t sensor_id;
    uint16_t interval_s;
    uint8_t channel;
    bool is_configured;
} sensor_config_t;

static sensor_config_t g_cfg = {0};
static volatile bool g_join_ack_received = false;
static uint32_t g_boot_cnt = 0;
static uint8_t my_mac[6];

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t bmp_dev, aht_dev;
static adc_oneshot_unit_handle_t adc1_handle;

typedef struct { uint16_t T1; int16_t T2, T3; uint16_t P1; int16_t P2, P3, P4, P5, P6, P7, P8, P9; } bmp_cal_t;
static bmp_cal_t cal;
static int32_t t_fine = 0;

static esp_err_t bmp_rd(uint8_t reg, uint8_t *buf, size_t len) { return i2c_master_transmit_receive(bmp_dev, &reg, 1, buf, len, 100); }
static esp_err_t bmp_wr(uint8_t reg, uint8_t val) { uint8_t b[2] = {reg, val}; return i2c_master_transmit(bmp_dev, b, 2, 100); }

static void led_init(void) {
    gpio_config_t c = {0};
    c.pin_bit_mask = (1ULL << STATUS_LED_GPIO);
    c.mode = GPIO_MODE_OUTPUT;
    gpio_config(&c);
    gpio_set_level(STATUS_LED_GPIO, 1);
}

static void led_blink(int times, int ms) {
    for (int i = 0; i < times; i++) {
        gpio_set_level(STATUS_LED_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(ms));
        gpio_set_level(STATUS_LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

static void btn_monitor_task(void *arg) {
    (void)arg;
    while (1) {
        if (gpio_get_level(GPIO_NUM_9) == 0) {
            int ms = 0;
            while (gpio_get_level(GPIO_NUM_9) == 0 && ms < 3000) {
                vTaskDelay(pdMS_TO_TICKS(100)); ms += 100;
            }
            if (ms >= 3000) {
                ESP_LOGW(TAG, "BOOT held 3s at runtime -> factory reset");
                led_blink(5, 100);
                nvs_flash_erase();
                esp_restart();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static bool bmp_init(void) {
    vTaskDelay(pdMS_TO_TICKS(100));
    uint8_t id = 0;
    if (bmp_rd(0xD0, &id, 1) != ESP_OK || id != 0x58) return false;
    uint8_t r[24];
    if (bmp_rd(0x88, r, 24) != ESP_OK) return false;
    cal.T1 = (r[1]<<8)|r[0]; cal.T2 = (int16_t)((r[3]<<8)|r[2]); cal.T3 = (int16_t)((r[5]<<8)|r[4]);
    cal.P1 = (r[7]<<8)|r[6]; cal.P2 = (int16_t)((r[9]<<8)|r[8]); cal.P3 = (int16_t)((r[11]<<8)|r[10]);
    cal.P4 = (int16_t)((r[13]<<8)|r[12]); cal.P5 = (int16_t)((r[15]<<8)|r[14]);
    cal.P6 = (int16_t)((r[17]<<8)|r[16]); cal.P7 = (int16_t)((r[19]<<8)|r[18]);
    cal.P8 = (int16_t)((r[21]<<8)|r[20]); cal.P9 = (int16_t)((r[23]<<8)|r[22]);
    bmp_wr(0xE0, 0xB6);
    return true;
}

static int32_t bmp_temp_x100(int32_t adc_T) {
    int32_t v1 = ((((adc_T>>3) - ((int32_t)cal.T1<<1))) * ((int32_t)cal.T2)) >> 11;
    int32_t v2 = (((((adc_T>>4) - ((int32_t)cal.T1)) * ((adc_T>>4) - ((int32_t)cal.T1))) >> 12) * ((int32_t)cal.T3)) >> 14;
    t_fine = v1 + v2;
    return (t_fine * 5 + 128) / 256;
}

static uint32_t bmp_press_q248(int32_t adc_P) {
    int64_t v1 = ((int64_t)t_fine) - 128000;
    int64_t v2 = v1 * v1 * (int64_t)cal.P6;
    v2 = v2 + ((v1 * (int64_t)cal.P5) << 17);
    v2 = v2 + (((int64_t)cal.P4) << 35);
    v1 = ((v1 * v1 * (int64_t)cal.P3) >> 8) + ((v1 * (int64_t)cal.P2) << 12);
    v1 = (((((int64_t)1) << 47) + v1) * (int64_t)cal.P1) >> 33;
    if (v1 == 0) return 0;
    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - v2) * 3125) / v1;
    v1 = (((int64_t)cal.P9) * (p >> 13) * (p >> 13)) >> 25;
    v2 = (((int64_t)cal.P8) * p) >> 19;
    p = ((p + v1 + v2) >> 8) + (((int64_t)cal.P7) << 4);
    return (uint32_t)p;
}

static esp_err_t aht_wr(const uint8_t *cmd, size_t n) { return i2c_master_transmit(aht_dev, cmd, n, 100); }
static esp_err_t aht_rd(uint8_t *buf, size_t n) { return i2c_master_receive(aht_dev, buf, n, 100); }

static bool aht_init(void) {
    vTaskDelay(pdMS_TO_TICKS(20));
    uint8_t cmd[3] = {0xBE, 0x08, 0x00};
    if (aht_wr(cmd, 3) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(80));
    return true;
}

static bool aht_read(float *t, float *h) {
    /* PATCH_AHT_FIX: read 6 bytes, re-init if busy */
    uint8_t cmd[3] = {0xAC, 0x33, 0x00};
    esp_err_t ret = aht_wr(cmd, 3);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "AHT trigger failed: %s, re-init", esp_err_to_name(ret));
        uint8_t init_cmd[3] = {0xBE, 0x08, 0x00};
        aht_wr(init_cmd, 3);
        vTaskDelay(pdMS_TO_TICKS(20));
        ret = aht_wr(cmd, 3);
        if (ret != ESP_OK) return false;
    }
    vTaskDelay(pdMS_TO_TICKS(80));
    uint8_t d[6];
    ret = aht_rd(d, 6);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "AHT read failed: %s", esp_err_to_name(ret));
        return false;
    }
    if (d[0] & 0x80) {
        ESP_LOGW(TAG, "AHT busy, status=0x%02X", d[0]);
        return false;
    }
    uint32_t rawH = ((uint32_t)d[1] << 12) | ((uint32_t)d[2] << 4) | (d[3] >> 4);
    uint32_t rawT = (((uint32_t)d[3] & 0x0F) << 16) | ((uint32_t)d[4] << 8) | d[5];
    *h = (rawH / 1048576.0f) * 100.0f;
    *t = (rawT / 1048576.0f) * 200.0f - 50.0f;
    return true;
}

static float read_battery_voltage(void) {
    int raw = 0;
    if (adc_oneshot_read(adc1_handle, BAT_ADC_CH, &raw) != ESP_OK) return 0.0f;
    float v = ((float)raw / 4095.0f) * 3.1f * DIVIDER_RATIO * ADC_CALIBRATION;
    return v;
}

static void espnow_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (info && info->src_addr) {
        ESP_LOGI(TAG, "RX pkt: len=%d type=0x%02X from %02X:%02X:%02X:%02X:%02X:%02X rssi=%d",
                 len, data?data[1]:0, info->src_addr[0], info->src_addr[1], info->src_addr[2],
                 info->src_addr[3], info->src_addr[4], info->src_addr[5],
                 info->rx_ctrl?info->rx_ctrl->rssi:0);
    } else {
        ESP_LOGI(TAG, "RX pkt: len=%d (no src)", len);
    }
    if (!data || len == 0) return;
    uint8_t type = data[1];
    if (type == SENSOR_MSG_JOIN_ACK && len == (int)sizeof(sensor_join_ack_t)) {
        const sensor_join_ack_t *a = (const sensor_join_ack_t*)data;
        g_cfg.sensor_id = a->sensor_id;
        g_cfg.interval_s = a->interval_s;
        g_cfg.channel = a->wifi_channel;
        memcpy(g_cfg.station_mac, a->station_mac, 6);
        g_cfg.is_configured = true;
        g_join_ack_received = true;
        ESP_LOGI(TAG, "JOIN_ACK received! ID=%d, Ch=%d, Int=%ds", a->sensor_id, a->wifi_channel, a->interval_s);
    } else if (type == SENSOR_MSG_SET_INTERVAL && len == (int)sizeof(sensor_set_interval_t)) {
        const sensor_set_interval_t *si = (const sensor_set_interval_t*)data;
        if (memcmp(si->target_mac, my_mac, 6) == 0 && si->interval_s >= 10) {
            ESP_LOGW(TAG, "SET_INTERVAL -> %u s", (unsigned)si->interval_s);
            g_cfg.interval_s = si->interval_s;
            nvs_handle_t hh;
            if (nvs_open("sensor_cfg", NVS_READWRITE, &hh) == ESP_OK) {
                nvs_set_blob(hh, "config", &g_cfg, sizeof(g_cfg));
                nvs_commit(hh); nvs_close(hh);
            }
            led_blink(2, 60);
        }
    } else if (type == SENSOR_MSG_RESET && len == (int)sizeof(sensor_reset_t)) {
        const sensor_reset_t *r = (const sensor_reset_t*)data;
        if (memcmp(r->target_mac, my_mac, 6) == 0) {
            ESP_LOGW(TAG, "RESET cmd from station -> factory reset");
            led_blink(5, 100);
            nvs_flash_erase();
            esp_restart();
        }
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting Sensor Node...");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    led_init();
    gpio_config_t io9 = {0};
    io9.pin_bit_mask = (1ULL << 9);
    io9.mode = GPIO_MODE_INPUT;
    io9.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&io9);
    xTaskCreate(btn_monitor_task, "btn_mon", 2048, NULL, 2, NULL);

    int held_ms = 0;
    bool held = true;
    while (held_ms < 3000) {
        if (gpio_get_level(GPIO_NUM_9) != 0) { held = false; break; }
        vTaskDelay(pdMS_TO_TICKS(100));
        held_ms += 100;
    }
    if (held) {
        ESP_LOGW(TAG, "BOOT held 3s -> factory reset");
        led_blink(5, 100);
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
        ESP_LOGI(TAG, "NVS erased. Entering fresh pairing mode.");
    } else {
        ESP_LOGI(TAG, "Normal boot (battery change or power-on). NVS preserved.");
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_read_mac(my_mac, ESP_MAC_WIFI_STA));
    ESP_LOGI(TAG, "My MAC: %02X:%02X:%02X:%02X:%02X:%02X", my_mac[0], my_mac[1], my_mac[2], my_mac[3], my_mac[4], my_mac[5]);

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));

    i2c_master_bus_config_t bcfg = { .clk_source = I2C_CLK_SRC_DEFAULT, .i2c_port = I2C_NUM_0,
        .scl_io_num = PIN_SCL, .sda_io_num = PIN_SDA, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bcfg, &i2c_bus));
    i2c_device_config_t bdev = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = BMP_ADDR, .scl_speed_hz = 100000 };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &bdev, &bmp_dev));
    i2c_device_config_t adev = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = AHT_ADDR, .scl_speed_hz = 100000 };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &adev, &aht_dev));

    adc_oneshot_unit_init_cfg_t adc_init = {.unit_id = ADC_UNIT_1};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&adc_init, &adc1_handle));
    adc_oneshot_chan_cfg_t adc_cfg = { .bitwidth = ADC_BITWIDTH_DEFAULT, .atten = ADC_ATTEN_DB_12 };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, BAT_ADC_CH, &adc_cfg));

    /* PATCH_I2C_SCAN: scan I2C bus using i2c_master_probe */
    ESP_LOGI(TAG, "Scanning I2C bus...");
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(i2c_bus, addr, 50) == ESP_OK) {
            ESP_LOGI(TAG, "  Found device at 0x%02X", addr);
        }
    }
    bool bmp_ok = bmp_init();
    aht_init();
    vTaskDelay(pdMS_TO_TICKS(100));

    nvs_handle_t h;
    if (nvs_open("sensor_cfg", NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(g_cfg);
        if (nvs_get_blob(h, "config", &g_cfg, &sz) == ESP_OK && g_cfg.is_configured) {
            ESP_LOGI(TAG, "Config loaded from NVS: ID=%d Int=%ds", g_cfg.sensor_id, g_cfg.interval_s);
        } else { g_cfg.is_configured = false; }
        nvs_close(h);
    }

    esp_now_peer_info_t bpeer = {0};
    memset(bpeer.peer_addr, 0xFF, 6);
    bpeer.channel = 0;
    bpeer.ifidx = WIFI_IF_STA;
    bpeer.encrypt = false;
    ESP_LOGI(TAG, "Add broadcast peer: %s", esp_err_to_name(esp_now_add_peer(&bpeer)));

    if (g_cfg.is_configured) {
        esp_wifi_set_channel(g_cfg.channel, WIFI_SECOND_CHAN_NONE);
        ESP_LOGI(TAG, "Wi-Fi channel set to %d to match station", g_cfg.channel);
        esp_now_peer_info_t speer = {0};
        memcpy(speer.peer_addr, g_cfg.station_mac, 6);
        speer.channel = g_cfg.channel;
        speer.ifidx = WIFI_IF_STA;
        speer.encrypt = false;
        ESP_LOGI(TAG, "Add station peer: %s (MAC: %02X:%02X:%02X:%02X:%02X:%02X)",
                 esp_err_to_name(esp_now_add_peer(&speer)),
                 g_cfg.station_mac[0], g_cfg.station_mac[1], g_cfg.station_mac[2],
                 g_cfg.station_mac[3], g_cfg.station_mac[4], g_cfg.station_mac[5]);
    }

    while (1) {
        if (!g_cfg.is_configured) {
            ESP_LOGW(TAG, "PAIRING mode - hopping channels 1..13");
            sensor_join_t join_pkt = {0};
            join_pkt.proto_ver = SENSOR_PROTO_VER;
            join_pkt.msg_type = SENSOR_MSG_JOIN;
            memcpy(join_pkt.mac, my_mac, 6);
            strncpy(join_pkt.name_hint, "Sensor_C3", sizeof(join_pkt.name_hint) - 1);
            join_pkt.supported_sensors = 0x03;
            uint8_t broadcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
            for (uint8_t ch = 1; ch <= 13; ch++) {
                esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
                vTaskDelay(pdMS_TO_TICKS(20));
                esp_err_t snd = esp_now_send(broadcast_mac, (uint8_t *)&join_pkt, sizeof(join_pkt));
                ESP_LOGI(TAG, "  ch=%d send=%s", ch, esp_err_to_name(snd));
                vTaskDelay(pdMS_TO_TICKS(300));
                if (g_join_ack_received) {
                    ESP_LOGI(TAG, "JOIN_ACK on channel %d!", ch);
                    break;
                }
            }
            if (g_join_ack_received) {
                if (nvs_open("sensor_cfg", NVS_READWRITE, &h) == ESP_OK) {
                    nvs_set_blob(h, "config", &g_cfg, sizeof(g_cfg));
                    nvs_commit(h); nvs_close(h);
                    ESP_LOGI(TAG, "Config saved to NVS!");
                }
                esp_wifi_set_channel(g_cfg.channel, WIFI_SECOND_CHAN_NONE);
                esp_now_peer_info_t speer = {0};
                memcpy(speer.peer_addr, g_cfg.station_mac, 6);
                speer.channel = g_cfg.channel;
                speer.ifidx = WIFI_IF_STA;
                speer.encrypt = false;
                esp_err_t pr = esp_now_add_peer(&speer);
                ESP_LOGI(TAG, "Add station peer: %s (MAC: %02X:%02X:%02X:%02X:%02X:%02X)",
                         esp_err_to_name(pr), g_cfg.station_mac[0], g_cfg.station_mac[1],
                         g_cfg.station_mac[2], g_cfg.station_mac[3], g_cfg.station_mac[4], g_cfg.station_mac[5]);
            } else {
                static int s_pair_tries = 0; s_pair_tries++;
                if (s_pair_tries >= 12) {
                    ESP_LOGW(TAG, "Pairing window 60s expired -> sleep 60s and retry");
                    led_blink(3, 200);
                    esp_deep_sleep(60LL * 1000000LL);
                }
                ESP_LOGW(TAG, "No JOIN_ACK. Retry in 5s...");
                vTaskDelay(pdMS_TO_TICKS(5000));
            }
            continue;
        }

        g_boot_cnt++;
        sensor_data_t pkt = {0};
        pkt.proto_ver = SENSOR_PROTO_VER;
        pkt.msg_type = SENSOR_MSG_DATA;
        pkt.sensor_id = g_cfg.sensor_id;
        memcpy(pkt.mac, my_mac, 6);
        pkt.boot_cnt = g_boot_cnt;
        pkt.vbat = read_battery_voltage();
        pkt.flags = 0;

        if (bmp_ok) {
            bmp_wr(0xF4, 0x25); vTaskDelay(pdMS_TO_TICKS(70)); uint8_t r[6];
            if (bmp_rd(0xF7, r, 6) == ESP_OK) {
                int32_t ap = ((int32_t)r[0] << 12) | ((int32_t)r[1] << 4) | (r[2] >> 4);
                int32_t at = ((int32_t)r[3] << 12) | ((int32_t)r[4] << 4) | (r[5] >> 4);
                pkt.temp_bmp = bmp_temp_x100(at) / 100.0f;
                pkt.press_mmhg = (bmp_press_q248(ap) / 256.0f) / PA_PER_MMHG;
                pkt.flags |= SENSOR_FLAG_BMP_OK;
            }
        }
        float at, ah;
        if (aht_read(&at, &ah)) { pkt.temp_aht = at; pkt.humidity = ah; pkt.flags |= SENSOR_FLAG_AHT_OK; }
        if (pkt.vbat > 0 && pkt.vbat < SENSOR_VBAT_LOW) pkt.flags |= SENSOR_FLAG_LOW_BAT;

                esp_err_t err = esp_now_send(g_cfg.station_mac, (uint8_t *)&pkt, sizeof(pkt));
        ESP_LOGI(TAG, "DATA sent (ID=%d T=%.1f H=%.1f P=%.1f Bat=%.2f) -> %s",
                 pkt.sensor_id, pkt.temp_aht, pkt.humidity, pkt.press_mmhg, pkt.vbat, esp_err_to_name(err));
        
        /* PATCH_DEEP_SLEEP: засыпаем до следующего измерения */
        ESP_LOGI(TAG, "Entering deep sleep for %d seconds", g_cfg.interval_s);
        vTaskDelay(pdMS_TO_TICKS(10000)); /* PATCH_ACTIVE_WINDOW_10S: 10 сек для BOOT reset + RX window */
        esp_sleep_enable_timer_wakeup((uint64_t)g_cfg.interval_s * 1000000ULL);
        esp_deep_sleep_start();
    }
}