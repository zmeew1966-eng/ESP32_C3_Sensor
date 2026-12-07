#pragma once
/**
 * @file sensor_protocol.h
 * @brief Общий протокол обмена между датчиками (ESP32-C3) и станцией (ESP32-S3)
 *        по ESP-NOW.
 *
 * ВАЖНО: Этот файл должен быть идентичным в обоих проектах!
 *        Любое изменение требует пересборки обеих сторон.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================== КОНСТАНТЫ =========================== */

#define SENSOR_PROTO_VER           1      /* Версия протокола */
#define SENSOR_MAX_COUNT           8      /* Макс. датчиков в whitelist */
#define SENSOR_DEFAULT_INTERVAL_S  900    /* Интервал отправки по умолчанию, с */
#define SENSOR_PAIRING_TIMEOUT_MS  60000  /* Окно регистрации, мс */
#define SENSOR_DATA_TIMEOUT_MS     (45UL * 60UL * 1000UL) /* "потерян", мс */

/* Пороги напряжения батареи CR123A */
#define SENSOR_VBAT_FULL           3.05f  /* >= зелёная, статично */
#define SENSOR_VBAT_OK             2.90f  /* >= зелёная, статично */
#define SENSOR_VBAT_LOW            2.75f  /* >= жёлтая, статично */
#define SENSOR_VBAT_DEAD           2.50f  /* <  красная, мигает 1 Гц */

/* =========================== ТИПЫ СООБЩЕНИЙ =========================== */

typedef enum {
    SENSOR_MSG_JOIN     = 0x01,   /* Датчик → Станция: хочу зарегистрироваться */
    SENSOR_MSG_JOIN_ACK = 0x02,   /* Станция → Датчик: подтверждение регистрации */
    SENSOR_MSG_DATA     = 0x03,   /* Датчик → Станция: пакет с показаниями */
    SENSOR_MSG_PING     = 0x04,   /* Отладка */
    SENSOR_MSG_SET_INTERVAL = 0x06,   /* Станция -> Датчик: изменить интервал */
} sensor_msg_type_t;

/* =========================== ФЛАГИ ДАТЧИКА =========================== */

typedef enum {
    SENSOR_FLAG_BMP_OK   = (1 << 0),  /* BMP280 отвечает */
    SENSOR_FLAG_AHT_OK   = (1 << 1),  /* AHT20 отвечает */
    SENSOR_FLAG_PAIRING  = (1 << 2),  /* Датчик в режиме регистрации */
    SENSOR_FLAG_LOW_BAT  = (1 << 3),  /* Батарея разряжена */
} sensor_flags_t;

/* =========================== ПАКЕТЫ =========================== */

/**
 * @brief JOIN: датчик хочет зарегистрироваться
 * Отправляется на broadcast MAC при первом включении или после очистки NVS.
 */
typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;               /* SENSOR_PROTO_VER */
    uint8_t  msg_type;                /* SENSOR_MSG_JOIN */
    uint8_t  mac[6];                  /* MAC датчика */
    char     name_hint[16];           /* Предлагаемое имя (может быть "") */
    uint8_t  supported_sensors;       /* bitmask: какие сенсоры есть */
} sensor_join_t;

/**
 * @brief JOIN_ACK: станция подтверждает регистрацию
 * Отправляется только в окне pairing.
 */
typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;               /* SENSOR_PROTO_VER */
    uint8_t  msg_type;                /* SENSOR_MSG_JOIN_ACK */
    uint8_t  sensor_id;               /* Выданный ID (1..SENSOR_MAX_COUNT) */
    uint8_t  station_mac[6];          /* MAC станции */
    uint8_t  wifi_channel;            /* Канал Wi-Fi станции */
    uint16_t interval_s;              /* Интервал отправки, с */
} sensor_join_ack_t;

/**
 * @brief DATA: пакет с показаниями
 * Основной рабочий пакет, шлётся каждые interval_s.
 */
typedef struct __attribute__((packed)) {
    uint8_t  proto_ver;               /* SENSOR_PROTO_VER */
    uint8_t  msg_type;                /* SENSOR_MSG_DATA */
    uint8_t  sensor_id;               /* Выдан станцией */
    uint8_t  mac[6];                  /* MAC датчика (защита от подмены id) */
    float    temp_bmp;                /* °C с BMP280 (NaN если нет) */
    float    temp_aht;                /* °C с AHT20  (NaN если нет) */
    float    humidity;                /* %RH */
    float    press_mmhg;              /* мм рт. ст. */
    float    vbat;                    /* В (с калибровкой) */
    uint16_t adc_raw;                 /* Сырой ADC для диагностики */
    uint32_t boot_cnt;                /* Счётчик пробуждений */
    uint8_t  flags;                   /* sensor_flags_t */
} sensor_data_t;

/* =========================== ВСПОМОГАТЕЛЬНЫЕ ФУНКЦИИ =========================== */

static inline bool sensor_proto_check_ver(uint8_t ver) {
    return ver == SENSOR_PROTO_VER;
}

static inline const char* sensor_msg_type_str(uint8_t t) {
    switch (t) {
        case SENSOR_MSG_JOIN:     return "JOIN";
        case SENSOR_MSG_JOIN_ACK: return "JOIN_ACK";
        case SENSOR_MSG_DATA:     return "DATA";
        case SENSOR_MSG_PING:     return "PING";
        default:                  return "UNKNOWN";
    }
}

/**
 * @brief Классификация напряжения батареи для UI
 * @return 0=green, 1=yellow, 2=red(blink), 3=dead
 */
static inline int sensor_battery_level(float vbat) {
    if (vbat >= SENSOR_VBAT_OK)   return 0;
    if (vbat >= SENSOR_VBAT_LOW)  return 1;
    if (vbat >= SENSOR_VBAT_DEAD) return 2;
    return 3;
}

#ifdef __cplusplus
}
#endif/* PATCH_PROTO_RESET: remote factory-reset command (station -> sensor) */
#ifndef SENSOR_MSG_RESET
#define SENSOR_MSG_RESET 0x05
typedef struct {
    uint8_t proto_ver;
    uint8_t msg_type;
    uint8_t target_mac[6];
    uint8_t station_mac[6];
} __attribute__((packed)) sensor_reset_t;
#endif
typedef struct {
    uint8_t proto_ver;
    uint8_t msg_type;
    uint8_t target_mac[6];
    uint16_t interval_s;
} __attribute__((packed)) sensor_set_interval_t;
