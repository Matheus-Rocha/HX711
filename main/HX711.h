#ifndef ESP_HX711_H
#define ESP_HX711_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include <esp_check.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <rom/ets_sys.h>

#include <driver/gpio.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

/* HX711 timing constants — from datasheet Fig.2 "Data output, input and
 * gain selection timing and control" and Fig.3 "Power down control" */
#define HX711_T1_US          1   // T1: DOUT falling edge → PD_SCK rising edge, min 0.1µs
#define HX711_T2_US          1   // T2: PD_SCK rising edge → DOUT data ready, min 0.1µs
#define HX711_T3_US          1   // T3: PD_SCK high time, min 0.2 / typ 1 / max 50µs
#define HX711_T4_US          1   // T4: PD_SCK low time, min 0.2 / typ 1µs
#define HX711_POWER_DOWN_US  70  // PD_SCK held high > 60µs → power down (Fig.3), margin added

/*
 *  HX711 Gain / Channel Options
 *
 *  O valor de cada opção corresponde ao número de pulsos extras enviados
 *  em PD_SCK após os 24 bits de dado (datasheet Fig.2). Só passa a valer
 *  na PRÓXIMA conversão.
 */
typedef enum {
    HX711_GAIN_A_128 = 25, // Canal A, ganho 128 — padrão para célula de carga
    HX711_GAIN_B_32  = 26, // Canal B, ganho 32
    HX711_GAIN_A_64  = 27, // Canal A, ganho 64
} hx711_gain_t;

/*
 *  HX711 Structures
 */

/**
 * @brief HX711 configuration structure.
 */
typedef struct hx711_config_s {
    gpio_num_t    dout_gpio;        /*!< Pino conectado ao DOUT do HX711 */
    gpio_num_t    sck_gpio;         /*!< Pino conectado ao PD_SCK do HX711 */
    hx711_gain_t  gain;             /*!< Ganho/canal usado nas leituras */
    int32_t       ready_timeout_ms; /*!< ms até timeout esperando DOUT ficar pronto */
} hx711_config_t;

/**
 * @brief HX711 context structure.
 */
struct hx711_context_t {
    hx711_config_t dev_config;
    int32_t         offset; /*!< Valor de tara (bruto) */
    float           scale;  /*!< Fator de escala: unidades = (bruto - offset) / scale */
};

/**
 * @brief HX711 context structure definition.
 */
typedef struct hx711_context_t hx711_context_t;

/**
 * @brief HX711 handle structure definition.
 */
typedef struct hx711_context_t *hx711_handle_t;

/*
 *  HX711 Functions Declarations
 */

/**
 * @brief Waits until the HX711 reports a conversion ready (DOUT low).
 *
 * @param[in] handle HX711 device handle.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_wait_ready(hx711_handle_t handle);

/**
 * @brief Reads one raw 24-bit conversion result (two's complement, sign-extended).
 *
 * @param[in] handle HX711 device handle.
 * @param[out] out_raw HX711 raw reading.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_read_raw(hx711_handle_t handle, int32_t *out_raw);

/**
 * @brief Reads multiple raw samples and returns their average.
 *
 * @param[in] handle HX711 device handle.
 * @param[in] samples Number of samples to average.
 * @param[out] out_raw HX711 averaged raw reading.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_read_average(hx711_handle_t handle, uint8_t samples, int32_t *out_raw);

/**
 * @brief Sets the gain/channel to be used starting from the NEXT conversion.
 *
 * @param[in] handle HX711 device handle.
 * @param[in] gain HX711 gain/channel option.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_set_gain(hx711_handle_t handle, hx711_gain_t gain);

/**
 * @brief Computes and stores the tare offset, averaging `samples` readings
 *        with the scale empty.
 *
 * @param[in] handle HX711 device handle.
 * @param[in] samples Number of samples to average for the tare.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_tare(hx711_handle_t handle, uint8_t samples);

/**
 * @brief Sets the scale factor used to convert raw values into physical units.
 *
 * @param[in] handle HX711 device handle.
 * @param[in] scale Scale factor (raw units per physical unit).
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_set_scale(hx711_handle_t handle, float scale);

/**
 * @brief Reads `samples` values and returns the result already converted
 *        to physical units (offset and scale applied).
 *
 * @param[in] handle HX711 device handle.
 * @param[in] samples Number of samples to average.
 * @param[out] out_units Converted reading.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_get_units(hx711_handle_t handle, uint8_t samples, float *out_units);

/**
 * @brief Puts the HX711 into low-power mode (power down).
 *
 * @param[in] handle HX711 device handle.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_power_down(hx711_handle_t handle);

/**
 * @brief Wakes the HX711 up from low-power mode (power up).
 *
 * @param[in] handle HX711 device handle.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_power_up(hx711_handle_t handle);

/**
 * @brief Initialize HX711 device and configure its GPIOs.
 *
 * @param[in] hx711_config HX711 device config.
 * @param[out] hx711_handle HX711 device handle.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_init(const hx711_config_t *hx711_config, hx711_handle_t *hx711_handle);

/**
 * @brief Free HX711 handle.
 *
 * @param[in] handle HX711 device handle.
 * @return esp_err_t ESP_OK on success.
 */
esp_err_t hx711_delete(hx711_handle_t handle);

#endif // ESP_HX711_H