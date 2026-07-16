#include <HX711.h>
static const char *TAG = "hx711";

/*
 * Lê os 24 bits de dado do HX711 e envia os pulsos extras de ganho/canal
 * (conforme configurado no handle). Pré-condição: DOUT já deve estar em
 * nível baixo (ou seja, hx711_wait_ready() já deve ter retornado ESP_OK
 * antes de chamar esta função).
 *
 * Executada com interrupções desabilitadas durante a geração dos pulsos,
 * para manter o timing T3/T4 regular exigido pelo datasheet.
 */
static int32_t hx711_shift_in(hx711_handle_t handle)
{
    uint32_t value = 0;
    gpio_num_t sck  = handle->dev_config.sck_gpio;
    gpio_num_t dout = handle->dev_config.dout_gpio;

    portDISABLE_INTERRUPTS();

    for (int i = 0; i < 24; i++) {
        gpio_set_level(sck, 1);
        esp_rom_delay_us(HX711_T3_US);

        gpio_set_level(sck, 0);
        esp_rom_delay_us(HX711_T4_US);

        value = (value << 1) | (gpio_get_level(dout) & 0x1);
    }

    /* Pulsos extras: definem o ganho/canal que valerá na PRÓXIMA conversão */
    int extra_pulses = (int)handle->dev_config.gain - 24;
    for (int i = 0; i < extra_pulses; i++) {
        gpio_set_level(sck, 1);
        esp_rom_delay_us(HX711_T3_US);

        gpio_set_level(sck, 0);
        esp_rom_delay_us(HX711_T4_US);
    }

    portENABLE_INTERRUPTS();

    /* Os 24 bits vêm em complemento de dois; estende o sinal pra 32 bits */
    if (value & 0x800000) {
        value |= 0xFF000000;
    }

    return (int32_t)value;
}

/**
 * @brief Waits until the HX711 reports a conversion ready (DOUT low).
 */
esp_err_t hx711_wait_ready(hx711_handle_t handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_num_t dout = handle->dev_config.dout_gpio;
    int64_t timeout_us = (int64_t)handle->dev_config.ready_timeout_ms * 1000;
    int64_t start_us = esp_timer_get_time();

    while (gpio_get_level(dout) != 0) {
        if ((esp_timer_get_time() - start_us) > timeout_us) {
            ESP_LOGW(TAG, "timeout esperando DOUT ficar pronto");
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    return ESP_OK;
}

/**
 * @brief Reads one raw 24-bit conversion result (two's complement, sign-extended).
 */
esp_err_t hx711_read_raw(hx711_handle_t handle, int32_t *out_raw)
{
    if (handle == NULL || out_raw == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = hx711_wait_ready(handle);
    if (err != ESP_OK) {
        return err;
    }

    *out_raw = hx711_shift_in(handle);
    return ESP_OK;
}

/**
 * @brief Reads multiple raw samples and returns their average.
 */
esp_err_t hx711_read_average(hx711_handle_t handle, uint8_t samples, int32_t *out_raw)
{
    if (handle == NULL || out_raw == NULL || samples == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    int64_t sum = 0;

    for (uint8_t i = 0; i < samples; i++) {
        int32_t raw;
        esp_err_t err = hx711_read_raw(handle, &raw);
        if (err != ESP_OK) {
            return err;
        }
        sum += raw;
    }

    *out_raw = (int32_t)(sum / samples);
    return ESP_OK;
}

/**
 * @brief Sets the gain/channel to be used starting from the NEXT conversion.
 */
esp_err_t hx711_set_gain(hx711_handle_t handle, hx711_gain_t gain)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    handle->dev_config.gain = gain;

    /* O novo ganho só é enviado ao chip no próximo hx711_read_raw(),
     * através dos pulsos extras gerados em hx711_shift_in(). Fazemos
     * aqui uma leitura "descartável" só pra aplicar a mudança agora,
     * em vez de deixar a leitura seguinte do usuário silenciosamente
     * usar o valor antigo ainda uma vez. */
    int32_t discard;
    return hx711_read_raw(handle, &discard);
}

/**
 * @brief Computes and stores the tare offset, averaging `samples` readings
 *        with the scale empty.
 */
esp_err_t hx711_tare(hx711_handle_t handle, uint8_t samples)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int32_t avg;
    esp_err_t err = hx711_read_average(handle, samples, &avg);
    if (err != ESP_OK) {
        return err;
    }

    handle->offset = avg;
    return ESP_OK;
}

/**
 * @brief Sets the scale factor used to convert raw values into physical units.
 */
esp_err_t hx711_set_scale(hx711_handle_t handle, float scale)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (scale == 0.0f) {
        ESP_LOGW(TAG, "scale igual a 0 não é permitido, mantendo valor anterior (%.4f)", handle->scale);
        return ESP_ERR_INVALID_ARG;
    }

    handle->scale = scale;
    return ESP_OK;
}

/**
 * @brief Reads `samples` values and returns the result already converted
 *        to physical units (offset and scale applied).
 */
esp_err_t hx711_get_units(hx711_handle_t handle, uint8_t samples, float *out_units)
{
    if (handle == NULL || out_units == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    int32_t avg;
    esp_err_t err = hx711_read_average(handle, samples, &avg);
    if (err != ESP_OK) {
        return err;
    }

    *out_units = (float)(avg - handle->offset) / handle->scale;
    return ESP_OK;
}

/**
 * @brief Puts the HX711 into low-power mode (power down).
 */
esp_err_t hx711_power_down(hx711_handle_t handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_num_t sck = handle->dev_config.sck_gpio;

    gpio_set_level(sck, 0);
    gpio_set_level(sck, 1);
    esp_rom_delay_us(HX711_POWER_DOWN_US);

    return ESP_OK;
}

/**
 * @brief Wakes the HX711 up from low-power mode (power up).
 */
esp_err_t hx711_power_up(hx711_handle_t handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_set_level(handle->dev_config.sck_gpio, 0);

    return ESP_OK;
}

/**
 * @brief Initialize HX711 device and configure its GPIOs.
 */
esp_err_t hx711_init(const hx711_config_t *hx711_config, hx711_handle_t *hx711_handle)
{
    if (hx711_config == NULL || hx711_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    hx711_context_t *ctx = calloc(1, sizeof(hx711_context_t));
    if (ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ctx->dev_config = *hx711_config;
    ctx->offset = 0;
    ctx->scale = 1.0f;

    gpio_config_t dout_conf = {
        .pin_bit_mask = 1ULL << ctx->dev_config.dout_gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&dout_conf);
    if (err != ESP_OK) {
        free(ctx);
        return err;
    }

    gpio_config_t sck_conf = {
        .pin_bit_mask = 1ULL << ctx->dev_config.sck_gpio,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&sck_conf);
    if (err != ESP_OK) {
        free(ctx);
        return err;
    }

    gpio_set_level(ctx->dev_config.sck_gpio, 0);

    *hx711_handle = ctx;
    ESP_LOGI(TAG, "HX711 inicializado (DOUT=%d, SCK=%d)",
             ctx->dev_config.dout_gpio, ctx->dev_config.sck_gpio);

    return ESP_OK;
}

/**
 * @brief Free HX711 handle.
 */
esp_err_t hx711_delete(hx711_handle_t handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    free(handle);
    return ESP_OK;
}