#include "main.h"

#include <stdbool.h>
#include <stdio.h>

enum {
    SAMPLE_INTERVAL_MS = 2500,
    EDGE_TIMEOUT_US = 120,
    ONE_BIT_MIN_US = 50,
    ALARM_TEMP_C = 30,
    ALARM_HUMIDITY_PERCENT = 70
};

typedef enum {
    STARTING,
    NORMAL,
    ALARM,
    SENSOR_ERROR
} MonitorStatus;

static bool wait_for_level(TIM_HandleTypeDef *timer, GPIO_PinState level)
{
    uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(timer);
    while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) != level) {
        uint16_t elapsed = (uint16_t)(__HAL_TIM_GET_COUNTER(timer) - start);
        if (elapsed >= EDGE_TIMEOUT_US) {
            return false;
        }
    }
    return true;
}

static bool dht11_read(TIM_HandleTypeDef *timer, uint8_t frame[5])
{
    /* PC0 is open-drain. Setting it high releases the DHT bus. */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_Delay(20);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);

    if (!wait_for_level(timer, GPIO_PIN_SET) ||
        !wait_for_level(timer, GPIO_PIN_RESET) ||
        !wait_for_level(timer, GPIO_PIN_SET) ||
        !wait_for_level(timer, GPIO_PIN_RESET)) {
        return false;
    }

    for (unsigned byte = 0; byte < 5; ++byte) {
        frame[byte] = 0;
        for (unsigned bit = 0; bit < 8; ++bit) {
            if (!wait_for_level(timer, GPIO_PIN_SET)) {
                return false;
            }
            uint16_t rising = (uint16_t)__HAL_TIM_GET_COUNTER(timer);
            if (!wait_for_level(timer, GPIO_PIN_RESET)) {
                return false;
            }
            uint16_t high_us = (uint16_t)(__HAL_TIM_GET_COUNTER(timer) - rising);
            frame[byte] = (uint8_t)((frame[byte] << 1) | (high_us >= ONE_BIT_MIN_US));
        }
    }

    uint8_t checksum = (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3]);
    return checksum == frame[4] && frame[0] <= 100 && frame[2] <= 50;
}

static void lcd_delay_us(TIM_HandleTypeDef *timer, uint16_t microseconds)
{
    uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(timer);
    while ((uint16_t)(__HAL_TIM_GET_COUNTER(timer) - start) < microseconds) {
    }
}

static void lcd_write_nibble(TIM_HandleTypeDef *timer, uint8_t nibble)
{
    /* LCD D4-D7 are PA2, PA3, PA9 and PA10 respectively. */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, (nibble & 0x1u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, (nibble & 0x2u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, (nibble & 0x4u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, (nibble & 0x8u) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    lcd_delay_us(timer, 2);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET); /* E */
    lcd_delay_us(timer, 2);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);
    lcd_delay_us(timer, 2);
}

static void lcd_write_byte(TIM_HandleTypeDef *timer, GPIO_PinState rs, uint8_t value)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, rs); /* RS */
    lcd_write_nibble(timer, value >> 4);
    lcd_write_nibble(timer, value & 0x0Fu);
    lcd_delay_us(timer, 60);
}

static void lcd_init(TIM_HandleTypeDef *timer)
{
    /* R/W is wired to GND. Use delays instead of reading the busy flag. */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_3, GPIO_PIN_RESET);
    HAL_Delay(50);
    lcd_write_nibble(timer, 0x03u);
    HAL_Delay(5);
    lcd_write_nibble(timer, 0x03u);
    HAL_Delay(1);
    lcd_write_nibble(timer, 0x03u);
    HAL_Delay(1);
    lcd_write_nibble(timer, 0x02u);
    lcd_delay_us(timer, 60);

    lcd_write_byte(timer, GPIO_PIN_RESET, 0x28u); /* 4-bit, two lines, 5x8 font */
    lcd_write_byte(timer, GPIO_PIN_RESET, 0x08u); /* Display off during setup */
    lcd_write_byte(timer, GPIO_PIN_RESET, 0x01u); /* Clear display */
    HAL_Delay(2);
    lcd_write_byte(timer, GPIO_PIN_RESET, 0x06u); /* Move cursor right after each character */
    lcd_write_byte(timer, GPIO_PIN_RESET, 0x0Cu); /* Display on, cursor off */
}

static void lcd_write_line(TIM_HandleTypeDef *timer, uint8_t address, const char *text)
{
    lcd_write_byte(timer, GPIO_PIN_RESET, address);
    for (unsigned column = 0; column < 16; ++column) {
        uint8_t character = *text != '\0' ? (uint8_t)*text++ : ' ';
        lcd_write_byte(timer, GPIO_PIN_SET, character);
    }
}

static void update_led(MonitorStatus status, uint32_t now)
{
    bool phase = (now / 250u) % 2u == 0u;
    bool red = (status == ALARM || status == SENSOR_ERROR) && phase;
    bool green = status == NORMAL || (status == SENSOR_ERROR && !phase) ||
                 (status == STARTING && (now / 500u) % 2u == 0u);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, red ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, green ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void EnvMonitor_Run(TIM_HandleTypeDef *timer)
{
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);

    if (HAL_TIM_Base_Start(timer) != HAL_OK) {
        for (;;) {
            update_led(SENSOR_ERROR, HAL_GetTick());
            HAL_Delay(10);
        }
    }

    lcd_init(timer);
    lcd_write_line(timer, 0x80u, "Temp: -- C");
    lcd_write_line(timer, 0xC0u, "Humidity: -- %");

    MonitorStatus status = STARTING;
    uint32_t sample_start = HAL_GetTick();
    for (;;) {
        uint32_t now = HAL_GetTick();
        if (now - sample_start >= SAMPLE_INTERVAL_MS) {
            sample_start = now;
            uint8_t frame[5];
            if (dht11_read(timer, frame)) {
                unsigned temperature = frame[2];
                unsigned humidity = frame[0];
                status = (temperature >= ALARM_TEMP_C || humidity >= ALARM_HUMIDITY_PERCENT)
                             ? ALARM : NORMAL;

                char temperature_line[17];
                char humidity_line[17];
                snprintf(temperature_line, sizeof temperature_line, "Temp: %u C", temperature);
                snprintf(humidity_line, sizeof humidity_line, "Humidity: %u %%", humidity);
                lcd_write_line(timer, 0x80u, temperature_line);
                lcd_write_line(timer, 0xC0u, humidity_line);
            } else {
                status = SENSOR_ERROR;
                lcd_write_line(timer, 0x80u, "Temp: -- C");
                lcd_write_line(timer, 0xC0u, "Humidity: -- %");
            }
        }
        update_led(status, now);
        HAL_Delay(10);
    }
}
