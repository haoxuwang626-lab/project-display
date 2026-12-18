/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "model.h"
#include "lsm6dsl.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX_MSG_SIZE 16384
#define RX_BUFFER_SIZE 16384
#define SAMPLE_RATE 20
#define SAMPLE_PERIOD_MS (1000 / SAMPLE_RATE)

#define IMU_CS_PORT GPIOA
#define IMU_CS_PIN  GPIO_PIN_4
#define IMU_SCK_PORT GPIOA
#define IMU_SCK_PIN  GPIO_PIN_5
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
uint8_t rx_buffer[RX_BUFFER_SIZE];
volatile uint16_t rx_head = 0;
volatile uint16_t rx_tail = 0;
uint8_t rx_byte;

static uint16_t imu_mosi_pin = GPIO_PIN_7;
static uint16_t imu_miso_pin = GPIO_PIN_6;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void IMU_ConfigurePins(uint16_t mosi_pin, uint16_t miso_pin)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    imu_mosi_pin = mosi_pin;
    imu_miso_pin = miso_pin;

    HAL_GPIO_WritePin(GPIOA, IMU_CS_PIN | IMU_SCK_PIN | imu_mosi_pin, GPIO_PIN_SET);

    GPIO_InitStruct.Pin = IMU_CS_PIN | IMU_SCK_PIN | imu_mosi_pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = imu_miso_pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}

static uint8_t IMU_SPI_TransferByte(uint8_t byte)
{
    uint8_t rx = 0;
    for (int i = 7; i >= 0; i--)
    {
        HAL_GPIO_WritePin(IMU_SCK_PORT, IMU_SCK_PIN, GPIO_PIN_RESET);
        if (byte & (1 << i))
        {
            HAL_GPIO_WritePin(GPIOA, imu_mosi_pin, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(GPIOA, imu_mosi_pin, GPIO_PIN_RESET);
        }
        __NOP(); __NOP(); __NOP(); __NOP();

        HAL_GPIO_WritePin(IMU_SCK_PORT, IMU_SCK_PIN, GPIO_PIN_SET);
        __NOP(); __NOP(); __NOP(); __NOP();
        if (HAL_GPIO_ReadPin(GPIOA, imu_miso_pin) == GPIO_PIN_SET)
        {
            rx |= (1 << i);
        }
    }
    return rx;
}

uint8_t SENSOR_IO_Read(uint8_t ReadAddr, uint8_t RegisterAddr)
{
    (void)ReadAddr;
    uint8_t val = 0;
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
    IMU_SPI_TransferByte(RegisterAddr | 0x80);
    val = IMU_SPI_TransferByte(0x00);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
    return val;
}

void SENSOR_IO_Write(uint8_t WriteAddr, uint8_t RegisterAddr, uint8_t Value)
{
    (void)WriteAddr;
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
    IMU_SPI_TransferByte(RegisterAddr & 0x7F);
    IMU_SPI_TransferByte(Value);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
}

uint16_t SENSOR_IO_ReadMultiple(uint8_t ReadAddr, uint8_t RegisterAddr, uint8_t *pBuffer, uint16_t NumByteToRead)
{
    (void)ReadAddr;
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
    IMU_SPI_TransferByte(RegisterAddr | 0x80);
    for (uint16_t i = 0; i < NumByteToRead; i++)
    {
        pBuffer[i] = IMU_SPI_TransferByte(0x00);
    }
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
    return 0;
}

void SENSOR_IO_Init(void)
{
    IMU_ConfigurePins(GPIO_PIN_7, GPIO_PIN_6);
    HAL_Delay(10);
    if (SENSOR_IO_Read(0, LSM6DSL_ACC_GYRO_WHO_AM_I_REG) == 0x6A)
    {
        return;
    }

    IMU_ConfigurePins(GPIO_PIN_6, GPIO_PIN_7);
    HAL_Delay(10);
    if (SENSOR_IO_Read(0, LSM6DSL_ACC_GYRO_WHO_AM_I_REG) == 0x6A)
    {
        return;
    }

    IMU_ConfigurePins(GPIO_PIN_8, GPIO_PIN_6);
    HAL_Delay(10);
    if (SENSOR_IO_Read(0, LSM6DSL_ACC_GYRO_WHO_AM_I_REG) == 0x6A)
    {
        return;
    }

    IMU_ConfigurePins(GPIO_PIN_7, GPIO_PIN_6);
}

/* Ecrit une valeur en mg sous forme "g" avec 3 decimales (ex: -1023 -> "-1.023").
 * printf ne gere pas les float avec nano.specs, d'ou ce formatage manuel. */
static int format_mg_as_g(char *out, size_t size, int16_t mg)
{
    int v = mg;
    const char *sign = "";
    if (v < 0)
    {
        sign = "-";
        v = -v;
    }
    return snprintf(out, size, "%s%d.%03d", sign, v / 1000, v % 1000);
}

/* Mode RAW : envoie un echantillon brut de l'accelerometre au format
 * "t_ms,ax,ay,az\n" (t_ms depuis le debut de l'enregistrement, axes en g). */
static void send_raw_sample(uint32_t t_ms)
{
    int16_t acc_mg[3] = {0};
    char msg[64];
    int len;

    LSM6DSL_AccReadXYZ(acc_mg);
    HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);

    len = snprintf(msg, sizeof(msg), "%lu,", (unsigned long)t_ms);
    for (int i = 0; i < 3; i++)
    {
        len += format_mg_as_g(msg + len, sizeof(msg) - len, acc_mg[i]);
        msg[len++] = (i < 2) ? ',' : '\n';
    }
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 100);
}

/* Lecture non bloquante d'une commande pendant les modes LIVE et RAW.
 * Les octets recus sont accumules d'un appel a l'autre : une commande qui
 * arrive en plusieurs morceaux (ex. "MODE:ID" puis "LE\n") n'est plus perdue.
 * Renvoie la longueur de la ligne quand elle est complete, 0 sinon. */
static int UART_PollLine(char *buffer, uint16_t maxSize)
{
    static char line[64];
    static uint16_t len = 0;

    while (rx_head != rx_tail)
    {
        uint8_t c = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) % RX_BUFFER_SIZE;

        if (len < sizeof(line) - 1)
        {
            line[len++] = c;
        }
        if (c == '\n')
        {
            uint16_t n = (len < maxSize - 1) ? len : maxSize - 1;
            memcpy(buffer, line, n);
            buffer[n] = '\0';
            len = 0;
            return n;
        }
    }

    if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE))
    {
        __HAL_UART_CLEAR_OREFLAG(&huart1);
    }
    if (huart1.RxState == HAL_UART_STATE_READY)
    {
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
    return 0;
}

int HAL_UART_Readuntil(char *buffer, uint16_t maxSize, char terminator, uint32_t timeout_ms)
{
    int count = 0;
    uint32_t start_tick = HAL_GetTick();

    while (count < (maxSize - 1))
    {
        if (rx_head != rx_tail)
        {
            uint8_t c = rx_buffer[rx_tail];
            rx_tail = (rx_tail + 1) % RX_BUFFER_SIZE;

            buffer[count++] = c;
            HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
            if (c == terminator)
            {
                buffer[count] = '\0';
                HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
                return count;
            }
            start_tick = HAL_GetTick();
        }
        else
        {
            if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_ORE))
            {
                __HAL_UART_CLEAR_OREFLAG(&huart1);
            }
            if (huart1.RxState == HAL_UART_STATE_READY)
            {
                HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
            }
            if ((HAL_GetTick() - start_tick) >= timeout_ms)
            {
                HAL_GPIO_TogglePin(LED5_GPIO_Port, LED5_Pin);
                break;
            }
        }
    }
    buffer[count] = '\0';
    return count;
}

void inference(void)
{
    static unsigned int inference_count = 0;
    static int live_mode = 0;
    static int raw_mode = 0;
    static uint32_t raw_start_tick = 0;
    static unsigned int live_sample_idx = 0;
    static unsigned int step_count = 0;
    static uint32_t sample_timer = 0;
    static float finputs[MODEL_INPUT_DIMS];
    static input_t inputs;
    static output_t outputs;

    static char buf[MAX_MSG_SIZE];
    int msg_len = 0;

    if (live_mode || raw_mode)
    {
        msg_len = UART_PollLine(buf, MAX_MSG_SIZE);
    }
    else
    {
        msg_len = HAL_UART_Readuntil(buf, MAX_MSG_SIZE, '\n', 1000);
    }

    if (msg_len > 0)
    {
        if (strstr(buf, "MODE:RAW") != NULL)
        {
            raw_mode = 1;
            live_mode = 0;
            raw_start_tick = HAL_GetTick();
            sample_timer = raw_start_tick;
            return;
        }
        else if (strstr(buf, "MODE:LIVE") != NULL)
        {
            raw_mode = 0;
            live_mode = 1;
            live_sample_idx = 0;
            step_count = 0;
            sample_timer = HAL_GetTick();
            return;
        }
        else if (strstr(buf, "MODE:EVAL") != NULL)
        {
            raw_mode = 0;
            live_mode = 0;
            inference_count = 0;
            return;
        }
        else if (strstr(buf, "MODE:IDLE") != NULL || strstr(buf, "STOP") != NULL)
        {
            raw_mode = 0;
            live_mode = 0;
            return;
        }
    }

    if (raw_mode)
    {
        /* Meme frequence d'echantillonnage que le mode live (SAMPLE_RATE) */
        if ((HAL_GetTick() - sample_timer) >= SAMPLE_PERIOD_MS)
        {
            sample_timer += SAMPLE_PERIOD_MS;
            send_raw_sample(HAL_GetTick() - raw_start_tick);
        }
        if (huart1.RxState == HAL_UART_STATE_READY)
        {
            HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
        }
        return;
    }

    if (!live_mode)
    {
        if (msg_len < 1 || buf[msg_len - 1] != '\n')
        {
            HAL_UART_Transmit(&huart1, (uint8_t*)"READY\n", 6, 100);
            if (huart1.RxState == HAL_UART_STATE_READY)
            {
                HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
            }
            return;
        }

        char ack_msg[32];
        int ack_len = snprintf(ack_msg, sizeof(ack_msg), "%d\n", msg_len);
        HAL_UART_Transmit(&huart1, (uint8_t*)ack_msg, ack_len, 100);

        char *pbuf = buf;
        int i = 0;
        while (i < MODEL_INPUT_DIMS && (pbuf - buf) < msg_len && *pbuf != '\r' && *pbuf != '\n')
        {
            finputs[i] = strtof(pbuf, &pbuf);
            i++;
            pbuf++;
        }

    }
    else
    {
        if ((HAL_GetTick() - sample_timer) < SAMPLE_PERIOD_MS)
        {
            return;
        }
        sample_timer = HAL_GetTick();

        int16_t acc_mg[3] = {0};
        LSM6DSL_AccReadXYZ(acc_mg);
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);

        float sample[MODEL_INPUT_DIM_1];
        for (int c = 0; c < MODEL_INPUT_DIM_1; c++)
        {
            sample[c] = (float)acc_mg[c] / 1000.0f;
        }

        if (live_sample_idx < MODEL_INPUT_DIM_0)
        {
            memcpy(&finputs[live_sample_idx * MODEL_INPUT_DIM_1], sample, sizeof(sample));
            live_sample_idx++;
            if (live_sample_idx < MODEL_INPUT_DIM_0)
            {
                return;
            }
        }
        else
        {
            memmove(finputs, finputs + MODEL_INPUT_DIM_1, sizeof(finputs) - sizeof(sample));
            memcpy(&finputs[(MODEL_INPUT_DIM_0 - 1) * MODEL_INPUT_DIM_1], sample, sizeof(sample));

            step_count++;
            if (step_count < 25)
            {
                return;
            }
            step_count = 0;
        }
    }

    /* Centrage par axe, identique au notebook, avant quantification. */
    for (int c = 0; c < MODEL_INPUT_DIM_1; c++)
    {
        float mean = 0.0f;
        for (int t = 0; t < MODEL_INPUT_DIM_0; t++)
        {
            mean += finputs[t * MODEL_INPUT_DIM_1 + c];
        }
        mean /= MODEL_INPUT_DIM_0;

        for (int t = 0; t < MODEL_INPUT_DIM_0; t++)
        {
            float value = finputs[t * MODEL_INPUT_DIM_1 + c] - mean;
            MODEL_INPUT_LONG_NUMBER_T fixed = (MODEL_INPUT_LONG_NUMBER_T)floorf(value * (1 << MODEL_INPUT_SCALE_FACTOR));
            inputs[t][c] = clamp_to(MODEL_INPUT_NUMBER_T, fixed);
        }
    }

    cnn(inputs, outputs);

    unsigned int label = 0;
    float max_val = outputs[0];
    for (unsigned int i = 1; i < MODEL_OUTPUT_SAMPLES; i++)
    {
        if (max_val < outputs[i])
        {
            max_val = outputs[i];
            label = i;
        }
    }

    inference_count++;

    char msg[64] = "";
    int score_pct = ((int)max_val * 100) / (1 << MODEL_OUTPUT_SCALE_FACTOR);
    if (score_pct < 0) score_pct = 0;
    if (score_pct > 99) score_pct = 99;

    if (live_mode)
    {
        snprintf(msg, sizeof(msg), "%d,0.%02d\n", label, score_pct);
    }
    else
    {
        rx_head = 0;
        rx_tail = 0;
        memset(rx_buffer, 0, sizeof rx_buffer);
        snprintf(msg, sizeof(msg), "%d,%d,0.%02d\n", inference_count, label, score_pct);
    }
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), HAL_MAX_DELAY);
    if (huart1.RxState == HAL_UART_STATE_READY)
    {
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  SENSOR_IO_Init();
  HAL_Delay(20);
  uint16_t ctrl_init = (uint16_t)(LSM6DSL_ODR_26Hz | LSM6DSL_ACC_FULLSCALE_2G) |
                       ((uint16_t)(LSM6DSL_BDU_BLOCK_UPDATE | LSM6DSL_ACC_GYRO_IF_INC_ENABLED) << 8);
  LSM6DSL_AccInit(ctrl_init);

  HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
  HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
  HAL_GPIO_TogglePin(LED5_GPIO_Port, LED5_Pin);
  HAL_UART_Transmit(&huart1, (uint8_t*)"READY\n", 6, 100);
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    inference();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 921600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, SEVENSEG2_C_Pin|SEVENSEG2_D_Pin|SEVENSEG2_E_Pin|SEVENSEG2_F_Pin
                          |SEVENSEG2_G_Pin|SEVENSEG2_DP_Pin|SEVENSEG3_A_Pin|SEVENSEG3_B_Pin
                          |SEVENSEG3_C_Pin|SEVENSEG3_D_Pin|SEVENSEG3_E_Pin|SEVENSEG3_F_Pin
                          |SEVENSEG3_G_Pin|SEVENSEG3_DP_Pin|SEVENSEG2_A_Pin|SEVENSEG2_B_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED0_Pin|LED1_Pin|LED2_Pin|LED10_Pin
                          |LED11_Pin|LED12_Pin|LED13_Pin|LED14_Pin
                          |LED15_Pin|LED5_Pin|LED6_Pin|LED7_Pin
                          |LED8_Pin|LED9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, SEVENSEG1_A_Pin|SEVENSEG1_B_Pin|SEVENSEG1_C_Pin|SEVENSEG1_D_Pin
                          |SEVENSEG1_E_Pin|SEVENSEG1_F_Pin|SEVENSEG1_G_Pin|SEVENSEG1_DP_Pin
                          |SEVENSEG0_A_Pin|SEVENSEG0_B_Pin|SEVENSEG0_C_Pin|SEVENSEG0_D_Pin
                          |SEVENSEG0_E_Pin|SEVENSEG0_F_Pin|SEVENSEG0_G_Pin|SEVENSEG0_DP_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : SEVENSEG2_C_Pin SEVENSEG2_D_Pin SEVENSEG2_E_Pin SEVENSEG2_F_Pin
                           SEVENSEG2_G_Pin SEVENSEG2_DP_Pin SEVENSEG3_A_Pin SEVENSEG3_B_Pin
                           SEVENSEG3_C_Pin SEVENSEG3_D_Pin SEVENSEG3_E_Pin SEVENSEG3_F_Pin
                           SEVENSEG3_G_Pin SEVENSEG3_DP_Pin SEVENSEG2_A_Pin SEVENSEG2_B_Pin */
  GPIO_InitStruct.Pin = SEVENSEG2_C_Pin|SEVENSEG2_D_Pin|SEVENSEG2_E_Pin|SEVENSEG2_F_Pin
                          |SEVENSEG2_G_Pin|SEVENSEG2_DP_Pin|SEVENSEG3_A_Pin|SEVENSEG3_B_Pin
                          |SEVENSEG3_C_Pin|SEVENSEG3_D_Pin|SEVENSEG3_E_Pin|SEVENSEG3_F_Pin
                          |SEVENSEG3_G_Pin|SEVENSEG3_DP_Pin|SEVENSEG2_A_Pin|SEVENSEG2_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN5_Pin BTN6_Pin BTN7_Pin BTN0_Pin
                           BTN1_Pin BTN2_Pin BTN3_Pin BTN4_Pin */
  GPIO_InitStruct.Pin = BTN5_Pin|BTN6_Pin|BTN7_Pin|BTN0_Pin
                          |BTN1_Pin|BTN2_Pin|BTN3_Pin|BTN4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : SW0_Pin SW1_Pin SW2_Pin SW3_Pin
                           SW4_Pin SW5_Pin SW6_Pin SW7_Pin */
  GPIO_InitStruct.Pin = SW0_Pin|SW1_Pin|SW2_Pin|SW3_Pin
                          |SW4_Pin|SW5_Pin|SW6_Pin|SW7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LED0_Pin LED1_Pin LED2_Pin LED10_Pin
                           LED11_Pin LED12_Pin LED13_Pin LED14_Pin
                           LED15_Pin LED5_Pin LED6_Pin LED7_Pin
                           LED8_Pin LED9_Pin */
  GPIO_InitStruct.Pin = LED0_Pin|LED1_Pin|LED2_Pin|LED10_Pin
                          |LED11_Pin|LED12_Pin|LED13_Pin|LED14_Pin
                          |LED15_Pin|LED5_Pin|LED6_Pin|LED7_Pin
                          |LED8_Pin|LED9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : SEVENSEG1_A_Pin SEVENSEG1_B_Pin SEVENSEG1_C_Pin SEVENSEG1_D_Pin
                           SEVENSEG1_E_Pin SEVENSEG1_F_Pin SEVENSEG1_G_Pin SEVENSEG1_DP_Pin
                           SEVENSEG0_A_Pin SEVENSEG0_B_Pin SEVENSEG0_C_Pin SEVENSEG0_D_Pin
                           SEVENSEG0_E_Pin SEVENSEG0_F_Pin SEVENSEG0_G_Pin SEVENSEG0_DP_Pin */
  GPIO_InitStruct.Pin = SEVENSEG1_A_Pin|SEVENSEG1_B_Pin|SEVENSEG1_C_Pin|SEVENSEG1_D_Pin
                          |SEVENSEG1_E_Pin|SEVENSEG1_F_Pin|SEVENSEG1_G_Pin|SEVENSEG1_DP_Pin
                          |SEVENSEG0_A_Pin|SEVENSEG0_B_Pin|SEVENSEG0_C_Pin|SEVENSEG0_D_Pin
                          |SEVENSEG0_E_Pin|SEVENSEG0_F_Pin|SEVENSEG0_G_Pin|SEVENSEG0_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (rx_head == 0 && rx_byte == 0) {
    __HAL_UNLOCK(&huart1);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    return;
  }
  rx_buffer[rx_head] = rx_byte;
  rx_head = (rx_head + 1) % RX_BUFFER_SIZE;
  __HAL_UNLOCK(&huart1);
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
