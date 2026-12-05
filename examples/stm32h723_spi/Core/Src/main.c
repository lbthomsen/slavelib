/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 Lars Boegild Thomsen <lbthomsen@gmail.com>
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>

#include "slave.h"
#include "slave_spi.h"
#include "slave_port_spi.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define TEST_PERIOD_MS  2000

/*
 * DMA memory. DMA1/2 cannot reach DTCM, where the linker puts all
 * variables. RAM_D1 (AXI SRAM, 0x24000000) is not used by the linker
 * script, so DMA buffers are placed there by address:
 *   0x24000000  master tx  (FRAME_DMA_SIZE)
 *   0x24000200  master rx  (FRAME_DMA_SIZE)
 *   0x24000400  slave port (slave_port_spi_t, buffers inside)
 * RAM_D1 is cacheable; the master and the port do the cache maintenance.
 */
#define FRAME_DMA_RAM   0x24000000UL
#define FRAME_DMA_SIZE  512u        /* per buffer, >= SLAVE_PORT_SPI_BUF */
#define SLAVE_PORT_RAM  (FRAME_DMA_RAM + 2u * FRAME_DMA_SIZE)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

RNG_HandleTypeDef hrng;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi4;
DMA_HandleTypeDef hdma_spi1_rx;
DMA_HandleTypeDef hdma_spi1_tx;
DMA_HandleTypeDef hdma_spi4_rx;
DMA_HandleTypeDef hdma_spi4_tx;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* Register map variables (SPI4 slave) */
static const uint8_t reg_who_am_i = 0x5a;
static uint16_t reg_version = 0x0102;
static uint8_t reg_ctrl;
static uint32_t reg_le32;
static uint32_t reg_be32;
static uint8_t reg_memory[256];

static volatile uint32_t ctrl_writes;
static volatile uint32_t memory_writes;
static volatile uint16_t memory_write_off, memory_write_len;

static volatile uint8_t fifo_out_next; /* next byte the read fifo hands out */
static uint8_t fifo_in[16]; /* bytes written to the write fifo */
static volatile uint8_t fifo_in_count;

static uint8_t cmd_value[4];
static volatile uint32_t cmd_calls;

static slave_t slave;
static slave_spi_t slave_spi;
static slave_port_spi_t *const slave_port = (slave_port_spi_t*) SLAVE_PORT_RAM;
static uint8_t slave_shadow[8];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_RNG_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI4_Init(void);
/* USER CODE BEGIN PFP */
static void master_test(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void ctrl_written(slave_t *s, const slave_reg_t *reg, uint16_t offset, uint16_t len)
{
    ++ctrl_writes;
}

static void memory_written(slave_t *s, const slave_reg_t *reg, uint16_t offset, uint16_t len)
{
    memory_write_off = offset;
    memory_write_len = len;
    ++memory_writes;
}

static int uptime_read(slave_t *s, const slave_reg_t *reg, uint16_t offset, uint8_t *buf, uint16_t len)
{
    uint32_t now = uwTick;
    memcpy(buf, (uint8_t*) &now + offset, len);
    return 0;
}

/* read fifo: hands out an incrementing counter, one byte per read */
static int fifo_out_read(slave_t *s, const slave_reg_t *reg, uint16_t offset, uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; ++i) {
        buf[i] = fifo_out_next++;
    }
    return 0;
}

/* write fifo: collects every byte written */
static int fifo_in_write(slave_t *s, const slave_reg_t *reg, uint16_t offset, const uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len && fifo_in_count < sizeof(fifo_in); ++i) {
        fifo_in[fifo_in_count++] = buf[i];
    }
    return 0;
}

/* write only command register */
static int cmd_write(slave_t *s, const slave_reg_t *reg, uint16_t offset, const uint8_t *buf, uint16_t len)
{
    memcpy(&cmd_value[offset], buf, len);
    ++cmd_calls;
    return 0;
}

static const slave_reg_t slave_map[] = {
SLAVE_REG_VAR(0x0000, reg_who_am_i, SLAVE_RO),
SLAVE_REG_VAR(0x0001, reg_version, SLAVE_RO | SLAVE_BE),
SLAVE_REG_VAR_NOTIFY(0x0010, reg_ctrl, SLAVE_RW, ctrl_written),
SLAVE_REG_FN(0x0020, 4, uptime_read, NULL, SLAVE_RO),
SLAVE_REG_FN(0x0030, 1, fifo_out_read, NULL, SLAVE_RO | SLAVE_NOINC),
SLAVE_REG_FN(0x0040, 1, NULL, fifo_in_write, SLAVE_WO | SLAVE_NOINC),
SLAVE_REG_FN(0x0050, 4, NULL, cmd_write, SLAVE_WO),
SLAVE_REG_VAR(0x0060, reg_le32, SLAVE_RW),
SLAVE_REG_VAR(0x0064, reg_be32, SLAVE_RW | SLAVE_BE),
SLAVE_REG_MEM(0x1000, reg_memory, SLAVE_RW, memory_written),
};

static const slave_config_t slave_config = {
        .regs = slave_map,
        .reg_count = sizeof(slave_map) / sizeof(slave_map[0]),
        .addr_width = 2,
        .fill = 0xff,
        .shadow = slave_shadow,
        .shadow_size = sizeof(slave_shadow),
        .lock = slave_port_spi_lock,
        .unlock = slave_port_spi_unlock,
        .ctx = (void*) SLAVE_PORT_RAM,
};

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MPU Configuration--------------------------------------------------------*/
    MPU_Config();

    /* Enable the CPU Cache */

    /* Enable I-Cache---------------------------------------------------------*/
    SCB_EnableICache();

    /* Enable D-Cache---------------------------------------------------------*/
    SCB_EnableDCache();

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();

    /* Configure the peripherals common clocks */
    PeriphCommonClock_Config();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_RNG_Init();
    MX_USART1_UART_Init();
    MX_SPI1_Init();
    MX_SPI4_Init();
    /* USER CODE BEGIN 2 */

    printf("slavelib spi example\n");

    slave_status_t status = slave_init(&slave, &slave_config);
    if (status != SLAVE_OK) {
        printf("slave_init failed: %d\n", status);
        Error_Handler();
    }
    slave_spi_init(&slave_spi, &slave);
    if (slave_port_spi_start(slave_port, &hspi4, SPI4_SS_GPIO_Port, SPI4_SS_Pin, &slave_spi) != HAL_OK) {
        printf("slave_port_spi_start failed\n");
        Error_Handler();
    }

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */

    uint32_t now = 0, loop_count = 0, next_blink = 500, next_tick = 1000, next_test = TEST_PERIOD_MS;

    while (1) {

        now = uwTick;

        if (now >= next_blink) {
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
            next_blink = now + 500;
        }

        if (now >= next_tick) {

            printf("Tick %lu (loop = %lu)\n", now / 1000, loop_count);

            loop_count = 0;
            next_tick = now + 1000;
        }

        if (now >= next_test) {
            master_test();
            next_test = now + TEST_PERIOD_MS;
        }

        ++loop_count;
        /* USER CODE END WHILE */

        /* USER CODE BEGIN 3 */
    }
    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
    RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

    /** Supply configuration update enable
     */
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

    /** Configure the main internal regulator output voltage
     */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {
    }

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 1;
    RCC_OscInitStruct.PLL.PLLN = 34;
    RCC_OscInitStruct.PLL.PLLP = 1;
    RCC_OscInitStruct.PLL.PLLQ = 3;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 3072;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
            {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
            | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
            | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
            {
        Error_Handler();
    }
}

/**
 * @brief Peripherals Common Clock Configuration
 * @retval None
 */
void PeriphCommonClock_Config(void)
{
    RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = { 0 };

    /** Initializes the peripherals clock
     */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SPI1 | RCC_PERIPHCLK_SPI4;
    PeriphClkInitStruct.PLL2.PLL2M = 16;
    PeriphClkInitStruct.PLL2.PLL2N = 256;
    PeriphClkInitStruct.PLL2.PLL2P = 2;
    PeriphClkInitStruct.PLL2.PLL2Q = 2;
    PeriphClkInitStruct.PLL2.PLL2R = 2;
    PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_0;
    PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
    PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
    PeriphClkInitStruct.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL2;
    PeriphClkInitStruct.Spi45ClockSelection = RCC_SPI45CLKSOURCE_PLL2;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
            {
        Error_Handler();
    }
}

/**
 * @brief RNG Initialization Function
 * @param None
 * @retval None
 */
static void MX_RNG_Init(void)
{

    /* USER CODE BEGIN RNG_Init 0 */

    /* USER CODE END RNG_Init 0 */

    /* USER CODE BEGIN RNG_Init 1 */

    /* USER CODE END RNG_Init 1 */
    hrng.Instance = RNG;
    hrng.Init.ClockErrorDetection = RNG_CED_ENABLE;
    if (HAL_RNG_Init(&hrng) != HAL_OK)
            {
        Error_Handler();
    }
    /* USER CODE BEGIN RNG_Init 2 */

    /* USER CODE END RNG_Init 2 */

}

/**
 * @brief SPI1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI1_Init(void)
{

    /* USER CODE BEGIN SPI1_Init 0 */

    /* USER CODE END SPI1_Init 0 */

    /* USER CODE BEGIN SPI1_Init 1 */

    /* USER CODE END SPI1_Init 1 */
    /* SPI1 parameter configuration*/
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 0x0;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
    hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
    hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
    hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
    hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
    hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
    hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK)
            {
        Error_Handler();
    }
    /* USER CODE BEGIN SPI1_Init 2 */

    /* USER CODE END SPI1_Init 2 */

}

/**
 * @brief SPI4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI4_Init(void)
{

    /* USER CODE BEGIN SPI4_Init 0 */

    /* USER CODE END SPI4_Init 0 */

    /* USER CODE BEGIN SPI4_Init 1 */

    /* USER CODE END SPI4_Init 1 */
    /* SPI4 parameter configuration*/
    hspi4.Instance = SPI4;
    hspi4.Init.Mode = SPI_MODE_SLAVE;
    hspi4.Init.Direction = SPI_DIRECTION_2LINES;
    hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi4.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi4.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi4.Init.NSS = SPI_NSS_SOFT;
    hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi4.Init.CRCPolynomial = 0x0;
    hspi4.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    hspi4.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
    hspi4.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    hspi4.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi4.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi4.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
    hspi4.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
    hspi4.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
    hspi4.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
    hspi4.Init.IOSwap = SPI_IO_SWAP_DISABLE;
    if (HAL_SPI_Init(&hspi4) != HAL_OK)
            {
        Error_Handler();
    }
    /* USER CODE BEGIN SPI4_Init 2 */

    /* USER CODE END SPI4_Init 2 */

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
    huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart1) != HAL_OK)
            {
        Error_Handler();
    }
    if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
            {
        Error_Handler();
    }
    if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
            {
        Error_Handler();
    }
    if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
            {
        Error_Handler();
    }
    /* USER CODE BEGIN USART1_Init 2 */

    /* USER CODE END USART1_Init 2 */

}

/**
 * Enable DMA controller clock
 */
static void MX_DMA_Init(void)
{

    /* DMA controller clock enable */
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* DMA interrupt init */
    /* DMA1_Stream0_IRQn interrupt configuration */
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    /* DMA1_Stream1_IRQn interrupt configuration */
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    /* DMA1_Stream2_IRQn interrupt configuration */
    HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
    /* DMA1_Stream3_IRQn interrupt configuration */
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = { 0 };
    /* USER CODE BEGIN MX_GPIO_Init_1 */

    /* USER CODE END MX_GPIO_Init_1 */

    /* GPIO Ports Clock Enable */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

    /*Configure GPIO pin Output Level */
    HAL_GPIO_WritePin(SPI1_SS_GPIO_Port, SPI1_SS_Pin, GPIO_PIN_SET);

    /*Configure GPIO pin : LED_Pin */
    GPIO_InitStruct.Pin = LED_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

    /*Configure GPIO pin : SPI1_SS_Pin */
    GPIO_InitStruct.Pin = SPI1_SS_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SPI1_SS_GPIO_Port, &GPIO_InitStruct);

    /*Configure GPIO pin : SPI4_SS_Pin */
    GPIO_InitStruct.Pin = SPI4_SS_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(SPI4_SS_GPIO_Port, &GPIO_InitStruct);

    /* EXTI interrupt init*/
    HAL_NVIC_SetPriority(SPI4_SS_EXTI_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(SPI4_SS_EXTI_IRQn);

    /* USER CODE BEGIN MX_GPIO_Init_2 */
    /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// Send printf to uart1
int __io_putchar(int ch) {
    if (ch == '\n') {
        HAL_UART_Transmit(&huart1, (uint8_t*) "\r", 1, HAL_MAX_DELAY);
    }
    if (HAL_UART_Transmit(&huart1, (uint8_t*) &ch, 1, HAL_MAX_DELAY) != HAL_OK) {
        return -1;
    }
    return ch;
}

/*
 * SPI1 as master, talking to the SPI4 slave through the wire loop.
 * SS is a GPIO (PA4). Frames: see slave_spi.h.
 *
 * The master uses DMA so SCK runs continuously at the set rate, like an
 * external master would. With a polled master on the same core, SCK
 * pauses whenever the slave interrupt holds up the CPU, which hides how
 * fast the slave really is.
 *
 * The buffers are in RAM_D1 (see FRAME_DMA_RAM). With the D-cache on, tx
 * is cleaned before and rx invalidated around the DMA. Both buffers start
 * on a cache line (32 bytes) and the maintained size is rounded up to
 * whole lines.
 */
#define CACHE_LINE      32u
static uint8_t *const frame_tx = (uint8_t*) FRAME_DMA_RAM;
static uint8_t *const frame_rx = (uint8_t*) (FRAME_DMA_RAM + FRAME_DMA_SIZE);

static HAL_StatusTypeDef spi_frame(uint16_t n)
{
    HAL_StatusTypeDef status;
    uint32_t start = uwTick;
    int32_t lines = (int32_t) ((n + CACHE_LINE - 1u) & ~(CACHE_LINE - 1u));

    SCB_CleanDCache_by_Addr((uint32_t*) frame_tx, lines);
    SCB_InvalidateDCache_by_Addr((uint32_t*) frame_rx, lines);

    HAL_GPIO_WritePin(SPI1_SS_GPIO_Port, SPI1_SS_Pin, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive_DMA(&hspi1, frame_tx, frame_rx, n);
    if (status == HAL_OK) {
        while (hspi1.State != HAL_SPI_STATE_READY) {
            if (uwTick - start > 100) {
                HAL_SPI_Abort(&hspi1);
                status = HAL_TIMEOUT;
                break;
            }
        }
        if (status == HAL_OK && hspi1.ErrorCode != HAL_SPI_ERROR_NONE) {
            status = HAL_ERROR;
        }
    }
    HAL_GPIO_WritePin(SPI1_SS_GPIO_Port, SPI1_SS_Pin, GPIO_PIN_SET);
    SCB_InvalidateDCache_by_Addr((uint32_t*) frame_rx, lines);

    /*
     * SS high time: long enough for the slave's EXTI to be taken. Master
     * and slave share this core, so once the slave interrupt runs it
     * finishes before the master continues.
     */
    for (volatile int i = 0; i < 100; ++i) {
    }
    return status;
}

static HAL_StatusTypeDef mem_write(uint16_t reg, const uint8_t *buf, uint16_t len)
{
    frame_tx[0] = SLAVE_SPI_CMD_WRITE;
    frame_tx[1] = (uint8_t) (reg >> 8);
    frame_tx[2] = (uint8_t) reg;
    memcpy(&frame_tx[3], buf, len);
    return spi_frame((uint16_t) (len + 3));
}

/* read = request frame + data frame */
static HAL_StatusTypeDef mem_read(uint16_t reg, uint8_t *buf, uint16_t len)
{
    frame_tx[0] = SLAVE_SPI_CMD_READ;
    frame_tx[1] = (uint8_t) (reg >> 8);
    frame_tx[2] = (uint8_t) reg;
    frame_tx[3] = (uint8_t) (len >> 8);
    frame_tx[4] = (uint8_t) len;
    if (spi_frame(5) != HAL_OK) {
        return HAL_ERROR;
    }
    memset(frame_tx, 0x00, len); /* nop */
    if (spi_frame(len) != HAL_OK) {
        return HAL_ERROR;
    }
    memcpy(buf, frame_rx, len);
    return HAL_OK;
}

/* request len bytes but clock only n of them */
static HAL_StatusTypeDef short_read(uint16_t reg, uint8_t *buf, uint16_t len, uint16_t n)
{
    frame_tx[0] = SLAVE_SPI_CMD_READ;
    frame_tx[1] = (uint8_t) (reg >> 8);
    frame_tx[2] = (uint8_t) reg;
    frame_tx[3] = (uint8_t) (len >> 8);
    frame_tx[4] = (uint8_t) len;
    if (spi_frame(5) != HAL_OK) {
        return HAL_ERROR;
    }
    memset(frame_tx, 0x00, n);
    if (spi_frame(n) != HAL_OK) {
        return HAL_ERROR;
    }
    memcpy(buf, frame_rx, n);
    return HAL_OK;
}

static void random_fill(uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i += 4) {
        uint32_t r;
        HAL_RNG_GenerateRandomNumber(&hrng, &r);
        memcpy(&buf[i], &r, len - i < 4 ? len - i : 4);
    }
}

static const char *test_name;
static bool test_ok;

#define EXPECT(c) do { \
    if (!(c)) { \
        printf("  %s: line %d: %s\n", test_name, __LINE__, #c); \
        test_ok = false; \
    } \
} while (0)

#define EXPECT_HAL(x) EXPECT((x) == HAL_OK)

static void test_id_burst(void)
{
    uint8_t buf[3] = { 0 };
    EXPECT_HAL(mem_read(0x0000, buf, 3));
    EXPECT(buf[0] == 0x5a && buf[1] == 0x01 && buf[2] == 0x02);
}

static void test_short_read(void)
{
    /* fifo: the byte prepared but not clocked out must not be lost */
    uint8_t a = 0, b = 0;
    EXPECT_HAL(short_read(0x0030, &a, 2, 1));
    EXPECT_HAL(mem_read(0x0030, &b, 1));
    EXPECT((uint8_t ) (b - a) == 1);
}

static void test_ctrl(void)
{
    static uint8_t value;
    uint32_t writes = ctrl_writes;
    uint8_t buf = ++value;

    EXPECT_HAL(mem_write(0x0010, &buf, 1));
    EXPECT(reg_ctrl == value);
    EXPECT(ctrl_writes == writes + 1);
    buf = 0;
    EXPECT_HAL(mem_read(0x0010, &buf, 1));
    EXPECT(buf == value);
}

static void test_uptime(void)
{
    uint32_t t1 = 0, t2 = 0;
    EXPECT_HAL(mem_read(0x0020, (uint8_t* ) &t1, 4));
    HAL_Delay(2);
    EXPECT_HAL(mem_read(0x0020, (uint8_t* ) &t2, 4));
    EXPECT(t2 >= t1 + 2 && t2 <= uwTick);
}

static void test_fifo_read(void)
{
    /* consecutive reads must not lose or repeat bytes */
    uint8_t a[3] = { 0 }, b[4] = { 0 };
    EXPECT_HAL(mem_read(0x0030, a, 3));
    EXPECT_HAL(mem_read(0x0030, b, 4));
    EXPECT((uint8_t ) (a[1] - a[0]) == 1 && (uint8_t ) (a[2] - a[1]) == 1);
    EXPECT((uint8_t ) (b[0] - a[2]) == 1);
    EXPECT((uint8_t ) (b[3] - b[0]) == 3);
}

static void test_fifo_write(void)
{
    uint8_t data[5];
    random_fill(data, sizeof(data));
    fifo_in_count = 0;
    EXPECT_HAL(mem_write(0x0040, data, sizeof(data)));
    EXPECT(fifo_in_count == sizeof(data));
    EXPECT(memcmp(fifo_in, data, sizeof(data)) == 0);
}

static void test_cmd(void)
{
    uint8_t data[4];
    uint32_t calls = cmd_calls;
    random_fill(data, sizeof(data));
    EXPECT_HAL(mem_write(0x0050, data, sizeof(data)));
    EXPECT(cmd_calls == calls + 1);
    EXPECT(memcmp(cmd_value, data, sizeof(data)) == 0);
}

static void test_le32(void)
{
    uint8_t data[4] = { 0x11, 0x22, 0x33, 0x44 }, buf[4] = { 0 };
    EXPECT_HAL(mem_write(0x0060, data, 4));
    EXPECT(reg_le32 == 0x44332211);
    EXPECT_HAL(mem_read(0x0060, buf, 4));
    EXPECT(memcmp(buf, data, 4) == 0);
}

static void test_be32(void)
{
    uint8_t data[4] = { 0x11, 0x22, 0x33, 0x44 }, buf[4] = { 0 };
    EXPECT_HAL(mem_write(0x0064, data, 4));
    EXPECT(reg_be32 == 0x11223344);
    EXPECT_HAL(mem_read(0x0064, buf, 4));
    EXPECT(memcmp(buf, data, 4) == 0);
}

static void test_partial(void)
{
    uint8_t b = 0xaa;
    reg_le32 = 0x44332211;
    reg_be32 = 0x11223344;
    EXPECT_HAL(mem_write(0x0062, &b, 1));
    EXPECT(reg_le32 == 0x44aa2211);
    EXPECT_HAL(mem_write(0x0065, &b, 1));
    EXPECT(reg_be32 == 0x11aa3344);
}

static void test_cross_write(void)
{
    /* one burst across both 32 bit registers */
    uint8_t data[8] = { 1, 2, 3, 4, 5, 6, 7, 8 }, buf[8] = { 0 };
    EXPECT_HAL(mem_write(0x0060, data, 8));
    EXPECT(reg_le32 == 0x04030201 && reg_be32 == 0x05060708);
    EXPECT_HAL(mem_read(0x0060, buf, 8));
    EXPECT(memcmp(buf, data, 8) == 0);
}

static void test_memory_block(void)
{
    static uint8_t run;
    uint8_t data[32], buf[32] = { 0 };
    uint16_t offset = (uint16_t) ((++run * 7) % (sizeof(reg_memory) - sizeof(data)));
    uint32_t writes = memory_writes;

    random_fill(data, sizeof(data));
    EXPECT_HAL(mem_write(0x1000 + offset, data, sizeof(data)));
    EXPECT(memory_writes == writes + 1);
    EXPECT(memory_write_off == offset && memory_write_len == sizeof(data));
    EXPECT(memcmp(&reg_memory[offset], data, sizeof(data)) == 0);
    EXPECT_HAL(mem_read(0x1000 + offset, buf, sizeof(buf)));
    EXPECT(memcmp(buf, data, sizeof(data)) == 0);
}

static void test_memory_full(void)
{
    static uint8_t data[256], buf[256];
    random_fill(data, sizeof(data));
    memset(buf, 0, sizeof(buf));
    EXPECT_HAL(mem_write(0x1000, data, sizeof(data)));
    EXPECT(memory_write_off == 0 && memory_write_len == sizeof(data));
    EXPECT_HAL(mem_read(0x1000, buf, sizeof(buf)));
    EXPECT(memcmp(buf, data, sizeof(data)) == 0);
}

static void test_memory_end(void)
{
    /* reading past the end of the region gives fill */
    uint8_t buf[4] = { 0 };
    reg_memory[254] = 0x12;
    reg_memory[255] = 0x34;
    EXPECT_HAL(mem_read(0x10fe, buf, 4));
    EXPECT(buf[0] == 0x12 && buf[1] == 0x34 && buf[2] == 0xff && buf[3] == 0xff);
}

static void test_gap(void)
{
    uint8_t buf[2] = { 0 };
    EXPECT_HAL(mem_read(0x0003, buf, 2));
    EXPECT(buf[0] == 0xff && buf[1] == 0xff);
}

static void test_ro_write(void)
{
    uint8_t b = 0x00;
    uint32_t errors = slave_errors(&slave);
    EXPECT_HAL(mem_write(0x0000, &b, 1));
    EXPECT(slave_errors(&slave) > errors);
    EXPECT_HAL(mem_read(0x0000, &b, 1));
    EXPECT(b == 0x5a);
}

static void test_wo_read(void)
{
    uint8_t buf[2] = { 0 };
    uint32_t errors = slave_errors(&slave);
    EXPECT_HAL(mem_read(0x0050, buf, 2));
    EXPECT(buf[0] == 0xff && buf[1] == 0xff);
    EXPECT(slave_errors(&slave) > errors);
}

static const struct {
    const char *name;
    void (*fn)(void);
    bool expect_errors; /* negative test: slave error count goes up */
} tests[] = {
        { "id_burst", test_id_burst, false },
        { "short_read", test_short_read, false },
        { "ctrl", test_ctrl, false },
        { "uptime", test_uptime, false },
        { "fifo_read", test_fifo_read, false },
        { "fifo_write", test_fifo_write, false },
        { "cmd", test_cmd, false },
        { "le32", test_le32, false },
        { "be32", test_be32, false },
        { "partial", test_partial, false },
        { "cross_write", test_cross_write, false },
        { "memory_block", test_memory_block, false },
        { "memory_full", test_memory_full, false },
        { "memory_end", test_memory_end, false },
        { "gap", test_gap, false },
        { "ro_write", test_ro_write, true },
        { "wo_read", test_wo_read, true },
};

static void master_test(void)
{
    static uint32_t run, total_failed;
    unsigned passed = 0, count = sizeof(tests) / sizeof(tests[0]);
    uint8_t b;

    ++run;
    HAL_StatusTypeDef st = mem_read(0x0000, &b, 1);
    if (st != HAL_OK || b != 0x5a) {
        printf("run %lu: no answer from slave (status %d, got 0x%02x)\n", run, st, b);
        return;
    }

    uint32_t start = uwTick;
    for (unsigned i = 0; i < count; ++i) {
        uint32_t errors = slave_errors(&slave);
        test_name = tests[i].name;
        test_ok = true;
        tests[i].fn();
        if (!tests[i].expect_errors && slave_errors(&slave) != errors) {
            printf("  %s: unexpected slave errors (%lu)\n", test_name, slave_errors(&slave) - errors);
            test_ok = false;
        }
        if (test_ok) {
            ++passed;
        }
    }
    total_failed += count - passed;

    printf("run %lu: %u/%u passed in %lu ms (failed total %lu)\n",
            run, passed, count, uwTick - start, total_failed);
}

/*
 * HAL callbacks. Calls for the slave port are forwarded to it (return
 * true = handled). Other pins / SPI peripherals could be handled below.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (slave_port_spi_exti(GPIO_Pin)) {
        return;
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (slave_port_spi_txrx_cplt(hspi)) {
        return;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (slave_port_spi_error(hspi)) {
        return;
    }
}

/* USER CODE END 4 */

/* MPU Configuration */

void MPU_Config(void)
{
    MPU_Region_InitTypeDef MPU_InitStruct = { 0 };

    /* Disables the MPU */
    HAL_MPU_Disable();

    /** Initializes and configures the Region and the memory to be protected
     */
    MPU_InitStruct.Enable = MPU_REGION_ENABLE;
    MPU_InitStruct.Number = MPU_REGION_NUMBER0;
    MPU_InitStruct.BaseAddress = 0x0;
    MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
    MPU_InitStruct.SubRegionDisable = 0x87;
    MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
    MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
    MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

    HAL_MPU_ConfigRegion(&MPU_InitStruct);
    /* Enables the MPU */
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
#ifdef USE_FULL_ASSERT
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
