/*
 * stm32f4xx_it.c
 * Rutinas de servicio de interrupcion del parcial. Cada una solo llama al handler del HAL,
 * que limpia las banderas del periferico y llama al callback que vive en main.c.
 * Autor: Andres Sabogal
 */

#include "stm32f4xx_hal.h"                              /* Tipos de los handles y handlers del HAL */
#include "stm32f4xx_it.h"                               /* Prototipo de SysTick_Handler */

extern TIM_HandleTypeDef htim10;                        /* Definidos en main.c */
extern TIM_HandleTypeDef htim11;                        /* Tick de 50 ms */
extern UART_HandleTypeDef huart2;                       /* Consola */
extern DMA_HandleTypeDef hdma_usart2_rx;                /* DMA1 Stream5 */
extern DMA_HandleTypeDef hdma_usart2_tx;                /* DMA1 Stream6 */
extern I2C_HandleTypeDef hi2c1;                         /* MPU-6050 + OLED */
extern DMA_HandleTypeDef hdma_i2c1_rx;                  /* DMA1 Stream0 */
extern DMA_HandleTypeDef hdma_i2c1_tx;                  /* DMA1 Stream7 */
extern DMA_HandleTypeDef hdma_spi1_tx;                  /* DMA2 Stream3 */

/* Los nombres deben coincidir con la tabla de vectores de startup_stm32f411xx.S */

void SysTick_Handler(void)                              /* Cada 1 ms */
{
    HAL_IncTick();                                      /* Base de tiempo de HAL_GetTick() y de los timeouts */
}                                                       /* Fin de la ISR */

void TIM1_UP_TIM10_IRQHandler(void)                     /* TIM10: blinky */
{
    HAL_TIM_IRQHandler(&htim10);                        /* Llama a HAL_TIM_PeriodElapsedCallback */
}                                                       /* Fin de la ISR */

void TIM1_TRG_COM_TIM11_IRQHandler(void)                /* TIM11: tick de 50 ms */
{
    HAL_TIM_IRQHandler(&htim11);                        /* Llama a HAL_TIM_PeriodElapsedCallback */
}                                                       /* Fin de la ISR */

void USART2_IRQHandler(void)                            /* USART2: IDLE, errores y fin real del envio */
{
    HAL_UART_IRQHandler(&huart2);                       /* Llama a los callbacks de la UART */
}                                                       /* Fin de la ISR */

void DMA1_Stream5_IRQHandler(void)                      /* USART2_RX: bloque lleno */
{
    HAL_DMA_IRQHandler(&hdma_usart2_rx);                /* Termina en HAL_UARTEx_RxEventCallback */
}                                                       /* Fin de la ISR */

void DMA1_Stream6_IRQHandler(void)                      /* USART2_TX */
{
    HAL_DMA_IRQHandler(&hdma_usart2_tx);                /* Deja que la USART avise el fin con TC */
}                                                       /* Fin de la ISR */

void I2C1_EV_IRQHandler(void)                           /* I2C1: cierre de las escrituras por DMA */
{
    HAL_I2C_EV_IRQHandler(&hi2c1);                      /* BTF -> STOP -> HAL_I2C_MemTxCpltCallback */
}                                                       /* Fin de la ISR */

void I2C1_ER_IRQHandler(void)                           /* I2C1: NACK, arbitraje, error de bus */
{
    HAL_I2C_ER_IRQHandler(&hi2c1);                      /* Termina en HAL_I2C_ErrorCallback */
}                                                       /* Fin de la ISR */

void DMA1_Stream0_IRQHandler(void)                      /* I2C1_RX: lectura del MPU */
{
    HAL_DMA_IRQHandler(&hdma_i2c1_rx);                  /* Termina en HAL_I2C_MemRxCpltCallback */
}                                                       /* Fin de la ISR */

void DMA1_Stream7_IRQHandler(void)                      /* I2C1_TX: cuadro de la OLED */
{
    HAL_DMA_IRQHandler(&hdma_i2c1_tx);                  /* Termina en HAL_I2C_MemTxCpltCallback */
}                                                       /* Fin de la ISR */

void DMA2_Stream3_IRQHandler(void)                      /* SPI1_TX: cinta */
{
    HAL_DMA_IRQHandler(&hdma_spi1_tx);                  /* Termina en HAL_SPI_TxCpltCallback */
}                                                       /* Fin de la ISR */

void EXTI0_IRQHandler(void)                             /* PB0: INT del MPU */
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);               /* Limpia EXTI_PR y llama a HAL_GPIO_EXTI_Callback */
}                                                       /* Fin de la ISR */
