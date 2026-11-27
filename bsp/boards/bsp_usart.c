#include "bsp_usart.h"
#include "main.h"
#include "FreeRTOS.h"
#include "message_buffer.h"

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern UART_HandleTypeDef huart6;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern DMA_HandleTypeDef hdma_usart6_tx;

enum { USART1_TELEMETRY_LINE_CAPACITY = 128 };

static StaticMessageBuffer_t telemetry_queue_storage;
static uint8_t telemetry_queue_bytes[512];
static MessageBufferHandle_t telemetry_queue;
static uint8_t telemetry_line[USART1_TELEMETRY_LINE_CAPACITY];
static size_t telemetry_line_length;
static uint8_t telemetry_discard_line;

void usart1_telemetry_irq(void)
{
    const uint32_t errors = USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE;
    uint32_t status = READ_REG(USART1->SR);
    if ((status & (USART_SR_RXNE | errors)) == 0U)
    {
        return;
    }

    /* Reading SR and then DR clears RXNE and the STM32F4 USART error flags. */
    uint8_t byte = (uint8_t)READ_REG(USART1->DR);
    if ((status & errors) != 0U)
    {
        telemetry_discard_line = 1U;
        return;
    }

    if (byte != '\n')
    {
        if (telemetry_line_length < sizeof(telemetry_line) - 1U)
        {
            telemetry_line[telemetry_line_length++] = byte;
        }
        else
        {
            telemetry_discard_line = 1U;
        }
        return;
    }

    BaseType_t wake_task = pdFALSE;
    if (telemetry_discard_line == 0U && telemetry_line_length > 0U &&
        (telemetry_line[0] == '#' ||
         (telemetry_line_length > 2U && telemetry_line[0] == 'd' && telemetry_line[1] == ':')))
    {
        telemetry_line[telemetry_line_length++] = byte;
        /* The message buffer queues a complete line or drops it when full. */
        (void)xMessageBufferSendFromISR(telemetry_queue, telemetry_line,
                                        telemetry_line_length, &wake_task);
    }
    telemetry_line_length = 0U;
    telemetry_discard_line = 0U;
    portYIELD_FROM_ISR(wake_task);
}

void usart1_telemetry_task(void const *argument)
{
    (void)argument;
    uint8_t line[USART1_TELEMETRY_LINE_CAPACITY];

    telemetry_queue = xMessageBufferCreateStatic(sizeof(telemetry_queue_bytes),
                                                   telemetry_queue_bytes,
                                                   &telemetry_queue_storage);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_ERR);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);

    for (;;)
    {
        size_t length = xMessageBufferReceive(telemetry_queue, line, sizeof(line), portMAX_DELAY);
        if (length > 0U)
        {
            (void)HAL_UART_Transmit(&huart6, line, (uint16_t)length, 50U);
        }
    }
}

void usart1_tx_dma_init(void)
{

    //enable the DMA transfer for the receiver and tramsmit request
    //使能DMA串口接收和发送
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);

    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_tx);

    while(hdma_usart1_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart1_tx);
    }

    hdma_usart1_tx.Instance->PAR = (uint32_t) & (USART1->DR);
    hdma_usart1_tx.Instance->M0AR = (uint32_t)(NULL);
    hdma_usart1_tx.Instance->NDTR = 0;


}
void usart1_tx_dma_enable(uint8_t *data, uint16_t len)
{
    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart1_tx);

    while(hdma_usart1_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart1_tx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_tx, DMA_HISR_TCIF7);

    hdma_usart1_tx.Instance->M0AR = (uint32_t)(data);
    __HAL_DMA_SET_COUNTER(&hdma_usart1_tx, len);

    __HAL_DMA_ENABLE(&hdma_usart1_tx);
}



void usart6_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{

    /* Referee data uses RX DMA; telemetry uses polling TX. */
    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAR);

    //enalbe idle interrupt
    //使能空闲中断
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);



    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart6_rx);
    
    while(hdma_usart6_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_rx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_usart6_rx, DMA_LISR_TCIF1);

    hdma_usart6_rx.Instance->PAR = (uint32_t) & (USART6->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_usart6_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    //memory buffer 2
    //内存缓冲区2
    hdma_usart6_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_usart6_rx, dma_buf_num);

    //enable double memory buffer
    //使能双缓冲区
    SET_BIT(hdma_usart6_rx.Instance->CR, DMA_SxCR_DBM);

    //enable DMA
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_usart6_rx);


    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart6_tx);

    while(hdma_usart6_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_tx);
    }

    hdma_usart6_tx.Instance->PAR = (uint32_t) & (USART6->DR);

}



void usart6_tx_dma_enable(uint8_t *data, uint16_t len)
{
    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_usart6_tx);

    while(hdma_usart6_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart6_tx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_usart6_tx, DMA_HISR_TCIF6);

    hdma_usart6_tx.Instance->M0AR = (uint32_t)(data);
    __HAL_DMA_SET_COUNTER(&hdma_usart6_tx, len);

    SET_BIT(huart6.Instance->CR3, USART_CR3_DMAT);
    __HAL_DMA_ENABLE(&hdma_usart6_tx);
}


