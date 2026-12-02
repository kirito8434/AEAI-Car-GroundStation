#include "Radio.h"
#include "Nav.h"
#include "Tick.h"

/*
 * 帧格式: [0xAA][0x55][LEN][TYPE][PAYLOAD...][SUM]
 *   LEN = payload 字节数
 *   SUM = (LEN + TYPE + payload 各字节) & 0xFF
 * 小端序。JDY-31 透传, 默认 9600 波特。
 */

#define RX_BUF 64
static uint8_t rxBuf[RX_BUF];
static volatile uint8_t rxHead = 0, rxTail = 0;
static uint32_t lastCmdMs = 0;
static uint8_t tlmSeq = 0;

uint32_t Radio_LastCmdMs(void) { return lastCmdMs; }

void Radio_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;            /* TX */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;           /* RX */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 9600;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART1, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t b = (uint8_t)USART_ReceiveData(USART1);
        uint8_t next = (rxHead + 1) % RX_BUF;
        if (next != rxTail) {          /* 缓冲未满才存 */
            rxBuf[rxHead] = b;
            rxHead = next;
        }
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);
    }
}

static uint8_t RxPop(uint8_t *b)
{
    if (rxHead == rxTail) return 0;
    *b = rxBuf[rxTail];
    rxTail = (rxTail + 1) % RX_BUF;
    return 1;
}

static void HandleCmd(uint8_t type, const uint8_t *pl, uint8_t len)
{
    int16_t a, b;
    switch (type) {
    case CMD_MANUAL:
        if (len >= 4) {
            a = (int16_t)(pl[0] | (pl[1] << 8));
            b = (int16_t)(pl[2] | (pl[3] << 8));
            Nav_Manual((float)a, (float)b);
        }
        break;
    case CMD_GOTO:
        if (len >= 4) {
            a = (int16_t)(pl[0] | (pl[1] << 8));
            b = (int16_t)(pl[2] | (pl[3] << 8));
            Nav_Goto((float)a, (float)b);
        }
        break;
    case CMD_STOP:
        Nav_Stop();
        break;
    case CMD_ZERO:
        Nav_Zero();
        break;
    default:
        break;
    }
    lastCmdMs = GetTick();
}

/* 帧解析状态机: 每次调用尽量把缓冲区解完 */
void Radio_Poll(void)
{
    static uint8_t state = 0;
    static uint8_t len = 0, type = 0, sum = 0, idx = 0;
    static uint8_t payload[32];
    uint8_t b;

    while (RxPop(&b)) {
        switch (state) {
        case 0: state = (b == 0xAA) ? 1 : 0; break;
        case 1: state = (b == 0x55) ? 2 : 0; break;
        case 2:
            if (b > 32) { state = 0; break; }
            len = b; sum = b; idx = 0; state = 3;
            break;
        case 3: type = b; sum += b; state = (len > 0) ? 4 : 5; break;
        case 4:
            payload[idx++] = b; sum += b;
            if (idx >= len) state = 5;
            break;
        case 5:
            if (b == (uint8_t)(sum & 0xFF)) HandleCmd(type, payload, len);
            state = 0;
            break;
        default: state = 0; break;
        }
    }
}

static void PutByte(uint8_t b)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, b);
}

static void PutI16(int16_t v, uint8_t *sum)
{
    PutByte((uint8_t)(v & 0xFF)); *sum += (uint8_t)(v & 0xFF);
    PutByte((uint8_t)(v >> 8));   *sum += (uint8_t)(v >> 8);
}

/* 遥测帧 payload(16B): seq u8 | x i16 | y i16 | heading i16(0.01deg)
 *   | speedL i16(mm/s) | speedR i16 | mode u8 | targetX i16 | targetY i16 */
void Radio_SendTelemetry(void)
{
    uint8_t sum = 0;
    uint8_t len = 16;
    PutByte(0xAA); PutByte(0x55);
    PutByte(len); sum += len;
    PutByte(TLM_STATE); sum += TLM_STATE;

    PutByte(tlmSeq++); sum += (uint8_t)(tlmSeq - 1);
    PutI16((int16_t)gCar.x, &sum);
    PutI16((int16_t)gCar.y, &sum);
    PutI16((int16_t)(gCar.heading * 100.0f), &sum);
    PutI16((int16_t)gCar.speedL, &sum);
    PutI16((int16_t)gCar.speedR, &sum);
    PutByte((uint8_t)gCar.mode); sum += (uint8_t)gCar.mode;
    PutI16((int16_t)gCar.targetX, &sum);
    PutI16((int16_t)gCar.targetY, &sum);

    PutByte(sum & 0xFF);
}
