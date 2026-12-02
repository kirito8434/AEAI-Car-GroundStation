#include "stm32f10x.h"
#include "Delay.h"       /* 模板 System/Delay 的忙等待 Delay_ms */
#include "Tick.h"        /* TIM1 毫秒时基 GetTick */
#include "Motor.h"
#include "Encoder.h"
#include "MPU6050.h"
#include "Nav.h"
#include "Radio.h"

/*
 * AEAI 嵌软终轮考核 - 小车固件
 * 主循环: 10ms 控制 + 100ms 遥测 + 指令解析 + 失联保护
 * 状态指示: PC13 板载 LED, MPU6050 初始化失败时快闪报警
 */

#define CTRL_PERIOD_MS   10
#define TLM_PERIOD_MS    100
#define LOST_TIMEOUT_MS  2000    /* 手动模式超过 2s 无指令自动停车 */

static void LED_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);   /* 灭 */
}

static void LED_Blink(uint8_t n, uint32_t on, uint32_t off)
{
    uint8_t i;
    for (i = 0; i < n; i++) {
        GPIO_ResetBits(GPIOC, GPIO_Pin_13);
        Delay_ms(on);
        GPIO_SetBits(GPIOC, GPIO_Pin_13);
        Delay_ms(off);
    }
}

int main(void)
{
    uint32_t lastCtrl = 0, lastTlm = 0;

    Tick_Init();
    LED_Init();
    Motor_Init();
    Encoder_Init();
    Nav_Init();
    Radio_Init();

    if (MPU6050_Init() != 0) {
        /* 陀螺仪没找到: LED 快闪报警, 程序停在这里 */
        while (1) LED_Blink(1, 50, 50);
    }

    /* 上电静止标定陀螺仪零偏, 期间 LED 慢闪提示不要碰小车 */
    LED_Blink(3, 100, 100);
    MPU6050_Calibrate();
    GPIO_SetBits(GPIOC, GPIO_Pin_13);

    while (1) {
        /* 指令解析: 尽快处理, 不阻塞 */
        Radio_Poll();

        /* 失联保护: 手动模式下超时无指令 -> 停车 */
        if (gCar.mode == MODE_MANUAL &&
            GetTick() - Radio_LastCmdMs() > LOST_TIMEOUT_MS) {
            Nav_Stop();
        }

        /* 10ms 控制周期 */
        if (GetTick() - lastCtrl >= CTRL_PERIOD_MS) {
            lastCtrl = GetTick();
            Nav_Update10ms();
        }

        /* 100ms 遥测回传 */
        if (GetTick() - lastTlm >= TLM_PERIOD_MS) {
            lastTlm = GetTick();
            Radio_SendTelemetry();
        }
    }
}
