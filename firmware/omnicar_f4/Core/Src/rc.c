#include "rc.h"
#include "usart.h"
#include "stm32f4xx_hal.h"
#include<string.h>

uint8_t sbus_buf[2][18];  // DBUS双缓冲
//volatile : 告诉编译器：这个变量会被硬件（DMA）修改，不要优化掉
RC_Ctl_t rc_ctl;          // 遥控器数据结构体

// 启动DBUS接收（在main里调用）
void RC_Init(void)
{
	// 【双缓冲专用启动函数】
    HAL_DMAEx_MultiBufferStart(
        &hdma_usart3_rx,
        (uint32_t)&USART3->DR,
        (uint32_t)sbus_buf[0],
        (uint32_t)sbus_buf[1],
        18
    );

    // 打开串口→DMA
    USART3->CR3 |= USART_CR3_DMAR;

    // 打开IDLE中断
    USART3->CR1 |= USART_CR1_IDLEIE;
}

// DBUS协议解析（大疆标准）
void RemoteDataProcess(uint8_t *buf)
{
	// 空指针判断，防止程序崩溃
    if(buf == NULL)
    {
        return;
    }
		
    rc_ctl.rc.ch0 = (buf[0] | (buf[1] << 8)) & 0x07FF;
    rc_ctl.rc.ch1 = ((buf[1] >> 3) | (buf[2] << 5)) & 0x07FF;
    rc_ctl.rc.ch2 = ((buf[2] >> 6) | (buf[3] << 2) | (buf[4] << 10)) & 0x07FF;
    rc_ctl.rc.ch3 = ((buf[4] >> 1) | (buf[5] << 7)) & 0x07FF;

    rc_ctl.rc.s1 = (buf[5] >> 4) & 0x03;
    rc_ctl.rc.s2 = (buf[5] >> 6) & 0x03;

    rc_ctl.mouse.x = buf[6]  | (buf[7]  << 8);
    rc_ctl.mouse.y = buf[8]  | (buf[9]  << 8);
    rc_ctl.mouse.z = buf[10] | (buf[11] << 8);
    rc_ctl.mouse.press_l = buf[12];
    rc_ctl.mouse.press_r = buf[13];

    rc_ctl.key.v = buf[14] | (buf[15] << 8);
}