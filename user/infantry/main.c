#define __HANDLE_GLOBALS

#include "config.h"
#include "macro.h"
#include "handle.h"
#include "FreeRTOS.h"
#include "task.h"
#include "tasks.h"
#include "UART.h"
#include "DBUS.h"
#include "Chassis.h"
#include "CAN.h"
#include "Motor.h"      /* [新增] 电机速度环 */
#include "GPIO.h"
#include "Tick.h"       /* [新增] 1 ms 时基 */

#define LED_NUM 8

int main(void)
{
	float vx, vy, vw, v[4];

	DBUS_INIT();
	Chassis_INIT(&ChassisDATA);
	CAN_INIT();
	GPIO_INIT();
	USART_INIT();
	USART_Puts("BOOT OK\r\n");   /* [新增] 上电横幅：VOFA 里看到它说明固件+接线+TTL 都通 */
	Motor_INIT();
	Tick_Init();        /* [新增] 1 ms SysTick */
	      

	while (1)
	{
		DBUS_GetVelocity(&vx, &vy, &vw);          /* 摇杆 → 底盘速度（断联保护、斜推限幅） */
		Chassis_UPDATE(&ChassisDATA, vx, vy, vw); /* 写入底盘结构体 */
		Chassis_Solve_Speed(&ChassisDATA, v);     /* 麦轮逆解 → 四轮线速度 m/s */
		Motor_Set_Speed(v);                       /* 线速度 → rpm → PID → CAN */
		Motor_Debug();                            /* 调试串口（115200） */
		Tick_ms(1);                               /* 固定 1 ms 控制周期 */
	}
}
