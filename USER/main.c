	/* main.c */
	#include "sys.h"
	#include "delay.h"

	#include "led.h"
	#include "usart.h"
	#include "encoder.h"
	#include "bsp_spi.h"
	#include "filter.h"
	#include "xv7011.h"
	#include "locator.h"
	#include "tim.h"

	#include "arm_math.h"
	#include "arm_const_structs.h"
	#include <math.h>

	static void System_Reset(void)
	{
		__set_FAULTMASK(1);
		NVIC_SystemReset();
	}

	// 主函数
	int main(void)
	{
		float lidar_snapshot_x;
		float lidar_snapshot_y;
		float lidar_snapshot_yaw;
		NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); // 设置
		delay_init(168);								// 延时函数初始化中断优先级分组2

		// LED_Init();
		// LED_ON();
		USART3_Init(115200);

		Locator_Init();

		while (1)
		{
			if (locatorResetflag == 1)
			{
				System_Reset();
			}
			if (locatorCalflag == 1) // 读10次陀螺仪数据就跑一次（1ms/1次）
			{
				Locator_Calculate(&locator);
				locatorCalflag = 0;
			}
			if (lidarPoseUpdateflag == 1)
			{
				__disable_irq();
				lidar_snapshot_x = lidar_x;
				lidar_snapshot_y = lidar_y;
				lidar_snapshot_yaw = lidar_yaw;
				lidarPoseUpdateflag = 0;
				__enable_irq();
				Locator_ApplyLidarPose(&locator, lidar_snapshot_x, lidar_snapshot_y, lidar_snapshot_yaw);
			}
			if (locatorSendflag == 1)
			{
				Locator_USART_SendData(&locator);
				locatorSendflag = 0;
			}
			if (locatorVofaSendflag == 1)
			{
				UsartPrintf(USART3, "%.3f,%.3f,%.3f,%.3f,%d,%d,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f\r\n",
						   locator.pos_x,
						   locator.pos_y,
						   locator.yaw,
						   atan2f(locator.pos_y, locator.pos_x) * 57.2957795f,
						   locator_debug.enc1_cnt,
						   locator_debug.enc2_cnt,
						   locator.dis_p,
						   locator.dis_q,
						   locator_debug.rotation_correction,
						   lidar_x,
						   lidar_y,
						   lidar_yaw);
				
				locatorVofaSendflag = 0;
			}
		}
	}
