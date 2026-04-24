/**
 * @file app.c
 * @author Wu TongXing (Hiwonder)
 * @version 0.1
 * @date 2023-09-21
 * @copyright Copyright (c) 2023
 * @brief 总线舵机速度控制
 */

#include "cmsis_os2.h"
#include "lwmem_porting.h"
#include "global.h"
#include "serial_servo.h"


// 声明外部变量 总线舵机控制器
extern SerialServoControllerTypeDef serial_servo_controller;

// 总线舵机初始化
void serial_servo_init(void);

/* 用户入口函数 */
void app_task_entry(void *argument)
{
	uint32_t broadcast_id = 0xFE; //这里为广播ID，不可更改
	int ret = 0;
	uint8_t ret_servo_id = 5;
	uint32_t run_time = 1000;
	
	/* 串口舵机控制初始化 */
	serial_servo_init();

	//若知道舵机的ID，可以直接设置舵机ID，可以跳过读取ID步骤
	while(1)
	{
		//读取舵机ID，只能连接一个舵机，否则会有总线冲突
		ret = serial_servo_read_id(&serial_servo_controller , broadcast_id , &ret_servo_id);
		if(ret == 0)
		{
			printf("servo new id is %d\r\n",ret_servo_id);
			break;
		}else{
			printf("read new id fail, again\r\b");
		}
		osDelay(100);
	}


	/* 通过控制舵机的运动时间，来控制舵机的运动速度 */
	for( run_time = 4000 ; run_time >= 2000 ; run_time -= 1000)
	{
		printf("servo run duration %d ms\r\n",run_time);
		//控制舵机运动到 0 位置
		serial_servo_set_position(&serial_servo_controller , ret_servo_id , 0 , run_time);
		osDelay(run_time); //等待运动完成
		
		//控制舵机运动到 1000 位置
		serial_servo_set_position(&serial_servo_controller , ret_servo_id , 1000 , run_time);
		osDelay(5000); //等待运动完成
		printf("over\r\n");
	}



	// 循环  : RTOS任务中的循环，必须要有osDelay或者其他系统阻塞函数，否则会导致系统异常
    for(;;) 
	{
		osDelay(300);
	}
	
}
