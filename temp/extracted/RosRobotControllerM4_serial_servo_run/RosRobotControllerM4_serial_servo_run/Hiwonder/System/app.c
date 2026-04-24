/**
 * @file app.c
 * @author Wu TongXing (Hiwonder)
 * @version 0.1
 * @date 2023-09-21
 * @copyright Copyright (c) 2023
 * @brief 控制总线舵机简单运动 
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
	uint8_t servo_id;
	int ret = 0;
	
	/* 串口舵机控制初始化 */
	serial_servo_init();
	
	while(1)
	{
		//读取舵机ID，只能连接一个舵机，否则会有总线冲突
		ret = serial_servo_read_id(&serial_servo_controller , broadcast_id , &servo_id);
		if(ret == 0)
		{
			printf("servo id is %d\r\n",servo_id);
			break;
		}else{
			printf("read id fail, again\r\b");
		}
		osDelay(100);
	}
	

	
	// 循环  : RTOS任务中的循环，必须要有osDelay或者其他系统阻塞函数，否则会导致系统异常
    for(;;) 
	{
		// 设置位置范围值为 0~1000 ，具体请看《总线舵机通讯协议》
		serial_servo_set_position(&serial_servo_controller , servo_id, 1000, 1000); //将舵机转到位置 1000，并运动时间为1000毫秒

		osDelay(1500); //延时1500ms
		
		serial_servo_set_position(&serial_servo_controller , servo_id, 0, 1000);//将舵机转到位置0，并运动时间为1000毫秒

		osDelay(1500);//延时1500ms
		
	}
	
}
