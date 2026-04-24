/**
 * @file app.c
 * @author Wu TongXing (Hiwonder)
 * @version 0.1
 * @date 2023-09-21
 * @copyright Copyright (c) 2023
 * @brief 读取总线舵机的 ID、位置、偏差、限位、电压阈值、电压、过温阈值、温度、是否上电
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
	uint8_t ret_servo_id = 0;
	uint32_t servo_id_new = 0;
	
	/* 串口舵机控制初始化 */
	serial_servo_init();

	while(1)
	{
		//读取舵机ID，只能连接一个舵机，否则会有总线冲突
		ret = serial_servo_read_id(&serial_servo_controller , broadcast_id , &ret_servo_id);
		if(ret == 0)
		{
			printf("servo old id is %d\r\n",ret_servo_id);
			//控制舵机运动到 0 位置
			serial_servo_set_position(&serial_servo_controller , ret_servo_id , 0 , 1000);
			osDelay(1000); //等待运动完成
			break;
		}else{
			printf("read old id fail, again\r\b");
		}
		osDelay(100);
	}

	servo_id_new = 0x05;
	//设置舵机ID
	serial_servo_set_id(&serial_servo_controller , ret_servo_id , servo_id_new);
	printf("set servo new id is %d\r\n",servo_id_new);

	ret_servo_id = 0;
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

	//判断是否设置成功
	if(ret_servo_id == servo_id_new)
	{
		printf("set servo id is success\r\n");
		//若设置成功，则可以用新的ID号控制舵机运动
		serial_servo_set_position(&serial_servo_controller , servo_id_new , 500 , 1000);
		osDelay(1000); //等待运动完成
	}else{
		printf("set servo id is fail\r\n");
	}

	
	// 循环  : RTOS任务中的循环，必须要有osDelay或者其他系统阻塞函数，否则会导致系统异常
    for(;;) 
	{
		osDelay(300);
	}
	
}
