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
	int16_t position = 0;
	int8_t deviation = 0;
	uint16_t angle_limit[2] = {0,0};
	uint16_t vin_limit[2] = {0,0};
	uint16_t vin = 0;
	uint8_t temp_limit = 0;
	uint8_t temp = 0;
	uint8_t load_unload = 0;
	
	/* 串口舵机控制初始化 */
	serial_servo_init();

	while(1)
	{
		//读取舵机ID，只能连接一个舵机，否则会有总线冲突
		ret = serial_servo_read_id(&serial_servo_controller , broadcast_id , &ret_servo_id);
		if(ret == 0)
		{
			printf("servo id is %d\r\n",ret_servo_id);
			break;
		}else{
			printf("read id fail, again\r\b");
		}
		osDelay(100);
	}
	
	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 0 , 1000);
	osDelay(1100);
	
	


	while(1)
	{
		//读取舵机偏差值
		ret = serial_servo_read_deviation(&serial_servo_controller , ret_servo_id , &deviation);
		if(ret == 0)
		{
			printf("servo deviation is %d\r\n",deviation);
			break;
		}else{
			printf("read deviation fail, again\r\n");
		}
		osDelay(100);
	}

	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 1000 , 1000);
	osDelay(1100);


	while(1)
	{
		//读取舵机角度限位
		ret = serial_servo_read_angle_limit(&serial_servo_controller , ret_servo_id , angle_limit);
		if(ret == 0)
		{
			printf("servo angle_limit is %d ~ %d\r\n",angle_limit[0],angle_limit[1]);
			break;
		}else{
			printf("read angle_limit fail, again\r\n");
		}
		osDelay(100);
	}

	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 0 , 1000);
	osDelay(1100);
	
	while(1)
	{
		//读取舵机电压阈值
		ret = serial_servo_read_vin_limit(&serial_servo_controller , ret_servo_id , vin_limit);
		if(ret == 0)
		{
			printf("servo vin_limit is %d ~ %d\r\n",vin_limit[0],vin_limit[1]);
			break;
		}else{
			printf("read vin_limit fail, again\r\n");
		}
		osDelay(100);
	}

	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 1000 , 1000);
	osDelay(1100);

	while(1)
	{
		//读取舵机电压
		ret = serial_servo_read_vin(&serial_servo_controller , ret_servo_id , &vin);
		if(ret == 0)
		{
			printf("servo vin is %d\r\n",vin);
			break;
		}else{
			printf("read vin fail, again\r\n");
		}
		osDelay(100);
	}

	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 0 , 1000);
	osDelay(1100);

	
	
	while(1)
	{
		//读取舵机过温阈值
		ret = serial_servo_read_temp_limit(&serial_servo_controller , ret_servo_id , &temp_limit);
		if(ret == 0)
		{
			printf("servo temp_limit is %d\r\n",temp_limit);
			break;
		}else{
			printf("read temp_limit fail, again\r\n");
		}
		osDelay(100);
	}

	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 1000 , 1000);
	osDelay(1100);

	
	
	while(1)
	{
		//读取舵机温度
		ret = serial_servo_read_temp(&serial_servo_controller , ret_servo_id , &temp);
		if(ret == 0)
		{
			printf("servo temp is %d\r\n",temp);
			break;
		}else{
			printf("read temp fail, again\r\n");
		}
		osDelay(100);
	}

	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 0 , 1000);
	osDelay(1500);


	while(1)
	{
		//读取舵机是否上电
		ret = serial_servo_read_load_unload(&serial_servo_controller , ret_servo_id , &load_unload);
		if(ret == 0)
		{
			printf("servo load_unload is %d\r\n",load_unload);
			break;
		}else{
			printf("read load_unload fail, again\r\n");
		}
		osDelay(100);
	}

	//将舵机位置设置为 520
	serial_servo_set_position(&serial_servo_controller , ret_servo_id , 520 , 1000);
	osDelay(1500);

	while(1)
	{
		//读取舵机位置
		ret = serial_servo_read_position(&serial_servo_controller , ret_servo_id , &position);
		if(ret == 0)
		{
			printf("servo position is %d\r\n",position);
			break;
		}else{
			printf("read position fail, again\r\n");
		}
		osDelay(100);
	}
	
	printf("************************************\r\n");
	printf("read servo id is %d\r\n",ret_servo_id);
	printf("servo deviation is %d\r\n",deviation);
	printf("servo angle_limit is %d ~ %d\r\n",angle_limit[0],angle_limit[1]);
	printf("servo vin_limit is %d ~ %d\r\n",vin_limit[0],vin_limit[1]);
	printf("servo vin is %d\r\n",vin);
	printf("servo temp_limit is %d\r\n",temp_limit);
	printf("servo temp is %d\r\n",temp);
	printf("servo load_unload is %d\r\n",load_unload);
	printf("servo position is %d\r\n",position);
	printf("************************************\r\n");
	
	// 循环  : RTOS任务中的循环，必须要有osDelay或者其他系统阻塞函数，否则会导致系统异常
    for(;;) 
	{
		osDelay(300);
	}
	
}
