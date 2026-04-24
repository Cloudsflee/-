/**
 * @file app.c
 * @author Wu TongXing (Hiwonder)
 * @version 0.1
 * @date 2023-09-21
 * @copyright Copyright (c) 2023
 * @brief 舵机示教
 */

#include "cmsis_os2.h"
#include "lwmem_porting.h"
#include "global.h"
#include "serial_servo.h"


// 声明外部变量 总线舵机控制器
extern SerialServoControllerTypeDef serial_servo_controller;

// 总线舵机初始化
void serial_servo_init(void);


/* 用户根据实际的舵机ID修改 */
static uint8_t servo_id = 5;

/* 用户入口函数 */
void app_task_entry(void *argument)
{
	//位置存储变量
	int16_t position;
	//运动时间
	uint32_t duration = 1000;
	
	/* 串口舵机控制初始化 */
	serial_servo_init();
	
	
	/* 若需要记录多个位置，可以按以下顺序存储位置信息 */
	
	serial_servo_set_position(&serial_servo_controller , servo_id , 500 , 1000); //回 500 位置
	osDelay(1100); //等待运动完成
	
	serial_servo_load_unload(&serial_servo_controller , servo_id , 0); //卸载动力
	osDelay(3000); //等待3s，用户扭动电机位置
	serial_servo_read_position(&serial_servo_controller , servo_id , &position); //读取电机位置
	printf("position:%d\r\n",position);
	
	serial_servo_set_position(&serial_servo_controller , servo_id , 500 , 1000); //回 500 位置
	osDelay(1100); //等待运动完成
	
	//计算舵机运动的时间
	if(position > 500)
	{
		duration = position - 500;
	}else{
		duration = 500 - position;
	}
	printf("duration:%d\r\n",duration);
	
	//控制舵机运动
	serial_servo_set_position(&serial_servo_controller , servo_id , position , duration*3);
	osDelay(duration*3 + 500); //等待运动完成
	
	printf("Reach %d position\r\n",position);
	
	
	


	// 循环  : RTOS任务中的循环，必须要有osDelay或者其他系统阻塞函数，否则会导致系统异常
    for(;;) 
	{
		osDelay(1000);
	}
	
}


