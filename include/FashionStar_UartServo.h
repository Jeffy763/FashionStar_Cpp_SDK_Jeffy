/*
 * FashionStar总线伺服舵机 C++ SDK
 * --------------------------
 * 作者: 深圳市华馨京科技有限公司
 * 网站：https://fashionrobo.com/
 * 更新时间: 2025/12/05
 */
#ifndef _FS_UART_SERVO_H
#define _FS_UART_SERVO_H
/*--------------------------------------------------------------------------*/
/* include */
#include <iostream>
#include <stdint.h>
#include <time.h>
#include <string>
#include "FashionStar_UartServoProtocol.h"
/*--------------------------------------------------------------------------*/
/* 命名空间 */
namespace fsuservo
{
/*--------------------------------------------------------------------------*/
/* define */
#define FSUS_K_ANGLE_REAL2RAW    1
#define FSUS_B_ANGLE_REAL2RAW    0
#define FSUS_SERVO_SPEED         100.0  /* 舵机角度的默认转速 */ 
#define FSUS_ANGLE_CTL_DEADBLOCK 1.5    /* 舵机控制的死区 */ 
#define FSUS_WAIT_TIMEOUT_MS     60000  /* 等待的时间上限 ms */ 
/*--------------------------------------------------------------------------*/
class DLL_EXPORT FSUS_Servo{
public:
    /* 舵机串口通信协议对象 */
    FSUS_Protocol *protocol; 

    
/*--------------------------------------------------------------------------*/
private:

};
/*--------------------------------------------------------------------------*/
}

#endif









