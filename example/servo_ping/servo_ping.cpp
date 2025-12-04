/*
 * 舵机通讯检测
 * --------------------------
 * 作者: 深圳市华馨京科技有限公司
 * 网站：https://fashionrobo.com/
 * 更新时间: 2024/08/05
 **/
/* include */
#include <iostream>
#include "CSerialPort/SerialPort.h"
#include "FashionStar_UartServoProtocol.h"
// #include "FashionStar_UartServo.h"

/* 总线伺服舵机配置 */ 
/* 设置总线伺服Servo转接板的端口号 */ 
#ifdef _WIN32
#define SERVO_PORT_NAME "COM8"         /* Windows下端口号名称 COM{} */
#else
#define SERVO_PORT_NAME "/dev/ttyUSB0" /* Linux下端口号名称 /dev/ttyUSB{} */
#endif

/* define */
#define SERVO_ID        0       /* 舵机ID号 */
#define SERVO_BAUDRATE  115200  /* 舵机波特率s */

/* 命名空间 */
using namespace fsuservo;

FSUS_Protocol protocol(SERVO_PORT_NAME, SERVO_BAUDRATE);

/* 主函数 */
int main(int argc, char *argv[])
{
    while(true)
    {
        protocol.sendPing(SERVO_ID);
        protocol.delay_ms(10);
    }
}





