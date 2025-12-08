/* include */
#include <iostream>
#include "CSerialPort/SerialPort.h"
#include "FashionStar/UServo/FashionStar_UartServoProtocol.h"
#include "FashionStar/UServo/FashionStar_UartServo.h"

/* 总线伺服舵机配置 */
/* 设置总线伺服Servo转接板的端口号 */
#ifdef _WIN32
#define SERVO_PORT_NAME "COM8" 	        /* Windows下端口号名称 COM{} */
#else
#define SERVO_PORT_NAME "/dev/ttyUSB0" 	/* Linux下端口号名称 /dev/ttyUSB{} */
#endif
/* 舵机ID号 */
#define SERVO_ID 0 				        
/* 阻尼模式的功率 */
#define DAMPING_POWER 800 		

/* 命名空间 */
using namespace std;
using namespace fsuservo;

/* 创建协议对象 */
FSUS_Protocol protocol(SERVO_PORT_NAME, FSUS_DEFAULT_BAUDRATE);
/* 创建一个舵机对象 */
FSUS_Servo servo(SERVO_ID, &protocol);

/* 轨迹规划参数定义 */
uint16_t interval;  /* 运行周期 单位ms */
uint16_t t_acc;     /* 加速时间 单位ms */
uint16_t t_dec;     /* 减速时间 单位ms */
float velocity;     /* 目标转速 单位°/s */

/* 主函数 */
int main(void)
{
	/* 打印例程信息 */
	cout << "Set Servo Angle" << endl;

    /* 简易多圈角度控制 */
	cout << "Set Angle = 900 deg" << endl;
    servo.setRawAngleMTurn(360.0);  
    protocol.delay_ms(5000);

	cout << "Set Angle = -900.0 deg" << endl;
    servo.setRawAngleMTurn(-360.0);
    protocol.delay_ms(5000);

    /* 基于时间的加减速 */
	cout << "Set Angle = 900 deg - Set Interval = 10s" << endl;
    interval = 10000;
    t_acc = 100;
    t_dec = 100;
    servo.setRawAngleMTurnByInterval(360, interval, t_acc, t_dec, 0);
    protocol.delay_ms(5000);

    /* 基于速度的加减速 */
	cout << "Set Angle = -900 deg - Set Velocity = 200 dps" << endl;
    velocity = 200.0;
    t_acc = 100;
    t_dec = 100;
    servo.setRawAngleMTurnByVelocity(-360, velocity, t_acc, t_dec, 0);
    protocol.delay_ms(5000);
}
