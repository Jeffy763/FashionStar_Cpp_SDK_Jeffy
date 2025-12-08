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

/* 主函数 */
int main(void)
{
    /* 主循环 */
    while (1)
    {
        /* 读取舵机数据 */
        servo.querymonitor(); 
        /* 打印例程信息 */
        cout << "*********************Test Servo monitor**************" << endl;
        cout << "Servo ID: " << static_cast<int>(servo.servomonitor.id) << endl;
        cout << "Voltage: " << servo.servomonitor.voltage << " mV" << endl;
        cout << "Current: " << servo.servomonitor.current << " mA" << endl;
        cout << "Power: " << servo.servomonitor.power << " mW" << endl;
        cout << "Temperature: " << servo.servomonitor.temperature << " °C" << endl;
        cout << "Status: " << static_cast<int>(servo.servomonitor.status) << endl;
        cout << "Angle: " << servo.servomonitor.angle << " °" << endl;
        cout << "Circle Count: " << static_cast<int>(servo.servomonitor.circle_count) << endl;

        protocol.delay_ms(2000);
    }

}