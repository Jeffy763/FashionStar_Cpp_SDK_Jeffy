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

/* 命名空间 */
using namespace std;
using namespace fsuservo;

/* 创建协议对象 */
FSUS_Protocol protocol(SERVO_PORT_NAME, FSUS_DEFAULT_BAUDRATE);
/* 创建一个舵机对象 */
FSUS_Servo servo(SERVO_ID, &protocol);

/* 主函数 */
int main(){
	/* 打印例程信息 */
	cout << "Query Servo Angle MTurn" << endl;

	/* 主函数 */
	while(true){
		/* 查询(更新)舵机角度 (多圈模式) */
		servo.queryRawAngleMTurn();
		/* 输出查询信息 */
		cout << "Servo Angle: " <<  servo.curRawAngle << endl;
		/* 延时1s */
		protocol.delay_ms(1000);
	}
}