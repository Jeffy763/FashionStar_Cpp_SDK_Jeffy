/* include */
#include "FashionStar_UartServoProtocol.h"
/*--------------------------------------------------------------------------*/
/* 命名空间 */
using namespace fsuservo;
using namespace itas109;
/*--------------------------------------------------------------------------*/
/* 构造函数 */
FSUS_Protocol::FSUS_Protocol(std::string port_name, itas109::BaudRate baudrate)
{
    /* 端口号 */
    this->port_name = port_name;
    /* 波特率 */
    this->baudrate = baudrate;
    /* 初始化串口对象 */
    this->serial.init(this->port_name, this->baudrate);
    /* 打开端口 */
    this->serial.open();
    /* 判断端口是否有效 */
    if(!this->serial.isOpened()){
        std::cout << "Uart" << this->port_name << "is not valid" << std::endl;
        exit(-1);
    }
}

/* 延时函数 */
void FSUS_Protocol::delay_ms(uint32_t microsecond)
{
    /* 定义 */
#ifdef WIN32
    Sleep(microsecond);
#else
    usleep(1000 * microsecond);
#endif
}

/* 获取时间戳 */
uint32_t FSUS_Protocol::millis(void)
{
#ifdef WIN32
    return (uint32_t)GetTickCount();
#else
    struct timespec _t;
    clock_gettime(CLOCK_REALTIME, &_t);
    return (uint32_t)(_t.tv_sec * 1000 + lround(_t.tv_nsec / 1.0e6));
#endif
}

/* 串口发送一个字节 */
void FSUS_Protocol::write(uint8_t value)
{
    this->serial.writeData((char *)&value, 1);
}

/* 串口读取一个字节 */
bool FSUS_Protocol::read(uint8_t *value)
{
    /* 判断队列是否为空 */
    if (recv_queue.empty()){
        return false;
    }

    *value = recv_queue.front();
    recv_queue.pop();

    return true;
}

/* 读取串口所有数据 */
int FSUS_Protocol::readAll(uint8_t *buffer)
{
    return this->serial.readAllData((char *)(buffer));
}

/* 判断串口当前是否有数据读入 */
int FSUS_Protocol::available(void)
{
    /* 变量声明 */
    int RecvByteNum = 0;    /* 接收字节数 */
    /* 接收串口数据更新 */
    RecvByteNum = readAll(tmp_recv_buffer);
    /* 将数据添加进队列 */
    for(int i = 0; i < RecvByteNum; i++){
        recv_queue.push(tmp_recv_buffer[i]);
    }

    /* 返回接收缓冲区队列的数据长度 */
    return recv_queue.size();
}

/* 计算校验码 */
FSUS_CHECKSUM_T FSUS_Protocol::calPackCHeckNum(const FSUS_PACKAGE_T *package)
{
    /* 变量声明 */
    uint16_t CheckNum = 0;

    /* 获取数据包的字节总和 */
    CheckNum += (package->header & 0xFF);
    CheckNum += (package->header >> 8);
    CheckNum += package->cmdId;
    if(package->content_size < 255){
        CheckNum += (package->content_size & 0xFF);
    } else {
        /* 实际并不会执行这，数据内容长度始终小于255 */
        CheckNum += 0xFF;
        CheckNum += (package->content_size & 0xFF);
        CheckNum += (package->content_size >> 8);
    }
    for(uint16_t i = 0; i < package->content_size; i++){
        CheckNum += package->content[i];
    }

    /* 返回校验码（取余） */
    return (FSUS_CHECKSUM_T)(CheckNum % 256);
}

/* 加工并发送请求数据包 */
void FSUS_Protocol::sendPack(void)
{
    /* 变量声明 */
    uint8_t SendBuffer[FSUS_PACK_REQUEST_MAX_SIZE];/* 根据实际最大包大小定义 */
    uint16_t index = 0; /* 数据包下标索引(数据包字节数量) */

    /* 数据加工 */
    requestPack.header = FSUS_PACK_REQUEST_HEADER;          /* 数据帧头 */
    requestPack.checksum = calPackCHeckNum(&requestPack);   /* 校验码 */

    /* 填充数据包头(0x4c12) */
    SendBuffer[index++] = requestPack.header & 0xFF;
    SendBuffer[index++] = (requestPack.header >> 8);

    /* 填充控制指令ID */
    SendBuffer[index++] = requestPack.cmdId;

    /* 填充内容长度 */
    if(requestPack.content_size < 255){
        SendBuffer[index++] = requestPack.content_size & 0xFF;
    }else {
        /* 实际并不会执行这，数据内容长度始终小于255 */
        SendBuffer[index++] = 0xFF;
        SendBuffer[index++] = requestPack.content_size & 0xFF;
        SendBuffer[index++] = (requestPack.content_size >> 8);
    }

    /* 填充内容 */
    for(uint16_t i = 0; i < requestPack.content_size; i ++){
        SendBuffer[index++] = requestPack.content[i];
    }
    
    /* 填充校验码 */
    SendBuffer[index++] = requestPack.checksum;

    /* 发送整个请求数据包 */
    this->serial.writeData((char *)SendBuffer, index);
}

/* 清空接收队列缓冲区 */
void FSUS_Protocol::emptyCache(void)
{
    /* 更新串口数据 */
    available();
    /* 清空串口数据接收队列缓冲区--通过交换空队列 */
    std::queue<uint8_t> empty;
    swap(empty, recv_queue);
}

/* 初始化接收数据包的数据结构 */
void FSUS_Protocol::initResponsePack(void)
{
    /* 接收数据包清零 */
    responsePack.header = 0;
    responsePack.cmdId = 0;
    responsePack.content_size = 0;
    responsePack.checksum = 0;
    responsePack.recv_cnt = 0;
}

/* 接收响应数据包 */
FSUS_STATUS FSUS_Protocol::recvPack(void)
{
    /* 变量声明 */
    uint32_t start_time = this->millis();
    responsePack.recv_cnt = 0;
    uint8_t curByte;
    uint8_t curIdx = responsePack.recv_cnt;

    while (true)
    {
        /* 超时判断 */
        if((this->millis() - start_time) > FSUS_TIMEOUT_MS){
            return FSUS_STATUS_TIMEOUT;
        }
        /* 等待有数据读入 */
        if(this->available() == 0){
            continue;
        }
        
        /* 读取单个字节 */
        uint8_t curByte;
        this->read(&curByte);

        /* 写入缓冲区 */
        uint8_t curIndex = responsePack.recv_cnt;
        responsePack.recv_buffer[curIndex] = curByte;
        responsePack.recv_cnt += 1;

        /* 校验数据是否完成 */
        if(curIndex == 1){
            /* 校验帧头 */
            responsePack.header = responsePack.recv_buffer[curIndex - 1];
            if(responsePack.header!=FSUS_PACK_RESPONSE_HEADER){
                return FSUS_STATUS_WRONG_RESPONSE_HEADER;
            }
        }else if(curIdx == 2){
            /* 校验控制命令 */
            responsePack.cmdId = responsePack.recv_buffer[curIndex - 1];
            if(responsePack.cmdId > FSUS_CMD_NUM){
                return FSUS_STATUS_UNKOWN_CMD_ID;
            }
        }else if(curIdx == 3){
            /* 校验内容长度 */
            responsePack.content_size = responsePack.recv_buffer[curIndex - 1];
            if(responsePack.content_size > FSUS_PACK_RESPONSE_MAX_SIZE){
                return FSUS_STATUS_SIZE_TOO_BIG;
            }
        }else if(curIdx < 4 + responsePack.content_size){
            /* 填充控制数据内容 */
            responsePack.content[curIdx - 4] = responsePack.recv_buffer[curIndex - 1];
        }else{
            /* 校验码 */
            responsePack.checksum = responsePack.recv_buffer[curIndex - 1];
            FSUS_CHECKSUM_T checkNum = this->calPackCHeckNum(&responsePack);

            if(checkNum != responsePack.checksum){
                return FSUS_STATUS_CHECKSUM_ERROR;
            }else{
                return FSUS_STATUS_SUCCESS;
            }
        }
    }   
}

/* 获取请求数据包的大小 */
FSUS_PACKAGE_SIZE_T getPackageSize(const FSUS_PACKAGE_T *package)
{
    /* 帧头（2字节）+ 控制命令（1字节）+ 内容长度（1字节）+ 校验码（1字节） */
    return package->content_size + 5;
}

/* 发送Ping请求数据包 */
void FSUS_Protocol::sendPing(FSUS_SERVO_ID_T servoId)
{
    requestPack.cmdId = FSUS_CMD_PING;/* Ping控制命令 */
    requestPack.content_size = 1;     /* 内容长度 */
    requestPack.content[0] = servoId; /* 内容--ID */
    /* 发送数据包 */
    this->sendPack();                 
}

/* 接收Ping数据响应包 */
FSUS_STATUS FSUS_Protocol::recvPing(FSUS_SERVO_ID_T *servoId, bool *isOnline)
{
    /* 接收响应数据包 */
    FSUS_STATUS status = this->recvPack();

    *servoId = responsePack.content[0];         /* 获取舵机ID */
    *isOnline = (status == FSUS_STATUS_SUCCESS);/* 获取在线状态 */
    responsePack.recv_status = status;          

    /* 返回状态码 */
    return status;
}


/* 发送SetAngle请求数据包 */
void FSUS_Protocol::sendSetAngle(FSUS_SERVO_ID_T servoId, FSUS_SERVO_ANGLE_T angle, FSUS_INTERVAL_T interval, FSUS_SERVO_POSITION_T power)
{
    /* 变量声明 */
    int16_t tmp_angle = angle * 10;

    /* 加工数据 */
    requestPack.cmdId = FSUS_CMD_SET_ANGLE;     /* 控制指令ID */
    requestPack.content_size = 7;               /* 内容长度 */
    requestPack.content[0] = servoId;           /* 舵机ID */
    requestPack.content[1] = tmp_angle & 0xFF;  /* 舵机角度 */
    requestPack.content[2] = tmp_angle >> 8;
    requestPack.content[3] = interval & 0xFF;   /* 运行周期 */
    requestPack.content[4] = interval >> 8;
    requestPack.content[5] = power & 0xFF;      /* 执行功率 */
    requestPack.content[6] = power >> 8;
    /* 发送数据包 */
    this->sendPack();
}

/* 发送角度控制请求数据包（高级单圈角度控制--基于周期） */
void FSUS_Protocol::sendSetAngleByInterval(FSUS_SERVO_ID_T servoId, FSUS_SERVO_ANGLE_T angle,FSUS_INTERVAL_T interval, FSUS_INTERVAL_T t_acc, FSUS_INTERVAL_T t_dec, FSUS_POWER_T power)
{
    /* 变量声明 */
    int16_t tmp_angle = angle * 10;

    /* 加工数据 */
    requestPack.cmdId = FSUS_CMD_SET_ANGLE_BY_INTERVAL; /* 控制指令ID */
    requestPack.content_size = 11;                      /* 内容长度 */
    requestPack.content[0] = servoId;                   /* 舵机ID */
    requestPack.content[1] = tmp_angle & 0xFF;          /* 舵机角度 */
    requestPack.content[2] = tmp_angle >> 8;
    requestPack.content[3] = interval & 0xFF;           /* 运行周期 */
    requestPack.content[4] = interval >> 8;
    requestPack.content[5] = t_acc & 0xFF;              /* 加速周期 */
    requestPack.content[6] = t_acc >> 8;
    requestPack.content[7] = t_dec & 0xFF;              /* 减速周期 */
    requestPack.content[8] = t_dec >> 8;
    requestPack.content[9] = power & 0xFF;              /* 执行功率 */
    requestPack.content[10] = power >> 8;
    /* 发送数据包 */
    this->sendPack();
}

/* 发送角度控制请求数据包（高级单圈角度控制--基于速度） */
void FSUS_Protocol::sendSetAngleByVelocity(FSUS_SERVO_ID_T servoId, FSUS_SERVO_ANGLE_T angle,FSUS_SERVO_SPEED_T velocity, FSUS_INTERVAL_T t_acc, FSUS_INTERVAL_T t_dec, FSUS_POWER_T power)
{
    /* 变量声明 */
    int16_t tmp_angle = angle * 10;
    uint16_t tmp_velocity = velocity * 10;

    /* 加工数据 */
    this->requestPack.cmdId = FSUS_CMD_SET_ANGLE_BY_INTERVAL; /* 控制指令ID */
    this->requestPack.content_size = 11;                      /* 内容长度 */
    this->requestPack.content[0] = servoId;                   /* 舵机ID */
    this->requestPack.content[1] = tmp_angle & 0xFF;          /* 舵机角度 */
    this->requestPack.content[2] = tmp_angle >> 8;
    this->requestPack.content[3] = tmp_velocity & 0xFF;       /* 运行速度 */
    this->requestPack.content[4] = tmp_velocity >> 8;
    this->requestPack.content[5] = t_acc & 0xFF;              /* 加速周期 */
    this->requestPack.content[6] = t_acc >> 8;
    this->requestPack.content[7] = t_dec & 0xFF;              /* 减速周期 */
    this->requestPack.content[8] = t_dec >> 8;
    this->requestPack.content[9] = power & 0xFF;              /* 执行功率 */
    this->requestPack.content[10] = power >> 8;
    /* 发送数据包 */
    this->sendPack();
}  

/* 发送舵机角度查询请求数据包（单圈） */
void FSUS_Protocol::sendQueryAngle(FSUS_SERVO_ID_T servoId)
{
    this->requestPack.cmdId = FSUS_CMD_QUERY_ANGLE;/* 控制命令ID */
    this->requestPack.content_size = 1;            /* 内容长度 */
    this->requestPack.content[0] = servoId;        /* 舵机ID */
    /* 发送数据包 */
    this->sendPack();                       
}

/* 接收舵机角度查询响应数据包（单圈） */
FSUS_STATUS FSUS_Protocol::recvQueryAngle(FSUS_SERVO_ID_T *servoId, FSUS_SERVO_ANGLE_T *angle)
{
    /* 接收响应数据包 */
    FSUS_STATUS status = this->recvPack();
    uint16_t angleVal;
    uint8_t *angleValPtr = (uint8_t *)angleVal;

    /* 接收成功标志位 */
    if(status == FSUS_STATUS_SUCCESS){
        (*servoId) = this->responsePack.content[0];     /* 获取舵机ID */
        angleValPtr[0] = this->responsePack.content[1]; 
        angleValPtr[1] = this->responsePack.content[2];
        (*angle) = 0.1 * (float)angleVal;               /* 获取角度 */
    }
    this->responsePack.recv_status = status;

    /* 返回状态码 */
    return status;
}

/* 发送角度控制请求数据包（简易多圈角度控制） */
void FSUS_Protocol::sendSetAngleMTurn(FSUS_SERVO_ID_T servoId, FSUS_SERVO_ANGLE_T angle, FSUS_INTERVAL_T_MTURN interval, FSUS_POWER_T power)
{
    /* 变量声明 */
    int32_t tmp_angle = angle * 10;

    this->requestPack.cmdId = FSUS_CMD_SET_ANGLE_MTURN; /* 控制命令ID */
    this->requestPack.content_size = 11;                /* 内容长度 */
    this->requestPack.content[0] = servoId;             /* 舵机ID */
    /* 角度数据加工 */
    this->requestPack.content[1] = tmp_angle & 0xFF;
    this->requestPack.content[2] = (tmp_angle >> 8)  & 0xFF;
    this->requestPack.content[3] = (tmp_angle >> 16) & 0xFF;
    this->requestPack.content[4] = (tmp_angle >> 24) & 0xFF;
    /* 周期数据加工 */
    this->requestPack.content[5] = interval & 0xFF;
    this->requestPack.content[6] = (interval >> 8)  & 0xFF;
    this->requestPack.content[7] = (interval >> 16) & 0xFF;
    this->requestPack.content[8] = (interval >> 24) & 0xFF;
    /* 功率数据加工 */
    this->requestPack.content[9]  = power & 0xFF;
    this->requestPack.content[10] = (power >> 8) & 0xFF;

    /* 发送数据包 */
    this->sendPack();
}

/* 发送角度控制请求数据包（高级多圈角度控制--基于周期） */
void FSUS_Protocol::sendSetAngleMTurnByInterval(FSUS_SERVO_ID_T servoId, FSUS_SERVO_ANGLE_T angle, FSUS_INTERVAL_T_MTURN interval, \
                                                FSUS_INTERVAL_T t_acc,   FSUS_INTERVAL_T t_dec,    FSUS_POWER_T power)
{
    /* 变量声明 */
    int32_t tmp_angle = angle * 10;

    this->requestPack.cmdId = FSUS_CMD_SET_ANGLE_MTURN_BY_VELOCITY; /* 控制命令ID */
    this->requestPack.content_size = 13;                            /* 内容长度 */
    this->requestPack.content[0] = servoId;                         /* 舵机ID */
    /* 角度数据加工 */
    this->requestPack.content[1] = tmp_angle & 0xFF;
    this->requestPack.content[2] = (tmp_angle >> 8)  & 0xFF;
    this->requestPack.content[3] = (tmp_angle >> 16) & 0xFF;
    this->requestPack.content[4] = (tmp_angle >> 24) & 0xFF;
    /* 周期数据加工 */
    this->requestPack.content[5] = interval & 0xFF;
    this->requestPack.content[6] = (interval >> 8)  & 0xFF;
    this->requestPack.content[7] = (interval >> 16) & 0xFF;
    this->requestPack.content[8] = (interval >> 24) & 0xFF;
    /* 加速周期加工 */
    this->requestPack.content[9]  = t_acc & 0xFF;
    this->requestPack.content[10] = (t_acc >> 8) & 0xFF;
    /* 减速周期加工 */
    this->requestPack.content[11]  = t_dec & 0xFF;
    this->requestPack.content[12] = (t_dec >> 8) & 0xFF;
    /* 功率数据加工 */
    this->requestPack.content[13]  = power & 0xFF;
    this->requestPack.content[14] = (power >> 8) & 0xFF;

    /* 发送数据包 */
    this->sendPack();
}

/* 发送角度控制请求数据包（高级多圈角度控制--基于速度） */
void FSUS_Protocol::sendSetAngleMTurnByVelocity(FSUS_SERVO_ID_T servoId, FSUS_SERVO_ANGLE_T angle, FSUS_SERVO_SPEED_T velocity, \
                                                FSUS_INTERVAL_T t_acc,   FSUS_INTERVAL_T t_dec,    FSUS_POWER_T power)
{
    /* 变量声明 */
    int32_t tmp_angle = angle * 10;         
    uint16_t tmp_velocity = velocity * 10;

    this->requestPack.cmdId = FSUS_CMD_SET_ANGLE_MTURN_BY_VELOCITY; /* 控制命令ID */
    this->requestPack.content_size = 13;                            /* 内容长度 */
    this->requestPack.content[0] = servoId;                         /* 舵机ID */
    /* 角度数据加工 */
    this->requestPack.content[1] =  tmp_angle & 0xFF;
    this->requestPack.content[2] = (tmp_angle >> 8)  & 0xFF;
    this->requestPack.content[3] = (tmp_angle >> 16) & 0xFF;
    this->requestPack.content[4] = (tmp_angle >> 24) & 0xFF;
    /* 速度数据加工 */
    this->requestPack.content[5] =  tmp_velocity & 0xFF;
    this->requestPack.content[6] = (tmp_velocity >> 8)  & 0xFF;
    /* 加速周期加工 */
    this->requestPack.content[9]  =  t_acc & 0xFF;
    this->requestPack.content[10] = (t_acc >> 8) & 0xFF;
    /* 减速周期加工 */
    this->requestPack.content[11]  = t_dec & 0xFF;
    this->requestPack.content[12] = (t_dec >> 8) & 0xFF;
    /* 功率数据加工 */
    this->requestPack.content[13]  = power & 0xFF;
    this->requestPack.content[14] = (power >> 8) & 0xFF;

    /* 发送数据包 */
    this->sendPack();
}

/* 发送舵机角度查询请求数据包（多圈） */
void FSUS_Protocol::sendQueryAngleMTurn(FSUS_SERVO_ID_T servoId)
{
    this->requestPack.cmdId = FSUS_CMD_QUERY_ANGLE_MTURN;   /* 控制命令ID */
    this->requestPack.content_size = 1;                     /* 内容长度 */
    this->requestPack.content[0] = servoId;                 /* 舵机ID */

    /* 发送数据包 */
    this->sendPack();
}

FSUS_STATUS FSUS_Protocol::recvQueryAngleMTurn(FSUS_SERVO_ID_T *servoId, FSUS_SERVO_ANGLE_T *angle)
{
    /* 变量声明 */
    int32_t angleVal;
    uint8_t *angleValPtr = (uint8_t *)&angleVal;

    /* 接收响应数据包 */
    FSUS_STATUS status = this->recvPack();

    /* 接收成功标志位 */
    if(status == FSUS_STATUS_SUCCESS)
    {
        /* 获取舵机ID */
        (*servoId) = this->responsePack.content[0];    
        /* 获取舵机角度 */ 
        angleValPtr[0] = this->responsePack.content[1];
        angleValPtr[1] = this->responsePack.content[2];
        angleValPtr[2] = this->responsePack.content[3];
        angleValPtr[3] = this->responsePack.content[4];
        (*angle) = 0.1 * (float)(angleVal);
    }
    responsePack.recv_status = status;
    
    /* 返回状态码 */
    return status;
}



















