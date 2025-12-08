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

/* 从队列读取一个字节 */
bool FSUS_Protocol::read(uint8_t *value)
{
    /* 判断队列是否为空 */
    if (recv_queue.empty()){
        return false;
    }

    /* 取出队列中的首个字节 */
    *value = recv_queue.front();
    /* 移除队列首字节 */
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

/* 打印所有字节 */
void printHex(const uint8_t* data, size_t length) 
{
    std::cout << std::hex << std::setfill('0');
    for (size_t i = 0; i < length; ++i) {
        std::cout << std::setw(2) << static_cast<int>(data[i]) << " ";
        if ((i + 1) % 16 == 0) std::cout << std::endl;  // 每16个字节换行
    }
    std::cout << std::dec << std::endl;  // 恢复十进制格式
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
    SendBuffer[index++] = (requestPack.header >> 8) & 0xFF;

    /* 填充控制指令ID */
    SendBuffer[index++] = requestPack.cmdId;

    /* 填充内容长度 */
    if(requestPack.content_size < 255){
        SendBuffer[index++] = requestPack.content_size & 0xFF;
    }else {
        /* 实际并不会执行这，数据内容长度始终小于255 */
        SendBuffer[index++] = 0xFF;
        SendBuffer[index++] = requestPack.content_size & 0xFF;
        SendBuffer[index++] = (requestPack.content_size >> 8) & 0xFF;
    }

    /* 填充内容 */
    for(uint16_t i = 0; i < requestPack.content_size; i ++){
        SendBuffer[index++] = requestPack.content[i];
    }
    
    /* 填充校验码 */
    SendBuffer[index++] = requestPack.checksum;

    /* 发送整个请求数据包 */
    this->serial.writeData((char *)SendBuffer, index);

    /* 调试-打印请求数据包所有字节 */
    // printHex(SendBuffer, index);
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
    uint32_t start_time = this->millis();   /* 获取开始时间 */
    responsePack.recv_cnt = 0;  /* 当前收到的字节个数 */
    uint8_t curByte, curIndex;  /* 接收数据和索引 */
    FSUS_CHECKSUM_T checkNum;   /* 校验码 */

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
        this->read(&curByte);

        /* 写入缓冲区 */
        curIndex = responsePack.recv_cnt;
        responsePack.recv_buffer[curIndex] = curByte;
        responsePack.recv_cnt += 1;

        /* 校验数据是否完成 */
        if(curIndex == 1){
            /* 校验帧头 */
            responsePack.header = responsePack.recv_buffer[curIndex - 1] | curByte << 8;
            if(responsePack.header != FSUS_PACK_RESPONSE_HEADER){
                return FSUS_STATUS_WRONG_RESPONSE_HEADER;
            }
        }else if(curIndex == 2){
            /* 校验控制命令 */
            responsePack.cmdId = responsePack.recv_buffer[curIndex];
            if(responsePack.cmdId > FSUS_CMD_NUM){
                return FSUS_STATUS_UNKOWN_CMD_ID;
            }
        }else if(curIndex == 3){
            /* 校验内容长度 */
            responsePack.content_size = responsePack.recv_buffer[curIndex];
            if(responsePack.content_size > FSUS_PACK_RESPONSE_MAX_SIZE){
                return FSUS_STATUS_SIZE_TOO_BIG;
            }
        }else if(curIndex < (4 + responsePack.content_size)){
            /* 填充控制数据内容 */
            responsePack.content[curIndex - 4] = responsePack.recv_buffer[curIndex];
        }else if(curIndex == (4 + responsePack.content_size)){
            /* 校验码 */
            responsePack.checksum = responsePack.recv_buffer[curIndex];
            checkNum = this->calPackCHeckNum(&responsePack);

            /* 判断校验码是否正确 */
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
    this->requestPack.cmdId = FSUS_CMD_PING;/* Ping控制命令 */
    this->requestPack.content_size = 1;     /* 内容长度 */
    this->requestPack.content[0] = servoId; /* 内容--ID */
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
    this->requestPack.cmdId = FSUS_CMD_SET_ANGLE;     /* 控制指令ID */
    this->requestPack.content_size = 7;               /* 内容长度 */
    this->requestPack.content[0] = servoId;           /* 舵机ID */
    this->requestPack.content[1] = tmp_angle & 0xFF;  /* 舵机角度 */
    this->requestPack.content[2] = tmp_angle >> 8;
    this->requestPack.content[3] = interval & 0xFF;   /* 运行周期 */
    this->requestPack.content[4] = interval >> 8;
    this->requestPack.content[5] = power & 0xFF;      /* 执行功率 */
    this->requestPack.content[6] = power >> 8;
    /* 发送数据包 */
    this->sendPack();
}

/* 发送角度控制请求数据包（高级单圈角度控制--基于周期） */
void FSUS_Protocol::sendSetAngleByInterval(FSUS_SERVO_ID_T servoId, FSUS_SERVO_ANGLE_T angle,FSUS_INTERVAL_T interval, FSUS_INTERVAL_T t_acc, FSUS_INTERVAL_T t_dec, FSUS_POWER_T power)
{
    /* 变量声明 */
    int16_t tmp_angle = angle * 10;

    /* 加工数据 */
    this->requestPack.cmdId = FSUS_CMD_SET_ANGLE_BY_INTERVAL; /* 控制指令ID */
    this->requestPack.content_size = 11;                      /* 内容长度 */
    this->requestPack.content[0] = servoId;                   /* 舵机ID */
    this->requestPack.content[1] = tmp_angle & 0xFF;          /* 舵机角度 */
    this->requestPack.content[2] = tmp_angle >> 8;
    this->requestPack.content[3] = interval & 0xFF;           /* 运行周期 */
    this->requestPack.content[4] = interval >> 8;
    this->requestPack.content[5] = t_acc & 0xFF;              /* 加速周期 */
    this->requestPack.content[6] = t_acc >> 8;
    this->requestPack.content[7] = t_dec & 0xFF;              /* 减速周期 */
    this->requestPack.content[8] = t_dec >> 8;
    this->requestPack.content[9] = power & 0xFF;              /* 执行功率 */
    this->requestPack.content[10] = power >> 8;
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

    /* 接收成功标志位 */
    if(status == FSUS_STATUS_SUCCESS){
        /* 获取舵机ID */
        (*servoId) = this->responsePack.content[0];     
        
        /* 小端序直接计算：低位 + (高位 << 8) */
        int16_t angleVal = static_cast<int16_t>(
            this->responsePack.content[1] | 
            (this->responsePack.content[2] << 8)
        );
        /* 获取角度 */
        (*angle) = 0.1f * static_cast<float>(angleVal);  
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

    this->requestPack.cmdId = FSUS_CMD_SET_ANGLE_MTURN_BY_INTERVAL; /* 控制命令ID */
    this->requestPack.content_size = 15;                            /* 内容长度 */
    this->requestPack.content[0] = servoId;                         /* 舵机ID */
    /* 角度数据加工 */
    this->requestPack.content[1] =  tmp_angle & 0xFF;
    this->requestPack.content[2] = (tmp_angle >> 8)  & 0xFF;
    this->requestPack.content[3] = (tmp_angle >> 16) & 0xFF;
    this->requestPack.content[4] = (tmp_angle >> 24) & 0xFF;
    /* 周期数据加工 */
    this->requestPack.content[5] =  interval & 0xFF;
    this->requestPack.content[6] = (interval >> 8)  & 0xFF;
    this->requestPack.content[7] = (interval >> 16) & 0xFF;
    this->requestPack.content[8] = (interval >> 24) & 0xFF;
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
    this->requestPack.content[7]  =  t_acc & 0xFF;
    this->requestPack.content[8] = (t_acc >> 8) & 0xFF;
    /* 减速周期加工 */
    this->requestPack.content[9]  = t_dec & 0xFF;
    this->requestPack.content[10] = (t_dec >> 8) & 0xFF;
    /* 功率数据加工 */
    this->requestPack.content[11]  = power & 0xFF;
    this->requestPack.content[12] = (power >> 8) & 0xFF;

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
    /* 接收响应数据包 */
    FSUS_STATUS status = this->recvPack();

    /* 接收成功标志位 */
    if(status == FSUS_STATUS_SUCCESS)
    {
        /* 获取舵机ID */
        (*servoId) = this->responsePack.content[0];     
        
        /* 小端序直接计算：低位 + (高位 << 8) */
        int16_t angleVal = static_cast<int32_t>(
            this->responsePack.content[1] | 
            (this->responsePack.content[2] << 8) |
            (this->responsePack.content[3] << 16) |
            (this->responsePack.content[4] << 24)
        );
        /* 获取角度 */
        (*angle) = 0.1f * static_cast<float>(angleVal);  
    }
    responsePack.recv_status = status;
    
    /* 返回状态码 */
    return status;
}

/* 发送阻尼模式请求数据包 */
void FSUS_Protocol::sendDamping(FSUS_SERVO_ID_T servoId, FSUS_POWER_T power)
{
    this->requestPack.cmdId = FSUS_CMD_DAMPING;         /* 控制命令ID */
    this->requestPack.content_size = 3;                 /* 内容长度 */
    this->requestPack.content[0] = servoId;             /* 舵机ID */
    this->requestPack.content[1] =  power & 0xFF;       /* 阻尼功率 */
    this->requestPack.content[2] = (power >> 8) & 0xFF;

    /* 发送数据包 */
    this->sendPack();
}

/* 发送原点设置请求数据包 */
void FSUS_Protocol::sendSetOriginPoint(FSUS_SERVO_ID_T servoId)
{
    this->requestPack.cmdId = FSUS_CMD_SET_ORIGIN_POINT;/* 控制命令ID */
    this->requestPack.content_size = 2;                 /* 内容长度 */
    this->requestPack.content[0] = servoId;             /* 舵机ID */
    this->requestPack.content[1] = 0;                   /* 默认数据 */

    /* 发送数据包 */
    this->sendPack();
}
/* 发送清除圈数请求数据包 */
void FSUS_Protocol::sendClearCircleNum(FSUS_SERVO_ID_T servoId)
{
    this->requestPack.cmdId = FSUS_CMD_RESET_MTURN_ANGLE;/* 控制命令ID */
    this->requestPack.content_size = 1;                  /* 内容长度 */
    this->requestPack.content[0] = servoId;              /* 舵机ID */

    /* 发送数据包 */
    this->sendPack();
}

/* 发送异步指令开启请求数据包 */
void FSUS_Protocol::sendBeginAsync()
{
    this->requestPack.cmdId = FSUS_CMD_BEGIN_ASYNC;      /* 控制命令ID */
    this->requestPack.content_size = 0;                  /* 内容长度 */
    this->requestPack.content[0] = 0;                    /* 默认数据 */

    /* 发送数据包 */
    this->sendPack();
}

/* 发送异步指令执行请求数据包 */
/*mode
 0：执行存储的命令
 1：取消存储的命令
*/
void FSUS_Protocol::sendEndAsync(FSUS_MODE_T mode)
{
    this->requestPack.cmdId = FSUS_CMD_END_ASYNC;        /* 控制命令ID */
    this->requestPack.content_size = 1;                  /* 内容长度 */
    this->requestPack.content[0] = mode;                 /* 默认数据 */

    /* 发送数据包 */
    this->sendPack();
}

/* 发送数据监控请求数据包 */
void FSUS_Protocol::sendServoMonitior(FSUS_SERVO_ID_T servoId)
{
    this->requestPack.cmdId = FSUS_CMD_SET_SERVO_ReadData;/* 控制命令ID */
    this->requestPack.content_size = 1;                   /* 内容长度 */
    this->requestPack.content[0] = servoId;               /* 舵机ID */

    /* 发送数据包 */
    this->sendPack();
}

/* 接收舵机数据监控响应数据包 */ 
FSUS_STATUS FSUS_Protocol::recvRecvServoMonitor(FSUS_SERVO_ID_T *servoId, FSUS_ServoMonitor *servodata)
{
    /* 变量声明 */
    double temp;

    /* 接收响应数据包 */
    FSUS_STATUS status = this->recvPack();

    if(status == FSUS_STATUS_SUCCESS){
        /* 舵机ID */
        servodata->id = this->responsePack.content[0];
        /* 电压 */
        servodata->voltage = (int16_t)((responsePack.content[2] << 8) | responsePack.content[1]);
        /*电流 */
        servodata->current = (int16_t)((responsePack.content[4] << 8) | responsePack.content[3]);
        /* 功率 */
        servodata->power = (int16_t)((responsePack.content[6] << 8) | responsePack.content[5]);
        /* 温度 */
        servodata->temperature = (int16_t)((responsePack.content[8] << 8) | responsePack.content[7]);
		temp = (double)servodata->temperature;
		servodata->temperature = 1 / (log(temp / (4096.0f - temp)) / 3435.0f + 1 / (273.15 + 25)) - 273.15;
        /* 状态码 */
        servodata->status = responsePack.content[9];
        /* 角度 */
        servodata->angle = (int32_t)((responsePack.content[13] << 24) | (responsePack.content[12] << 16) | (responsePack.content[11] << 8) | responsePack.content[10]);
        servodata->angle = (float)(servodata->angle * 0.1);
        /* 圈数 */
		servodata->circle_count = (int16_t)((responsePack.content[15] << 8) | responsePack.content[14]);
    }

    /* 返回状态码 */
    return status;
}

/* 发送停止指令请求数据包 */ 
/*mode
 0：停止后失去锁力
 1：停止后保持锁力
 2：停止后进入阻尼模式
*/
void FSUS_Protocol::sendStopControlMode(FSUS_SERVO_ID_T servoId, FSUS_MODE_T mode, FSUS_POWER_T power)
{
    /* 进行数据操作--0x10,0x11,0x12 */
    mode |= 0x10;

    this->requestPack.cmdId = FSUS_CMD_CONTROL_MODE_STOP;
    this->requestPack.content_size = 4;
    this->requestPack.content[0] = servoId;
    this->requestPack.content[1] = mode;
    this->requestPack.content[2] =  power & 0xFF;
    this->requestPack.content[3] = (power >> 8) & 0xFF;

    /* 发送数据包 */
    this->sendPack();
}

// 发送舵机同步控制命令
void FSUS_Protocol::sendSyncCommand(FSUS_SERVO_COUNT_T servo_count,FSUS_MODE_T sync_mode, FSUS_Sync_T Syncsend[]){
    requestPack.cmdId = FSUS_CMD_SET_SERVO_SyncCommand;
    uint8_t c_size=0;

    switch (sync_mode){
        case MODE_SET_SERVO_ANGLE:
        /* 同步命令设置舵机的角度(单圈模式）*/
            requestPack.content_size = 3+servo_count*7;
            requestPack.content[0] = 8;
            requestPack.content[1] = 7;
            requestPack.content[2] = servo_count;
            for(int i = 0; i < servo_count; i++)
            {
                requestPack.content[3+c_size*7] = Syncsend[i].id;
                if (Syncsend[i].angle > 180.0f) {
                    requestPack.content[4+c_size*7] = (int16_t)(10 * 180.0f) & 0xFF;
                    requestPack.content[5+c_size*7] = (int16_t)(10 * 180.0f) >> 8;
                } else if (Syncsend[i].angle < -180.0f) {
                    requestPack.content[4+c_size*7] = (int16_t)(10 * -180.0f) & 0xFF;
                    requestPack.content[5+c_size*7] = (int16_t)(10 * -180.0f) >> 8;
                } else {
                    requestPack.content[4+c_size*7] = (int16_t)(10 * Syncsend[i].angle) & 0xFF;
                    requestPack.content[5+c_size*7] = (int16_t)(10 * Syncsend[i].angle) >> 8;
                }
                requestPack.content[6+c_size*7] = Syncsend[i].interval_single & 0xFF; //周期
                requestPack.content[7+c_size*7] = Syncsend[i].interval_single >> 8;
                requestPack.content[8+c_size*7] = Syncsend[i].power & 0xFF; //功率
                requestPack.content[9+c_size*7] = Syncsend[i].power >> 8;
                c_size++;
            }
        break;
        case MODE_SET_SERVO_ANGLE_BY_INTERVAL:
        /* 同步命令设置舵机的角度(单圈模式，指定周期) */
            requestPack.content_size = 3+servo_count*11;
            requestPack.content[0] = 11;
            requestPack.content[1] = 11;
            requestPack.content[2] = servo_count;
            for(int i = 0; i < servo_count; i++)
            {
                requestPack.content[3+c_size*11] = Syncsend[i].id;
                if (Syncsend[i].angle > 180.0f) {
                    requestPack.content[4+c_size*11] = (int16_t)(10 * 180.0f) & 0xFF;
                    requestPack.content[5+c_size*11] = (int16_t)(10 * 180.0f) >> 8;
                } else if (Syncsend[i].angle < -180.0f) {
                    requestPack.content[4+c_size*11] = (int16_t)(10 * -180.0f) & 0xFF;
                    requestPack.content[5+c_size*11] = (int16_t)(10 * -180.0f) >> 8;
                } else {
                    requestPack.content[4+c_size*11] = (int16_t)(10 * Syncsend[i].angle) & 0xFF;
                    requestPack.content[5+c_size*11] = (int16_t)(10 * Syncsend[i].angle) >> 8;
                }
                requestPack.content[6+c_size*11] = Syncsend[i].interval_single & 0xFF; //周期
                requestPack.content[7+c_size*11] = Syncsend[i].interval_single >> 8;
                requestPack.content[8+c_size*11] = Syncsend[i].t_acc & 0xFF;
                requestPack.content[9+c_size*11] = Syncsend[i].t_acc >> 8;
                requestPack.content[10+c_size*11] = Syncsend[i].t_dec & 0xFF;
                requestPack.content[11+c_size*11] = Syncsend[i].t_dec >> 8;
                requestPack.content[12+c_size*11] = Syncsend[i].power & 0xFF; //功率
                requestPack.content[13+c_size*11] = Syncsend[i].power >> 8;
                c_size++;
            }
        break;
        case MODE_SET_SERVO_ANGLE_BY_VELOCITY:
        /* 同步命令设置舵机的角度(单圈模式，指定转速) */
            requestPack.content_size = 3+servo_count*11;
            requestPack.content[0] = 12;
            requestPack.content[1] = 11;
            requestPack.content[2] = servo_count;
            for(int i = 0; i < servo_count; i++)
            {
                requestPack.content[3+c_size*11] = Syncsend[i].id;
                if (Syncsend[i].angle > 180.0f) {
                    requestPack.content[4+c_size*11] = (int16_t)(10 * 180.0f) & 0xFF;
                    requestPack.content[5+c_size*11] = (int16_t)(10 * 180.0f) >> 8;
                } else if (Syncsend[i].angle < -180.0f) {
                    requestPack.content[4+c_size*11] = (int16_t)(10 * -180.0f) & 0xFF;
                    requestPack.content[5+c_size*11] = (int16_t)(10 * -180.0f) >> 8;
                } else {
                    requestPack.content[4+c_size*11] = (int16_t)(10 * Syncsend[i].angle) & 0xFF;
                    requestPack.content[5+c_size*11] = (int16_t)(10 * Syncsend[i].angle) >> 8;
                }
                requestPack.content[6+c_size*11] = (uint16_t)Syncsend[i].velocity & 0xFF; //周期
                requestPack.content[7+c_size*11] = (uint16_t)Syncsend[i].velocity >> 8;
                requestPack.content[8+c_size*11] = Syncsend[i].t_acc & 0xFF;
                requestPack.content[9+c_size*11] = Syncsend[i].t_acc >> 8;
                requestPack.content[10+c_size*11] = Syncsend[i].t_dec & 0xFF;
                requestPack.content[11+c_size*11] = Syncsend[i].t_dec >> 8;
                requestPack.content[12+c_size*11] = Syncsend[i].power & 0xFF; //功率
                requestPack.content[13+c_size*11] = Syncsend[i].power >> 8;
                c_size++;
            }
        break;
        case MODE_SET_SERVO_ANGLE_MTURN:
        /* 同步命令设置舵机的角度(多圈模式) */
            requestPack.content_size = 3+servo_count*11;
            requestPack.content[0] = 13;
            requestPack.content[1] = 11;
            requestPack.content[2] = servo_count;
            for(int i = 0; i < servo_count; i++)
            {
                requestPack.content[3+c_size*11] = Syncsend[i].id;
                if (Syncsend[i].angle > 368640.0f) {
                    requestPack.content[4+c_size*11] = (int32_t)(10 * 368640.0f) & 0xFF;         // 角度
                    requestPack.content[5+c_size*11] = ((int32_t)(10 * 368640.0f) >> 8) & 0xFF;
                    requestPack.content[6+c_size*11] = ((int32_t)(10 * 368640.0f) >> 16) & 0xFF;
                    requestPack.content[7+c_size*11] = ((int32_t)(10 * 368640.0f) >> 24) & 0xFF;
                } else if (Syncsend[i].angle < -368640.0f) {
                    requestPack.content[4+c_size*11] = (int32_t)(10 * -368640.0f) & 0xFF;         // 角度
                    requestPack.content[5+c_size*11] = ((int32_t)(10 * -368640.0f) >> 8) & 0xFF;
                    requestPack.content[6+c_size*11] = ((int32_t)(10 * -368640.0f) >> 16) & 0xFF;
                    requestPack.content[7+c_size*11] = ((int32_t)(10 * -368640.0f) >> 24) & 0xFF;
                } else {
                    requestPack.content[4+c_size*11] = (int32_t)(10 * Syncsend[i].angle) & 0xFF;         // 角度
                    requestPack.content[5+c_size*11] = ((int32_t)(10 * Syncsend[i].angle) >> 8) & 0xFF;
                    requestPack.content[6+c_size*11] = ((int32_t)(10 * Syncsend[i].angle) >> 16) & 0xFF;
                    requestPack.content[7+c_size*11] = ((int32_t)(10 * Syncsend[i].angle) >> 24) & 0xFF;
                }
                requestPack.content[8+c_size*11] = Syncsend[i].interval_multi & 0xFF; //周期
                requestPack.content[9+c_size*11] = (Syncsend[i].interval_multi >> 8) & 0xFF;
                requestPack.content[10+c_size*11] = (Syncsend[i].interval_multi >> 16) & 0xFF;
                requestPack.content[11+c_size*11] = (Syncsend[i].interval_multi >> 24) & 0xFF;
                requestPack.content[12+c_size*11] = Syncsend[i].power & 0xFF; //功率
                requestPack.content[13+c_size*11] = Syncsend[i].power >> 8;
                c_size++;
            }
        break;
        case MODE_SET_SERVO_ANGLE_MTURN_BY_INTERVAL:
        /* 同步命令设置舵机的角度(多圈模式, 指定周期) */
            requestPack.content_size = 3+servo_count*15;
            requestPack.content[0] = 14;
            requestPack.content[1] = 15;
            requestPack.content[2] = servo_count;
            for(int i = 0; i < servo_count; i++)
            {
                requestPack.content[3+c_size*15] = Syncsend[i].id;
                if (Syncsend[i].angle > 368640.0f) {
                    requestPack.content[4+c_size*15] = (int32_t)(10 * 368640.0f) & 0xFF;         // 角度
                    requestPack.content[5+c_size*15] = ((int32_t)(10 * 368640.0f) >> 8) & 0xFF;
                    requestPack.content[6+c_size*15] = ((int32_t)(10 * 368640.0f) >> 16) & 0xFF;
                    requestPack.content[7+c_size*15] = ((int32_t)(10 * 368640.0f) >> 24) & 0xFF;
                } else if (Syncsend[i].angle < -368640.0f) {
                    requestPack.content[4+c_size*15] = (int32_t)(10 * -368640.0f) & 0xFF;         // 角度
                    requestPack.content[5+c_size*15] = ((int32_t)(10 * -368640.0f) >> 8) & 0xFF;
                    requestPack.content[6+c_size*15] = ((int32_t)(10 * -368640.0f) >> 16) & 0xFF;
                    requestPack.content[7+c_size*15] = ((int32_t)(10 * -368640.0f) >> 24) & 0xFF;
                } else {
                    requestPack.content[4+c_size*15] = (int32_t)(10 * Syncsend[i].angle) & 0xFF;         // 角度
                    requestPack.content[5+c_size*15] = ((int32_t)(10 * Syncsend[i].angle) >> 8) & 0xFF;
                    requestPack.content[6+c_size*15] = ((int32_t)(10 * Syncsend[i].angle) >> 16) & 0xFF;
                    requestPack.content[7+c_size*15] = ((int32_t)(10 * Syncsend[i].angle) >> 24) & 0xFF;
                }
                requestPack.content[8+c_size*15] = Syncsend[i].interval_multi & 0xFF; //周期
                requestPack.content[9+c_size*15] = (Syncsend[i].interval_multi >> 8) & 0xFF;
                requestPack.content[10+c_size*15] = (Syncsend[i].interval_multi >> 16) & 0xFF;
                requestPack.content[11+c_size*15] = (Syncsend[i].interval_multi >> 24) & 0xFF;
                requestPack.content[12+c_size*15] = Syncsend[i].t_acc & 0xFF;
                requestPack.content[13+c_size*15] = Syncsend[i].t_acc >> 8;
                requestPack.content[14+c_size*15] = Syncsend[i].t_dec & 0xFF;
                requestPack.content[15+c_size*15] = Syncsend[i].t_dec >> 8;
                requestPack.content[16+c_size*15] = Syncsend[i].power & 0xFF; //功率
                requestPack.content[17+c_size*15] = Syncsend[i].power >> 8;
                c_size++;
            }
        break;
        case MODE_SET_SERVO_ANGLE_MTURN_BY_VELOCITY:
        /* 同步命令设置舵机的角度(多圈模式, 指定转速) */
            requestPack.content_size = 3+servo_count*13;
            requestPack.content[0] = 15;
            requestPack.content[1] = 13;
            requestPack.content[2] = servo_count;
            for(int i = 0; i < servo_count; i++)
            {
                requestPack.content[3+c_size*13] = Syncsend[i].id;
                if (Syncsend[i].angle > 368640.0f) {
                    requestPack.content[4+c_size*13] = (int32_t)(10 * 368640.0f) & 0xFF;         // 角度
                    requestPack.content[5+c_size*13] = ((int32_t)(10 * 368640.0f) >> 8) & 0xFF;
                    requestPack.content[6+c_size*13] = ((int32_t)(10 * 368640.0f) >> 16) & 0xFF;
                    requestPack.content[7+c_size*13] = ((int32_t)(10 * 368640.0f) >> 24) & 0xFF;
                } else if (Syncsend[i].angle < -368640.0f) {
                    requestPack.content[4+c_size*13] = (int32_t)(10 * -368640.0f) & 0xFF;         // 角度
                    requestPack.content[5+c_size*13] = ((int32_t)(10 * -368640.0f) >> 8) & 0xFF;
                    requestPack.content[6+c_size*13] = ((int32_t)(10 * -368640.0f) >> 16) & 0xFF;
                    requestPack.content[7+c_size*13] = ((int32_t)(10 * -368640.0f) >> 24) & 0xFF;
                } else {
                    requestPack.content[4+c_size*13] = (int32_t)(10 * Syncsend[i].angle) & 0xFF;         // 角度
                    requestPack.content[5+c_size*13] = ((int32_t)(10 * Syncsend[i].angle) >> 8) & 0xFF;
                    requestPack.content[6+c_size*13] = ((int32_t)(10 * Syncsend[i].angle) >> 16) & 0xFF;
                    requestPack.content[7+c_size*13] = ((int32_t)(10 * Syncsend[i].angle) >> 24) & 0xFF;
                }
                requestPack.content[8+c_size*13] = (uint16_t)Syncsend[i].velocity & 0xFF; //周期
                requestPack.content[9+c_size*13] = (uint16_t)Syncsend[i].velocity >> 8;
                requestPack.content[10+c_size*13] = Syncsend[i].t_acc & 0xFF;
                requestPack.content[11+c_size*13] = Syncsend[i].t_acc >> 8;
                requestPack.content[12+c_size*13] = Syncsend[i].t_dec & 0xFF;
                requestPack.content[13+c_size*13] = Syncsend[i].t_dec >> 8;
                requestPack.content[14+c_size*13] = Syncsend[i].power & 0xFF; //功率
                requestPack.content[15+c_size*13] = Syncsend[i].power >> 8;
                c_size++;
            }
        break;
        case MODE_Query_SERVO_Monitor:
        /* 同步命令读取舵机的数据*/
            requestPack.content_size = 3+servo_count;
            requestPack.content[0] = 22;
            requestPack.content[1] = 1;
            requestPack.content[2] = servo_count;
            for(int i = 0; i < servo_count; i++)
            {
                requestPack.content[3+i] = Syncsend[i].id;
            }
        break;
    default:
        break;
    }

    sendPack();

}

// 接收舵机同步命令下每个舵机的数据
FSUS_STATUS FSUS_Protocol::recvQuerySyncCommand(FSUS_SERVO_COUNT_T servo_count, FSUS_ServoMonitor Syncmonitor[]) {
    FSUS_STATUS status;
    double temp; // 温度数据转换
    int packet_count = 0;

    while (packet_count < servo_count) {
        status = recvPack();

        if (status != FSUS_STATUS_SUCCESS) {
            // 记录错误，但继续处理其他数据包
            Syncmonitor[packet_count].status = 256;
            packet_count++;
            continue;
        }

        // 检查数据包长度
        if (sizeof(responsePack.content) < 16) {
            return FSUS_STATUS_ERRO;  // 返回错误
        }

        // 解析当前数据包内容
        Syncmonitor[packet_count].id = responsePack.content[0];
        Syncmonitor[packet_count].voltage = (int16_t)((responsePack.content[2] << 8) | responsePack.content[1]);
        Syncmonitor[packet_count].current = (int16_t)((responsePack.content[4] << 8) | responsePack.content[3]);
        Syncmonitor[packet_count].power = (int16_t)((responsePack.content[6] << 8) | responsePack.content[5]);
        Syncmonitor[packet_count].temperature = (int16_t)((responsePack.content[8] << 8) | responsePack.content[7]);

        // 温度计算
        temp = (double)Syncmonitor[packet_count].temperature;
        if (temp > 0 && temp < 4096) {
            Syncmonitor[packet_count].temperature =
                1 / (log(temp / (4096.0 - temp)) / 3435.0 + 1 / (273.15 + 25)) - 273.15;
        } else {
            Syncmonitor[packet_count].temperature = -999.0;  // 默认错误值
        }

        Syncmonitor[packet_count].status = (uint16_t)responsePack.content[9];
        Syncmonitor[packet_count].angle = (int32_t)((responsePack.content[13] << 24) |
                                                    (responsePack.content[12] << 16) |
                                                    (responsePack.content[11] << 8) |
                                                    responsePack.content[10]);
        Syncmonitor[packet_count].angle = (float)Syncmonitor[packet_count].angle / 10.0f;
        Syncmonitor[packet_count].circle_count = (int16_t)((responsePack.content[15] << 8) | responsePack.content[14]);
        // 完成一组数据包解析，计数加一
        packet_count++;

        // 重置 pkg 状态以接收下一组数据
        responsePack.recv_status = 0;
    }
    return FSUS_STATUS_SUCCESS;
}















