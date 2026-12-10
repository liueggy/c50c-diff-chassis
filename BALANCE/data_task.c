#include "data_task.h"
#include "chassis_uart_control.h"

//用于发送数据的结构体
SEND_DATA Send_Data;
SEND_AutoCharge_DATA Send_AutoCharge_Data;

S21C_SensorData_t s21c_board = { 
	.rangerA = 5,
	.rangerB = 5,
	.rangerC = 5,
	.rangerD = 5,
	.rangerE = 5,
	.rangerF = 5,
};

//超声波数据
#define RangerFRAME_HEAD 0xFA
#define RangerFRAME_TAIL 0xFC
#define RangerFRAME_LEN 19
static uint8_t rangerbuffer[RangerFRAME_LEN];

/**************************************************************************
Function: Robot Data Transmission Task: Sending robot status, IMU, speed, and other information to various interfaces.
Input   : none
Output  : none
函数功能： 机器人数据发送任务,向各个接口发送机器人的状态,imu,速度等信息
入口参数：无
返回  值：无
**************************************************************************/
TaskHandle_t data_TaskHandle = NULL;

unsigned char chassis_telem[CHASSIS_TELEM_SIZE];
unsigned char chassis_link_info[6];

#if CHASSIS_ENABLED
extern volatile uint32_t damiao_position_bits;
extern volatile uint32_t damiao_reply_count;

static uint8_t Damiao_SendPosition(float position, float speed, uint8_t special)
{
    CanTxMsg message = {0};
    message.StdId = 0x101U;
    message.IDE = CAN_Id_Standard;
    message.RTR = CAN_RTR_Data;
    message.DLC = 8U;
    if (special)
    {
        memset(message.Data, 0xff, 7U);
        message.Data[7] = special;
    }
    else
    {
        memcpy(message.Data, &position, 4U);
        memcpy(message.Data + 4, &speed, 4U);
    }
    return CAN_Transmit(CAN1, &message);
}

/* One relative step per hold. A release, timeout or stale reply exits motion. */
static uint8_t Damiao_JogStep(uint32_t now, uint8_t fresh, uint32_t position_bits, uint8_t poll_due)
{
    static uint8_t state, mailbox, position_done;
    static int8_t direction;
    static uint8_t active_mode, active_owner;
    static float speed;
    static uint32_t sent_seq;
    static uint32_t started, last_disable;
    static float target;
    float position;
    ChassisGimbalCommand command;
    uint8_t owner, mode;
    int8_t request;
    taskENTER_CRITICAL();
    ChassisControl_DamiaoCommand(now, &command);
    owner = ChassisControl_Source();
    taskEXIT_CRITICAL();
    mode = command.mode;
    request = mode == CHASSIS_GIMBAL_MODE_JOG ? command.jog :
              mode == CHASSIS_GIMBAL_MODE_VEL ? (command.vel_rad_s > 0.0f ? 1 : -1) :
              mode == CHASSIS_GIMBAL_MODE_POS ? 1 : 0;
    memcpy(&position, &position_bits, sizeof(position));
    if (state == 2U && !position_done && CAN_TransmitStatus(CAN1, mailbox) == CAN_TxStatus_Ok)
        position_done = 1U;
    if (state == 1U || state == 2U)
    {
        if (!fresh || request != direction || mode != active_mode || owner != active_owner ||
            (mode == CHASSIS_GIMBAL_MODE_JOG && now - started >= 650U) ||
            position < -2.95f || position > 2.95f ||
            (mode == CHASSIS_GIMBAL_MODE_VEL &&
             ((direction > 0 && position >= 2.94f) || (direction < 0 && position <= -2.94f))) ||
            (!position_done && CAN_TransmitStatus(CAN1, mailbox) == CAN_TxStatus_Failed))
        {
            if (!position_done && CAN_TransmitStatus(CAN1, mailbox) == CAN_TxStatus_Pending)
                CAN_CancelTransmit(CAN1, mailbox);
            state = 3U;
            last_disable = now - 100U;
        }
        else if ((state == 1U || (!poll_due && mode != CHASSIS_GIMBAL_MODE_JOG && sent_seq != command.seq)) &&
                 (position_done || CAN_TransmitStatus(CAN1, mailbox) == CAN_TxStatus_Ok))
        {
            uint8_t position_mailbox;
            if (mode == CHASSIS_GIMBAL_MODE_POS)
            {
                target = command.target_rad;
                speed = command.speed_rad_s;
            }
            else if (mode == CHASSIS_GIMBAL_MODE_VEL)
            {
                /* Short position horizon on a motor kept in position mode. */
                target = position + command.vel_rad_s * 0.15f;
                if (target > 2.95f) target = 2.95f;
                if (target < -2.95f) target = -2.95f;
                speed = command.vel_rad_s > 0 ? command.vel_rad_s : -command.vel_rad_s;
            }
            position_mailbox = Damiao_SendPosition(target, speed, 0U);
            if (position_mailbox != CAN_TxStatus_NoMailBox)
            {
                mailbox = position_mailbox;
                position_done = 0U;
                sent_seq = command.seq;
                state = 2U;
            }
        }
    }
    if (state == 3U)
    {
        if (now - last_disable >= 100U)
        {
            last_disable = now;
            mailbox = Damiao_SendPosition(0.0f, 0.0f, 0xFDU);
            if (mailbox != CAN_TxStatus_NoMailBox) state = 4U;
        }
        return 0U;
    }
    if (state == 4U)
    {
        uint8_t result = CAN_TransmitStatus(CAN1, mailbox);
        if (result == CAN_TxStatus_Pending && now - last_disable >= 100U)
        {
            CAN_CancelTransmit(CAN1, mailbox);
            state = 3U;
        }
        else if (result == CAN_TxStatus_Failed) state = 3U;
        else if (result == CAN_TxStatus_Ok) state = 5U;
        return 0U;
    }
    if (state == 5U && request == 0) state = 0U;
    if (state == 0U && request != 0 && fresh)
    {
        target = mode == CHASSIS_GIMBAL_MODE_JOG ? position + 0.05f * request : position;
        speed = 0.2f;
        /* Bench range in drive coordinates. This is not calibrated travel. */
        if (position < -2.95f || position > 2.95f || target < -2.95f || target > 2.95f) return 1U;
        mailbox = Damiao_SendPosition(0.0f, 0.0f, 0xFCU);
        if (mailbox == CAN_TxStatus_NoMailBox) return 1U;
        active_mode = mode;
        active_owner = owner;
        direction = request;
        started = now;
        position_done = 0U;
        state = 1U;
    }
    return state != 1U && (state != 2U || position_done);
}

static void Damiao_DiagnosticStep(uint8_t *frame, uint32_t now)
{
    static uint32_t last_poll, last_reply, seen_count;
    uint32_t bits, count;
    uint8_t i;
    taskENTER_CRITICAL();
    bits = damiao_position_bits;
    count = damiao_reply_count;
    taskEXIT_CRITICAL();
    if (count != seen_count)
    {
        seen_count = count;
        last_reply = now;
    }
    if (Damiao_JogStep(now, (uint8_t)(seen_count != 0U && now - last_reply < 350U), bits, now - last_poll >= 200U) &&
        now - last_poll >= 200U)
    {
        CanTxMsg request = {0};
        request.StdId = 0x7FFU;
        request.IDE = CAN_Id_Standard;
        request.RTR = CAN_RTR_Data;
        request.DLC = 4U;
        request.Data[0] = 1U;
        request.Data[2] = 0x33U;
        request.Data[3] = 0x51U;
        last_poll = now;
        (void)CAN_Transmit(CAN1, &request);
    }
    frame[0] = 0x5CU;
    frame[1] = 0x80U | (uint8_t)(seen_count != 0U && now - last_reply < 800U);
    for (i = 0; i < 4U; ++i) frame[i + 2U] = (uint8_t)(bits >> (8U * i));
    frame[6] = (uint8_t)count;
    frame[7] = 0U;
    for (i = 0; i < 7U; ++i) frame[7] ^= frame[i];
    frame[8] = 0xA7U;
}
#endif

void data_task(void *pvParameters)
{
	 u32 lastWakeTime = getSysTickCnt();
	
   while(1)
    {	
			//The task is run at 20hz
			//此任务以20Hz的频率运行
			vTaskDelayUntil(&lastWakeTime, F2T(DATA_TASK_RATE));
			//Assign the data to be sent
			//对要进行发送的数据进行赋值
			data_transition(); 
			Usart1_SendTask();
			Usart3_SendTask();
#if CHASSIS_ENABLED
            {
                uint8_t packet[CHASSIS_TELEM_SIZE + 6 + 9], i;
                for (i=0; i<CHASSIS_TELEM_SIZE; ++i) packet[i]=chassis_telem[i];
                for (i=0; i<6; ++i) packet[CHASSIS_TELEM_SIZE+i]=chassis_link_info[i];
                Damiao_DiagnosticStep(&packet[CHASSIS_TELEM_SIZE + 6], getSysTickCnt());
                ChassisBluetooth_SendTelemetry(packet, sizeof(packet));
            }
#endif
#if !CHASSIS_ENABLED
			CAN1_SendTask();
#endif
		}
}

/**************************************************************************
Functionality: Perform BCC (Block Check Character) verification on the input array and specified length
Input Parameters: Array start address, length to be verified
Return Value: BCC verification result
Author: WHEELTEC
函数功能：将传入的数组和校验的长度进行BCC校验
入口参数：数组首地址,要检验的长度
返回  值：bcc校验结果
作    者：WHEELTEC
**************************************************************************/
uint8_t Check_BCC(const uint8_t *data, uint16_t length) {
    uint8_t bcc = 0;
    for (uint16_t i = 0; i < length; i++) {
        bcc ^= data[i];
    }
    return bcc;
}

/**************************************************************************
Function: The data sent by the serial port is assigned
Input   : none
Output  : none
函数功能：串口发送的数据进行赋值
入口参数：无
返回  值：无
**************************************************************************/
static void data_transition(void)
{
	Send_Data.Sensor_Str.Frame_Header = FRAME_HEADER; //Frame_header //帧头
	Send_Data.Sensor_Str.Frame_Tail = FRAME_TAIL;     //Frame_tail //帧尾
	
	//根据车型的不同运行相对应的运动学正解函数,获取机器人3轴计算速度
	float *vel;
	#if defined AKM_CAR || defined DIFF_CAR
		vel = Kinematics_akm_diff(robot.MOTOR_A.Encoder,robot.MOTOR_B.Encoder);
	#elif defined MEC_CAR || defined _4WD_CAR
		vel = Kinematics_mec_4wd(robot.MOTOR_A.Encoder,robot.MOTOR_B.Encoder,robot.MOTOR_C.Encoder,robot.MOTOR_D.Encoder);
	#elif defined OMNI_CAR
		vel = Kinematics_omni(robot.MOTOR_A.Encoder,robot.MOTOR_B.Encoder,robot.MOTOR_C.Encoder);
	#endif
	
	//Forward kinematics solution, from the current speed of each wheel to calculate the current speed of the three axis
	//运动学正解，从各车轮当前速度求出三轴当前速度
	Send_Data.Sensor_Str.Vel.X_speed = vel[0]*1000; //小车x轴速度,扩大1000倍发送
	Send_Data.Sensor_Str.Vel.Y_speed = vel[1]*1000; //小车y轴速度,扩大1000倍发送
	Send_Data.Sensor_Str.Vel.Z_speed = vel[2]*1000; //小车z轴速度,扩大1000倍发送
	
	//The acceleration of the triaxial acceleration //加速度计三轴加速度
	Send_Data.Sensor_Str.Accelerometer.X_data= imu.accel.y; //The accelerometer Y-axis is converted to the ros coordinate X axis //加速度计Y轴转换到ROS坐标X轴
	Send_Data.Sensor_Str.Accelerometer.Y_data=-imu.accel.x; //The accelerometer X-axis is converted to the ros coordinate y axis //加速度计X轴转换到ROS坐标Y轴
	Send_Data.Sensor_Str.Accelerometer.Z_data= imu.accel.z; //The accelerometer Z-axis is converted to the ros coordinate Z axis //加速度计Z轴转换到ROS坐标Z轴
	
	//The Angle velocity of the triaxial velocity //角速度计三轴角速度
	Send_Data.Sensor_Str.Gyroscope.X_data= imu.gyro.y; //The Y-axis is converted to the ros coordinate X axis //角速度计Y轴转换到ROS坐标X轴
	Send_Data.Sensor_Str.Gyroscope.Y_data=-imu.gyro.x; //The X-axis is converted to the ros coordinate y axis //角速度计X轴转换到ROS坐标Y轴
	
	if( 0 == robot_control.FlagStop ) 
		//If the motor control bit makes energy state, the z-axis velocity is sent normall
	  //如果电机控制位使能状态，那么正常发送Z轴角速度
		Send_Data.Sensor_Str.Gyroscope.Z_data=imu.gyro.z;  
	else  
		//If the robot is static (motor control dislocation), the z-axis is 0
    //如果机器人是静止的（电机控制位失能），那么发送的Z轴角速度为0		
		Send_Data.Sensor_Str.Gyroscope.Z_data=0;  
	
	//Battery voltage (this is a thousand times larger floating point number, which will be reduced by a thousand times as well as receiving the data).
	//电池电压(这里将浮点数放大一千倍传输，相应的在接收端在接收到数据后也会缩小一千倍)
	Send_Data.Sensor_Str.Power_Voltage = robot.voltage*1000; 
	
	Send_Data.buffer[0]=Send_Data.Sensor_Str.Frame_Header; //Frame_heade //帧头
	Send_Data.buffer[1]=robot_control.FlagStop; //Car software loss marker //小车软件失能标志位
	
	//The three-axis speed of / / car is split into two eight digit Numbers
	//小车三轴速度,各轴都拆分为两个8位数据再发送
	Send_Data.buffer[2]=Send_Data.Sensor_Str.Vel.X_speed >>8; 
	Send_Data.buffer[3]=Send_Data.Sensor_Str.Vel.X_speed ;    
	Send_Data.buffer[4]=Send_Data.Sensor_Str.Vel.Y_speed>>8;  
	Send_Data.buffer[5]=Send_Data.Sensor_Str.Vel.Y_speed;     
	Send_Data.buffer[6]=Send_Data.Sensor_Str.Vel.Z_speed >>8; 
	Send_Data.buffer[7]=Send_Data.Sensor_Str.Vel.Z_speed ;    
	
	//The acceleration of the triaxial axis of / / imu accelerometer is divided into two eight digit reams
	//IMU加速度计三轴加速度,各轴都拆分为两个8位数据再发送
	Send_Data.buffer[8]=Send_Data.Sensor_Str.Accelerometer.X_data>>8; 
	Send_Data.buffer[9]=Send_Data.Sensor_Str.Accelerometer.X_data;   
	Send_Data.buffer[10]=Send_Data.Sensor_Str.Accelerometer.Y_data>>8;
	Send_Data.buffer[11]=Send_Data.Sensor_Str.Accelerometer.Y_data;
	Send_Data.buffer[12]=Send_Data.Sensor_Str.Accelerometer.Z_data>>8;
	Send_Data.buffer[13]=Send_Data.Sensor_Str.Accelerometer.Z_data;
	
	//The axis of the triaxial velocity of the / /imu is divided into two eight digits
	//IMU角速度计三轴角速度,各轴都拆分为两个8位数据再发送
	Send_Data.buffer[14]=Send_Data.Sensor_Str.Gyroscope.X_data>>8;
	Send_Data.buffer[15]=Send_Data.Sensor_Str.Gyroscope.X_data;
	Send_Data.buffer[16]=Send_Data.Sensor_Str.Gyroscope.Y_data>>8;
	Send_Data.buffer[17]=Send_Data.Sensor_Str.Gyroscope.Y_data;
	Send_Data.buffer[18]=Send_Data.Sensor_Str.Gyroscope.Z_data>>8;
	Send_Data.buffer[19]=Send_Data.Sensor_Str.Gyroscope.Z_data;
	
	//Battery voltage, split into two 8 digit Numbers
	//电池电压,拆分为两个8位数据发送
	Send_Data.buffer[20]=Send_Data.Sensor_Str.Power_Voltage >>8; 
	Send_Data.buffer[21]=Send_Data.Sensor_Str.Power_Voltage; 

  //Data check digit calculation, Pattern 1 is a data check
  //数据校验位计算，模式1是发送数据校验
	Send_Data.buffer[22]=Check_BCC(Send_Data.buffer,22); 
	
	Send_Data.buffer[23]=Send_Data.Sensor_Str.Frame_Tail; //Frame_tail //帧尾
	
	///////////////////////自动回充相关变量赋值/////////////////////
	Send_AutoCharge_Data.AutoCharge_Str.Frame_Header = AutoCharge_HEADER;   //帧头赋值0x7C
	Send_AutoCharge_Data.AutoCharge_Str.Frame_Tail = AutoCharge_TAIL;		//帧尾赋值0x7F
	Send_AutoCharge_Data.AutoCharge_Str.Charging_Current = (short)charger.ChargingCurrent;//充电电流赋值
	
	Send_AutoCharge_Data.AutoCharge_Str.RED = charger.RED_STATE; //红外标志位赋值
	Send_AutoCharge_Data.AutoCharge_Str.Charging = charger.Charging; //是否在充电标志位赋值

	Send_AutoCharge_Data.buffer[0] = Send_AutoCharge_Data.AutoCharge_Str.Frame_Header;		//帧头0x7C
	Send_AutoCharge_Data.buffer[1] = Send_AutoCharge_Data.AutoCharge_Str.Charging_Current>>8;//充电电流高8位
	Send_AutoCharge_Data.buffer[2] = Send_AutoCharge_Data.AutoCharge_Str.Charging_Current;	//充电电流低8位
	Send_AutoCharge_Data.buffer[3] = Send_AutoCharge_Data.AutoCharge_Str.RED;				//是否接收到红外标志位
	Send_AutoCharge_Data.buffer[4] = Send_AutoCharge_Data.AutoCharge_Str.Charging;			//是否在充电标志位
	Send_AutoCharge_Data.buffer[5] = charger.AllowRecharge;									//自动回充的状态
	Send_AutoCharge_Data.buffer[6] = Check_BCC(Send_AutoCharge_Data.buffer,6);				//校验位
	Send_AutoCharge_Data.buffer[7] = Send_AutoCharge_Data.AutoCharge_Str.Frame_Tail;		//帧尾0x7F
	///////////////////////自动回充相关变量赋值/////////////////////
	
	////////////// 超声波数据帧 /////////////
	rangerbuffer[0] = RangerFRAME_HEAD;
	rangerbuffer[RangerFRAME_LEN-1] = RangerFRAME_TAIL;
	rangerbuffer[1] = (short)(s21c_board.rangerA*1000)>>8;
	rangerbuffer[2] = (short)(s21c_board.rangerA*1000);
	rangerbuffer[3] = (short)(s21c_board.rangerB*1000)>>8;
	rangerbuffer[4] = (short)(s21c_board.rangerB*1000);
	rangerbuffer[5] = (short)(s21c_board.rangerC*1000)>>8;
	rangerbuffer[6] = (short)(s21c_board.rangerC*1000);
	rangerbuffer[7] = (short)(s21c_board.rangerD*1000)>>8;
	rangerbuffer[8] = (short)(s21c_board.rangerD*1000);
	rangerbuffer[9] = (short)(s21c_board.rangerE*1000)>>8;
	rangerbuffer[10] = (short)(s21c_board.rangerE*1000);
	rangerbuffer[11] = (short)(s21c_board.rangerF*1000)>>8;
	rangerbuffer[12] = (short)(s21c_board.rangerF*1000);
	rangerbuffer[13] = 0;
	rangerbuffer[14] = 0;
	rangerbuffer[15] = 0;
	rangerbuffer[16] = 0;
	rangerbuffer[17] = Check_BCC(rangerbuffer,17);
#if CHASSIS_ENABLED
	{
		int ct_lA = (int)(robot.MOTOR_A.Encoder * 1000.0f);
		int ct_rA = (int)(robot.MOTOR_B.Encoder * 1000.0f);
		int ct_mv = (int)(robot.voltage * 1000.0f);
		int ct_ax = imu.accel.y, ct_ay = -imu.accel.x, ct_az = imu.accel.z;
		int ct_gx = imu.gyro.y,  ct_gy = -imu.gyro.x;
		int ct_gz = imu.gyro.z; /* Sensor feedback is independent of motor enable. */
		unsigned char ct_st = 0;
		unsigned char ct_uart = ChassisControl_Status();

		if (ct_uart == CHASSIS_UART_STATUS_ACTIVE)        ct_st |= 0x01;
		else if (ct_uart == CHASSIS_UART_STATUS_TIMEOUT)  ct_st |= 0x02;
		else if (ct_uart == CHASSIS_UART_STATUS_RX_ERROR) ct_st |= 0x04;
		else                                              ct_st |= 0x08;
		if (robot_control.FlagStop) ct_st |= 0x10;
		if (0 != EN)                ct_st |= 0x20;
		if (robot.LowPower)         ct_st |= 0x40;
		if (robot_check.errorflag)  ct_st |= 0x80;

		chassis_telem[0]  = CHASSIS_TELEM_HEADER;
		chassis_telem[1]  = ct_st;
		chassis_telem[2]  = (unsigned char)(ct_lA >> 8); chassis_telem[3]  = (unsigned char)ct_lA;
		chassis_telem[4]  = (unsigned char)(ct_rA >> 8); chassis_telem[5]  = (unsigned char)ct_rA;
		chassis_telem[6]  = (unsigned char)(ct_mv >> 8); chassis_telem[7]  = (unsigned char)ct_mv;
		chassis_telem[8]  = (unsigned char)(ct_ax >> 8); chassis_telem[9]  = (unsigned char)ct_ax;
		chassis_telem[10] = (unsigned char)(ct_ay >> 8); chassis_telem[11] = (unsigned char)ct_ay;
		chassis_telem[12] = (unsigned char)(ct_az >> 8); chassis_telem[13] = (unsigned char)ct_az;
		chassis_telem[14] = (unsigned char)(ct_gx >> 8); chassis_telem[15] = (unsigned char)ct_gx;
		chassis_telem[16] = (unsigned char)(ct_gy >> 8); chassis_telem[17] = (unsigned char)ct_gy;
		chassis_telem[18] = (unsigned char)(ct_gz >> 8); chassis_telem[19] = (unsigned char)ct_gz;
		chassis_telem[20] = Check_BCC(chassis_telem, 20);
		chassis_telem[21] = CHASSIS_TELEM_TAIL;
        chassis_link_info[0]=0x5B;
        chassis_link_info[1]=1;
        chassis_link_info[2]=ChassisControl_Source();
        chassis_link_info[3]=ct_uart;
        chassis_link_info[4]=Check_BCC(chassis_link_info,4);
        chassis_link_info[5]=0xA6;
	}
#endif

	////////////// 超声波数据帧 /////////////
}

/**************************************************************************
Function: Serial port 1 sends data
Input   : none
Output  : none
函数功能：串口1发送数据
入口参数：无
返回  值：无
**************************************************************************/
static void Usart1_SendTask(void)
{
  unsigned char i = 0;	
	
#if CHASSIS_ENABLED
	for(i=0; i<CHASSIS_TELEM_SIZE; i++)
	{
		uart1_send(chassis_telem[i]);
	}
    for (i=0; i<6; ++i) uart1_send(chassis_link_info[i]);
#else
	for(i=0; i<24; i++)
	{
		uart1_send(Send_Data.buffer[i]);
	}	 
#endif
	
	if( SysVal.HardWare_Ranger==1 )
	{
		for(i=0; i<RangerFRAME_LEN; i++)
		{
			uart1_send(rangerbuffer[i]);
		}	
	}
	
	if(SysVal.HardWare_charger==1 || SysVal.HardWare_Ranger==1)
	{
		//存在回充装备时，向上层发送自动回充相关变量
		for(i=0; i<8; i++)
		{
			uart1_send(Send_AutoCharge_Data.buffer[i]);
		}	
	}
}

/**************************************************************************
Function: Serial port 3 sends data
Input   : none
Output  : none
函数功能：串口3发送数据
入口参数：无
返回  值：无
**************************************************************************/
static void Usart3_SendTask(void)
{
  unsigned char i = 0;	
#if CHASSIS_ENABLED
	for(i=0; i<CHASSIS_TELEM_SIZE; i++)
	{
		uart3_send(chassis_telem[i]);
	}
    for (i=0; i<6; ++i) uart3_send(chassis_link_info[i]);
#else
	for(i=0; i<24; i++)
	{
		uart3_send(Send_Data.buffer[i]);
	}	 
#endif
	
	if( SysVal.HardWare_Ranger==1 )
	{
		for(i=0; i<RangerFRAME_LEN; i++)
		{
			uart3_send(rangerbuffer[i]);
		}	
	}
	
	if(SysVal.HardWare_charger==1 || SysVal.HardWare_Ranger==1)
	{
		//存在回充装备时，向上层发送自动回充相关变量
		for(i=0; i<8; i++)
		{
			uart3_send(Send_AutoCharge_Data.buffer[i]);
		}	
	}
}

/**************************************************************************
Function: CAN1 sends data
Input   : none
Output  : none
函数功能：CAN1发送数据
入口参数：无
返回  值：无
**************************************************************************/
#if !CHASSIS_ENABLED
static void CAN1_SendTask(void)
{
	u8 CAN_SENT[8],i;
	
	//24字节数据分3组发送,使用标准帧id 0x101 0x102 0x103
	for(i=0;i<8;i++)
	{
	  CAN_SENT[i]=Send_Data.buffer[i];
	}
	CAN1_Send_Num(0x101,CAN_SENT);
	
	for(i=0;i<8;i++)
	{
	  CAN_SENT[i]=Send_Data.buffer[i+8];
	}
	CAN1_Send_Num(0x102,CAN_SENT);
	
	for(i=0;i<8;i++)
	{
	  CAN_SENT[i]=Send_Data.buffer[i+16];
	}
	CAN1_Send_Num(0x103,CAN_SENT);
	
	//存在回充装备时，将回充相关配置数据发送到回充装备
	if(SysVal.HardWare_charger==1)
	{
		CAN_Send_AutoRecharge();
	}
}
#endif

/*-------------------- Positive kinematics correlation function for each vehicle model ------------------------*/
/*--------------------------------         各车型运动学正解相关函数          ------------------------------------*/
/**************************************************************************
Function Purpose: akm/diff Kinematic Analysis
Input Parameters: Left wheel speed, Right wheel speed, in meters per second (m/s)
Return Value: Robot's x, y, z velocities
Author: WHEELTEC
函数功能：阿克曼/差速 运动学正解
入口参数：左轮速度、右轮速度,单位 m/s
返回  值：机器人x、y、z三轴速度
作    者：WHEELTEC
**************************************************************************/
#if defined AKM_CAR || defined DIFF_CAR
static float* Kinematics_akm_diff(float motorA,float motorB)
{
	static float vel[3];
	//xyz三轴计算速度
	vel[0] = (motorA + motorB)/2.0f;
	vel[1] = 0;
	vel[2] = (motorB - motorA)/robot.HardwareParam.WheelSpacing;
	
	return vel;
}

/**************************************************************************
Function Purpose: mec/4wd Kinematic Analysis
Input Parameters: Robot's four-wheel speeds, in meters per second (m/s).
Return Value: Robot's x, y, z velocities
Author: WHEELTEC
函数功能：麦轮/四驱 运动学正解
入口参数：机器人四个轮的速度,单位 m/s
返回  值：机器人x、y、z三轴速度
作    者：WHEELTEC
**************************************************************************/
#elif defined MEC_CAR || defined _4WD_CAR
static float* Kinematics_mec_4wd(float motorA,float motorB,float motorC,float motorD)
{
	static float vel[3];
	//xyz三轴计算速度
	vel[0] = (motorA+motorB+motorC+motorD)/4.0f;
	vel[1] = (motorA-motorB+motorC-motorD)/4.0f;
	vel[2] = (-motorA-motorB+motorC+motorD)/4.0f/( robot.HardwareParam.WheelSpacing + robot.HardwareParam.AxleSpacing );
	
	return vel;
}

/**************************************************************************
Function Purpose: omni Kinematic Analysis
Input Parameters: Robot's three-wheel speeds, in meters per second (m/s).
Return Value: Robot's x, y, z velocities
Author: WHEELTEC
函数功能：全向轮 运动学正解
入口参数：机器人3个轮的速度,单位 m/s
返回  值：机器人x、y、z三轴速度
作    者：WHEELTEC
**************************************************************************/
#elif defined OMNI_CAR
static float* Kinematics_omni(float motorA,float motorB,float motorC)
{
	static float vel[3];
	//xyz三轴计算速度
	vel[0] = (motorC - motorB)/2.0f/robot.HardwareParam.X_PARAMETER;
	vel[1] = (motorA*2 - motorB - motorC)/3.0f;
	vel[2] = (motorA + motorB + motorC )/ 3.0f /robot.HardwareParam.TurnRadiaus;
	
	return vel;
}

#endif


