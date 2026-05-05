#include "locator.h"
#include <stdlib.h>
#include <math.h>
#include "encoder.h"
#include "xv7011.h"
#include "usart.h"
#include "tim.h"
#include "filter.h"
#define ENCODER_NOISE_THRESHOLD 1
//数据格式变换使用到的定义
#define BYTE0(dwTemp)       ( *( (char *)(&dwTemp) + 0) )
#define BYTE1(dwTemp)       ( *( (char *)(&dwTemp) + 1) )
#define BYTE2(dwTemp)       ( *( (char *)(&dwTemp) + 2) )
#define BYTE3(dwTemp)       ( *( (char *)(&dwTemp) + 3) )
static void AngleNormal(float *angle);
static float Angle2Rad(float angle);

LocatorDataTypedef locator = {0, 0, ORIGINAL_X, ORIGINAL_Y, ORIGINAL_ANGLE};
LocatorDebugTypedef locator_debug = {0, 0, 0, 0, 0};
static float locator_prev_yaw = ORIGINAL_ANGLE;
static uint8_t lidar_pose_filter_ready = 0;
static float lidar_filter_x = ORIGINAL_X;
static float lidar_filter_y = ORIGINAL_Y;
static float lidar_filter_yaw = ORIGINAL_ANGLE;

float GYRO_OFFSET = 0;//陀螺仪偏移量

//定位仪的初始化，包括编码器、vx7011、USART1、TIM3、窗口滤波器结构体的初始化
void Locator_Init(void)
{
    Encoder_Init_TIM2();	 //编码器1初始化
	Encoder_Init_TIM4();	 //编码器2初始化
    XV7011_Init();
    UASRT1_Init(1152000);     //串口初始化为1152000
    TIMER_TASK_TIM3_Init();  //100us读取一次陀螺仪数据,二者都需要减一后赋值
    while(locatorInitflag) {}//等待陀螺仪偏移量、窗口滤波器结构体完成初始化
    Locator_ResetPose(&locator);
}

int max_lost=0;
int min_lost=0;

void Locator_ResetPose(LocatorDataTypedef *locator)
{
    locator->dis_p = 0.0f;
    locator->dis_q = 0.0f;
    locator->pos_x = ORIGINAL_X;
    locator->pos_y = ORIGINAL_Y;
    locator->yaw = ORIGINAL_ANGLE;
    locator_prev_yaw = ORIGINAL_ANGLE;
    lidar_pose_filter_ready = 0;
    lidar_filter_x = ORIGINAL_X;
    lidar_filter_y = ORIGINAL_Y;
    lidar_filter_yaw = ORIGINAL_ANGLE;
    max_lost = 0;
    min_lost = 0;

    TIM2_Encoder_Read();
    TIM4_Encoder_Read();

    locator_debug.enc1_cnt = 0;
    locator_debug.enc2_cnt = 0;
    locator_debug.dis_p_raw = 0.0f;
    locator_debug.dis_q_raw = 0.0f;
    locator_debug.rotation_correction = 0.0f;
}

//读出xv7011的数据，并进行滤波与积分
void Locator_ApplyLidarPose(LocatorDataTypedef *locator, float x, float y, float yaw)
{
    float dx;
    float dy;
    float dyaw;

    if ((x > LIDAR_POSE_VALID_LIMIT) || (x < -LIDAR_POSE_VALID_LIMIT) ||
        (y > LIDAR_POSE_VALID_LIMIT) || (y < -LIDAR_POSE_VALID_LIMIT))
    {
        return;
    }

    AngleNormal(&yaw);

    if (lidar_pose_filter_ready == 0)
    {
        lidar_filter_x = x;
        lidar_filter_y = y;
        lidar_filter_yaw = yaw;
        lidar_pose_filter_ready = 1;
    }
    else
    {
        dx = x - lidar_filter_x;
        dy = y - lidar_filter_y;
        dyaw = yaw - lidar_filter_yaw;
        AngleNormal(&dyaw);

        if ((fabsf(dx) > LIDAR_POSE_SNAP_DISTANCE) || (fabsf(dy) > LIDAR_POSE_SNAP_DISTANCE))
        {
            lidar_filter_x = x;
            lidar_filter_y = y;
        }
        else
        {
            lidar_filter_x += LIDAR_POSE_FILTER_ALPHA * dx;
            lidar_filter_y += LIDAR_POSE_FILTER_ALPHA * dy;
        }

        if (fabsf(dyaw) > LIDAR_YAW_SNAP_DEG)
        {
            lidar_filter_yaw = yaw;
        }
        else
        {
            lidar_filter_yaw += LIDAR_YAW_FILTER_ALPHA * dyaw;
        }
        AngleNormal(&lidar_filter_yaw);
    }

    locator->pos_x = lidar_filter_x;
    locator->pos_y = lidar_filter_y;
    locator->yaw = lidar_filter_yaw;
    locator->dis_p = 0.0f;
    locator->dis_q = 0.0f;
    locator_prev_yaw = locator->yaw;
    locator_debug.dis_p_raw = 0.0f;
    locator_debug.dis_q_raw = 0.0f;
    locator_debug.rotation_correction = 0.0f;
}

void Locator_Filter_ReadYaw(LocatorDataTypedef *locator)
{
    int32_t gyro;//原始数据
    float gyro_filt;//滤波后的数据
    float gyro_err;
    float yaw_rate;
    float abs_yaw_rate;

    XV7011_ReadData32(&gyro);//读出
    gyro_filt = WindowFilter(&Gyro_Window, gyro);//滤波
    
            if(gyro_filt >= 8388000 )
    {
        max_lost++;
    }
        if(gyro_filt <= -8388000 )
    {
        min_lost++;
    }

    // 先用当前偏置估计误差，再在低角速度区慢速跟踪偏置，避免静止自增
    gyro_err = gyro_filt - GYRO_OFFSET;
    if (fabsf(gyro_err) < GYRO_BIAS_UPDATE_GATE)
    {
        GYRO_OFFSET += GYRO_BIAS_ADAPT_ALPHA * gyro_err;
        gyro_err = gyro_filt - GYRO_OFFSET;
    }

    // 逆时针为正
    yaw_rate = -gyro_err;

    // 软死区：保留小角速度连续性，避免硬阈值导致动态累计丢失
    abs_yaw_rate = fabsf(yaw_rate);
    if (abs_yaw_rate <= NOISE_FILTERDATA)
    {
        return;
    }
    yaw_rate = (yaw_rate > 0.0f ? 1.0f : -1.0f) * (abs_yaw_rate - NOISE_FILTERDATA);

    if (yaw_rate < 0.0f)
    {
        locator->yaw += yaw_rate * GYRO_SCALE_FACTOR_Z;
    }
    else
    {
        locator->yaw += yaw_rate * GYRO_SCALE_FACTOR_F;
    }
}


//读入编码器的数值，与此时的姿态角计算新的空间坐标系中的坐标
void Locator_Calculate(LocatorDataTypedef *locator)
{
    float angleCal = locator->yaw + OFFSET_ANGLE;
    AngleNormal(&angleCal);

	// --- 计算本周期 yaw 变化量 ---
	float dYaw = locator->yaw - locator_prev_yaw;

	// 处理跨越 ±180° 的边界跳变
	if (dYaw > 180.0f)  dYaw -= 360.0f;
	if (dYaw <= -180.0f) dYaw += 360.0f;

	float dTheta = Angle2Rad(dYaw);
	locator_prev_yaw = locator->yaw;

    // 读取编码器
    int encoder1 = TIM2_Encoder_Read();
    int encoder2 = TIM4_Encoder_Read();

    // 死区滤波
    if (abs(encoder1) > ENCODER_NOISE_THRESHOLD) {
        locator_debug.dis_p_raw = (float)encoder1 * ENCODER_SCALE_FACTOR_P;
    } else {
        locator_debug.dis_p_raw = 0;
    }

    if (abs(encoder2) > ENCODER_NOISE_THRESHOLD) {
        locator_debug.dis_q_raw = -(float)encoder2 * ENCODER_SCALE_FACTOR_Q;
    } else {
        locator_debug.dis_q_raw = 0;
    }

    locator->dis_p = locator_debug.dis_p_raw + locator_debug.dis_q_raw * ENC_CROSS_P_FROM_Q;
    locator->dis_q = locator_debug.dis_q_raw + locator_debug.dis_p_raw * ENC_CROSS_Q_FROM_P;

    locator_debug.enc1_cnt = encoder1;
    locator_debug.enc2_cnt = encoder2;

    // --- 偏心补偿：消除码盘不在旋转中心带来的虚假位移 ---
    // 推导见注释：码盘在 (0, -L) 处自转 dTheta，P/Q轴各引入 ±L*dθ/√2 的误差
    float correction = LOCATOR_OFFSET_L * dTheta * INV_SQRT2 * ROTATION_COMP_GAIN;  // L * dθ / √2
    locator->dis_p -= correction;
    locator->dis_q += correction;
    locator_debug.rotation_correction = correction;

    // 坐标变换（与原来完全相同）
    locator->pos_x += locator->dis_p * arm_cos_f32(Angle2Rad(angleCal))
                    - locator->dis_q * arm_sin_f32(Angle2Rad(angleCal));
    locator->pos_y += locator->dis_p * arm_sin_f32(Angle2Rad(angleCal))
                    + locator->dis_q * arm_cos_f32(Angle2Rad(angleCal));
}


//使用DMA将定位仪数据从USART1发送出去
void Locator_USART_SendData(LocatorDataTypedef *locator)
{
    uint8_t i;
    uint8_t dataSum = 0;
	
	AngleNormal(&(locator->yaw));

    USART1_DMA_TX_BUFFER[0] = 'P';
    USART1_DMA_TX_BUFFER[1] = 'G';
    /*发送x坐标值*/
    USART1_DMA_TX_BUFFER[2] = BYTE0(locator->pos_x);
    USART1_DMA_TX_BUFFER[3] = BYTE1(locator->pos_x);
    USART1_DMA_TX_BUFFER[4] = BYTE2(locator->pos_x);
    USART1_DMA_TX_BUFFER[5] = BYTE3(locator->pos_x);
    /*发送y坐标值*/
    USART1_DMA_TX_BUFFER[6] = BYTE0(locator->pos_y);
    USART1_DMA_TX_BUFFER[7] = BYTE1(locator->pos_y);
    USART1_DMA_TX_BUFFER[8] = BYTE2(locator->pos_y);
    USART1_DMA_TX_BUFFER[9] = BYTE3(locator->pos_y);
    /*发送机器人姿态角*/
    USART1_DMA_TX_BUFFER[10] = BYTE0(locator->yaw);
    USART1_DMA_TX_BUFFER[11] = BYTE1(locator->yaw);
    USART1_DMA_TX_BUFFER[12] = BYTE2(locator->yaw);
    USART1_DMA_TX_BUFFER[13] = BYTE3(locator->yaw);

    dataSum = 0;
    for (i = 0; i < 14; i++)
        dataSum += USART1_DMA_TX_BUFFER[i]; //和校验
    USART1_DMA_TX_BUFFER[14] = dataSum;

    UASRT1_DMA_TX(); // DMA发送以实现程序并行，发送14个字节耗时水平至少1.2ms
}

/**
 *@brief 将角度归一化到零周期(-180°，180°]
 *@param angle：输入角度值
 *@note
 */
static void AngleNormal(float *angle)
{
	while(*angle > 180)
	{
		*angle -= 360;
	}
	while(*angle <= -180)
	{
		*angle += 360;
	}
}

/**
 *@brief 将角度转化为弧度制
 *@param angle：输入角度值
 *@note
 */
static float Angle2Rad(float angle)
{
	return angle * 0.01745329252f; //pi/180
}
