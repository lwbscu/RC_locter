#ifndef __LOCATOR_H
#define __LOCATOR_H

#include "sys.h"

#define PI 3.14159265358979f
#define INV_SQRT2 0.70710678f

// 定位仪轮子直径
#define LOCATOR_D 47.3f

// 定位仪坐标系在机器人坐标系中的位置与角度
// #define OFFSET_X     0
// #define OFFSET_Y     0
#define OFFSET_DIS 0 // 定位仪原点的距机器人坐标系原点的距离，当前版本未使用
#define OFFSET_ANGLE 225
#define LOCATOR_OFFSET_L 268.16f // 码盘轮延长线交点到底盘中心的距离（单位：mm），交点在车中心后方为正

// 机器人的初始位置与姿态
#define ORIGINAL_X 0
#define ORIGINAL_Y 0
#define ORIGINAL_ANGLE 0

// Manual correction factors learned from lidar-assisted online calibration.
#define LOCATOR_POS_X_CORR -1.035f
#define LOCATOR_POS_Y_CORR -1.0366f
#define LOCATOR_YAW_CORR_CCW 1.0f
#define LOCATOR_YAW_CORR_CW  1.0f
#define LOCATOR_YAW_CORR     1.0f

// VOFA print period selection. Use 50 for normal debug, or 2 for short high-rate capture.
// USART3 is 115200 bps, so 2ms ASCII printing can block the main loop if used for too long.
#define LOCATOR_VOFA_PRINT_PERIOD_MS 2
#if (LOCATOR_VOFA_PRINT_PERIOD_MS == 2)
#define LOCATOR_VOFA_SENDCOUNT 20
#elif (LOCATOR_VOFA_PRINT_PERIOD_MS == 50)
#define LOCATOR_VOFA_SENDCOUNT 500
#else
#error "LOCATOR_VOFA_PRINT_PERIOD_MS must be 2 or 50"
#endif
// 软死区阈值：单位同滤波后的陀螺原始量，积分前先减去该阈值
#define NOISE_FILTERDATA 6000

// 在线偏置慢速更新参数：仅在接近静止角速度时更新，抑制上电后与长时间运行漂移
// Still lock: while stationary, learn gyro bias but do not integrate yaw or odometry.
#define LOCATOR_STILL_ENC_MAX          0
#define LOCATOR_STILL_ENTER_TICKS      30
#define LOCATOR_STILL_EXIT_TICKS       1
#define LOCATOR_STILL_GYRO_BIAS_GATE   50000.0f
#define LOCATOR_STILL_GYRO_EXIT_GATE   60000.0f
#define LOCATOR_STILL_BIAS_ALPHA       0.003f

// Kept as aliases for old tuning notes; runtime code uses the still-lock macros above.
#define GYRO_BIAS_UPDATE_GATE LOCATOR_STILL_GYRO_BIAS_GATE
#define GYRO_BIAS_ADAPT_ALPHA LOCATOR_STILL_BIAS_ALPHA

// 陀螺仪数据标度因子注意这里的值要跟定时器频率挂钩(默认值是0.1ms读一次数据的积分标度)
// 包含了二进制数据向常用单位的变换、积分效果，最终数据单位转换成°
// #define GYRO_SCALE_FACTOR_Z 0.00000000558771500f
// #define GYRO_SCALE_FACTOR_F 0.00000000558710100f
#define GYRO_SCALE_FACTOR_Z 1.42230466e-9f
#define GYRO_SCALE_FACTOR_F 1.42176988e-9f
// 0.000000005599447429f
// 0.000000005599758509f

// 编码器的标度因子（单位：mm/count）
// 理论值：PI*LOCATOR_D/16384(一圈返回脉冲为16384)
#define ENCODER_SCALE_FACTOR_P 0.00771069429f
#define ENCODER_SCALE_FACTOR_Q 0.00771069429f

// 交叉耦合补偿：用于修正45度安装角误差和机械不对称
// dis_p_corr = dis_p_raw + dis_q_raw * ENC_CROSS_P_FROM_Q
// dis_q_corr = dis_q_raw + dis_p_raw * ENC_CROSS_Q_FROM_P
#define ENC_CROSS_P_FROM_Q 0.0f
#define ENC_CROSS_Q_FROM_P 0.0f

// 旋转偏心补偿增益：默认1.0；若原地旋转出现明显平移漂移，可微调
#define ROTATION_COMP_GAIN 0.100f

// Lidar absolute pose correction. Small changes are filtered to suppress jitter;
// larger changes are snapped so the high-precision pose does not lag.
#define LIDAR_POSE_FILTER_ALPHA 0.35f
#define LIDAR_YAW_FILTER_ALPHA 0.35f
#define LIDAR_POSE_SNAP_DISTANCE 1.0f
#define LIDAR_YAW_SNAP_DEG 1.0f
#define LIDAR_POSE_VALID_LIMIT 100000.0f

// Mixed output smoothing. Odometry keeps high-rate continuity; lidar only corrects
// accumulated absolute error slowly, with a deadband to avoid PID jitter near target.
#define MIX_POSE_CORR_ALPHA 0.45f
#define MIX_YAW_CORR_ALPHA 0.20f
#define MIX_POSE_CORR_DEADBAND 0.15f
#define MIX_YAW_CORR_DEADBAND 0.08f
#define MIX_POSE_CORR_MAX_STEP 4.0f
#define MIX_YAW_CORR_MAX_STEP 0.25f
#define MIX_POSE_SNAP_DISTANCE 20.0f
#define MIX_YAW_SNAP_DEG 2.0f

// Lidar truth based odometry calibration thresholds.
#define LOCATOR_CALIB_MIN_TRANSLATION 30.0f
#define LOCATOR_CALIB_MIN_AXIS_DELTA 1.0f
#define LOCATOR_CALIB_MIN_YAW_DEG 30.0f
#define LOCATOR_CALIB_MAX_LIDAR_STEP 500.0f
#define LOCATOR_CALIB_MAX_LIDAR_YAW_STEP 45.0f
#define LOCATOR_CALIB_AXIS_DOMINANCE 3.0f
#define LOCATOR_CALIB_MIN_FACTOR 0.01f
#define LOCATOR_CALIB_MAX_FACTOR 100.0f
#define LOCATOR_CALIB_DEN_EPS 1.0e-6f

typedef struct
{
   float dis_p; // 定位仪坐标系中的距离
   float dis_q;
   float pos_x; // 空间坐标系中的距离
   float pos_y;
   float yaw; // 定位仪坐标系与空间坐标系的夹角，逆时针为正
} LocatorDataTypedef;

typedef struct
{
   int enc1_cnt;
   int enc2_cnt;
   float dis_p_raw;
   float dis_q_raw;
   float rotation_correction;
   uint8_t still_lock;
   float gyro_err;
   float gyro_offset;
} LocatorDebugTypedef;

typedef struct
{
   float pos_x;
   float pos_y;
   float pos_yaw;
   float calib_kx;
   float calib_ky;
   float calib_kyaw;
} LocatorAutoCalibTypedef;

extern LocatorDataTypedef locator;
extern LocatorDebugTypedef locator_debug;
extern LocatorAutoCalibTypedef locator_calib;

extern float GYRO_OFFSET;
extern int max_lost;
extern int min_lost;

void Locator_Init(void);
void Locator_ResetPose(LocatorDataTypedef *locator);
void Locator_ApplyLidarPose(LocatorDataTypedef *locator, float x, float y, float yaw);
void Locator_Filter_ReadYaw(LocatorDataTypedef *locator);
void Locator_Calculate(LocatorDataTypedef *locator);
void Locator_USART_SendData(LocatorDataTypedef *locator);

#endif // !__LOCATOR_H
