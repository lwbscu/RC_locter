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
static float AngleDiff(float now, float before);
static float Locator_SmoothCorrection(float error, float deadband, float alpha, float max_step);
static void Locator_ResetAutoCalibState(void);
static void Locator_UpdateAutoCalib(float lidar_x_filt, float lidar_y_filt, float lidar_yaw_filt);
static void Locator_UpdateStillLock(int encoder1, int encoder2);

LocatorDataTypedef locator = {0, 0, ORIGINAL_X, ORIGINAL_Y, ORIGINAL_ANGLE};
LocatorDebugTypedef locator_debug = {0, 0, 0, 0, 0};
LocatorAutoCalibTypedef locator_calib = {ORIGINAL_X, ORIGINAL_Y, ORIGINAL_ANGLE, LOCATOR_POS_X_CORR, LOCATOR_POS_Y_CORR, LOCATOR_YAW_CORR};
static float locator_prev_yaw = ORIGINAL_ANGLE;
static uint8_t lidar_pose_filter_ready = 0;
static float lidar_filter_x = ORIGINAL_X;
static float lidar_filter_y = ORIGINAL_Y;
static float lidar_filter_yaw = ORIGINAL_ANGLE;
static float calib_odom_x = ORIGINAL_X;
static float calib_odom_y = ORIGINAL_Y;
static float calib_odom_yaw = ORIGINAL_ANGLE;
static float calib_odom_prev_yaw = ORIGINAL_ANGLE;
static float calib_lidar_yaw_unwrapped = ORIGINAL_ANGLE;
static uint8_t calib_window_ready = 0;
static float calib_pos_base_odom_x = ORIGINAL_X;
static float calib_pos_base_odom_y = ORIGINAL_Y;
static float calib_pos_base_lidar_x = ORIGINAL_X;
static float calib_pos_base_lidar_y = ORIGINAL_Y;
static float calib_yaw_base_odom = ORIGINAL_ANGLE;
static float calib_yaw_base_lidar = ORIGINAL_ANGLE;
static float calib_last_lidar_x = ORIGINAL_X;
static float calib_last_lidar_y = ORIGINAL_Y;
static float calib_last_lidar_yaw = ORIGINAL_ANGLE;
static float calib_sum_x_num = 0.0f;
static float calib_sum_x_den = 0.0f;
static float calib_sum_y_num = 0.0f;
static float calib_sum_y_den = 0.0f;
static float calib_sum_yaw_num = 0.0f;
static float calib_sum_yaw_den = 0.0f;
static uint8_t locator_still_lock = 1;
static uint16_t locator_still_enter_ticks = LOCATOR_STILL_ENTER_TICKS;
static uint16_t locator_still_exit_ticks = 0;
static float locator_last_gyro_err = 0.0f;
static float Locator_SmoothCorrection(float error, float deadband, float alpha, float max_step)
{
    float correction;

    if (fabsf(error) <= deadband)
    {
        return 0.0f;
    }

    correction = error * alpha;
    if (correction > max_step)
    {
        return max_step;
    }
    if (correction < -max_step)
    {
        return -max_step;
    }
    return correction;
}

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
    locator_debug.still_lock = 1;
    locator_debug.gyro_err = 0.0f;
    locator_debug.gyro_offset = GYRO_OFFSET;
    locator_still_lock = 1;
    locator_still_enter_ticks = LOCATOR_STILL_ENTER_TICKS;
    locator_still_exit_ticks = 0;
    locator_last_gyro_err = 0.0f;
    Locator_ResetAutoCalibState();
}

//读出xv7011的数据，并进行滤波与积分
static void Locator_ResetAutoCalibState(void)
{
    locator_calib.pos_x = ORIGINAL_X;
    locator_calib.pos_y = ORIGINAL_Y;
    locator_calib.pos_yaw = ORIGINAL_ANGLE;
    locator_calib.calib_kx = LOCATOR_POS_X_CORR;
    locator_calib.calib_ky = LOCATOR_POS_Y_CORR;
    locator_calib.calib_kyaw = LOCATOR_YAW_CORR;

    calib_odom_x = ORIGINAL_X;
    calib_odom_y = ORIGINAL_Y;
    calib_odom_yaw = ORIGINAL_ANGLE;
    calib_odom_prev_yaw = ORIGINAL_ANGLE;
    calib_lidar_yaw_unwrapped = ORIGINAL_ANGLE;
    calib_window_ready = 0;

    calib_pos_base_odom_x = ORIGINAL_X;
    calib_pos_base_odom_y = ORIGINAL_Y;
    calib_pos_base_lidar_x = ORIGINAL_X;
    calib_pos_base_lidar_y = ORIGINAL_Y;
    calib_yaw_base_odom = ORIGINAL_ANGLE;
    calib_yaw_base_lidar = ORIGINAL_ANGLE;
    calib_last_lidar_x = ORIGINAL_X;
    calib_last_lidar_y = ORIGINAL_Y;
    calib_last_lidar_yaw = ORIGINAL_ANGLE;

    calib_sum_x_num = 0.0f;
    calib_sum_x_den = 0.0f;
    calib_sum_y_num = 0.0f;
    calib_sum_y_den = 0.0f;
    calib_sum_yaw_num = 0.0f;
    calib_sum_yaw_den = 0.0f;
}

static void Locator_UpdateStillLock(int encoder1, int encoder2)
{
    uint8_t encoder_still;
    uint8_t gyro_moving;

    encoder_still = ((abs(encoder1) <= LOCATOR_STILL_ENC_MAX) &&
                     (abs(encoder2) <= LOCATOR_STILL_ENC_MAX));
    gyro_moving = (fabsf(locator_last_gyro_err) > LOCATOR_STILL_GYRO_EXIT_GATE);

    if (locator_still_lock)
    {
        if ((!encoder_still) || gyro_moving)
        {
            if (locator_still_exit_ticks < LOCATOR_STILL_EXIT_TICKS)
            {
                locator_still_exit_ticks++;
            }
            if (locator_still_exit_ticks >= LOCATOR_STILL_EXIT_TICKS)
            {
                locator_still_lock = 0;
                locator_still_enter_ticks = 0;
                locator_still_exit_ticks = 0;
            }
        }
        else
        {
            locator_still_exit_ticks = 0;
            if (locator_still_enter_ticks < LOCATOR_STILL_ENTER_TICKS)
            {
                locator_still_enter_ticks++;
            }
        }
    }
    else
    {
        if (encoder_still && (!gyro_moving))
        {
            if (locator_still_enter_ticks < LOCATOR_STILL_ENTER_TICKS)
            {
                locator_still_enter_ticks++;
            }
            if (locator_still_enter_ticks >= LOCATOR_STILL_ENTER_TICKS)
            {
                locator_still_lock = 1;
                locator_still_exit_ticks = 0;
            }
        }
        else
        {
            locator_still_enter_ticks = 0;
            locator_still_exit_ticks = 0;
        }
    }

    locator_debug.still_lock = locator_still_lock;
}
static void Locator_UpdateAutoCalib(float lidar_x_filt, float lidar_y_filt, float lidar_yaw_filt)
{
    float step_dx;
    float step_dy;
    float step_dist;
    float step_dyaw;
    float odom_dx;
    float odom_dy;
    float lidar_dx;
    float lidar_dy;
    float abs_lidar_dx;
    float abs_lidar_dy;
    float odom_dyaw;
    float lidar_dyaw;
    float candidate;

    if (calib_window_ready == 0)
    {
        calib_pos_base_odom_x = calib_odom_x;
        calib_pos_base_odom_y = calib_odom_y;
        calib_pos_base_lidar_x = lidar_x_filt;
        calib_pos_base_lidar_y = lidar_y_filt;
        calib_yaw_base_odom = calib_odom_yaw;
        calib_lidar_yaw_unwrapped = lidar_yaw_filt;
        calib_yaw_base_lidar = calib_lidar_yaw_unwrapped;
        calib_last_lidar_x = lidar_x_filt;
        calib_last_lidar_y = lidar_y_filt;
        calib_last_lidar_yaw = lidar_yaw_filt;
        calib_window_ready = 1;
        return;
    }

    step_dx = lidar_x_filt - calib_last_lidar_x;
    step_dy = lidar_y_filt - calib_last_lidar_y;
    step_dist = sqrtf(step_dx * step_dx + step_dy * step_dy);
    step_dyaw = AngleDiff(lidar_yaw_filt, calib_last_lidar_yaw);

    if ((step_dist > LOCATOR_CALIB_MAX_LIDAR_STEP) ||
        (fabsf(step_dyaw) > LOCATOR_CALIB_MAX_LIDAR_YAW_STEP))
    {
        calib_pos_base_odom_x = calib_odom_x;
        calib_pos_base_odom_y = calib_odom_y;
        calib_pos_base_lidar_x = lidar_x_filt;
        calib_pos_base_lidar_y = lidar_y_filt;
        calib_yaw_base_odom = calib_odom_yaw;
        calib_lidar_yaw_unwrapped = lidar_yaw_filt;
        calib_yaw_base_lidar = calib_lidar_yaw_unwrapped;
        calib_last_lidar_x = lidar_x_filt;
        calib_last_lidar_y = lidar_y_filt;
        calib_last_lidar_yaw = lidar_yaw_filt;
        return;
    }

    calib_lidar_yaw_unwrapped += step_dyaw;
    calib_last_lidar_x = lidar_x_filt;
    calib_last_lidar_y = lidar_y_filt;
    calib_last_lidar_yaw = lidar_yaw_filt;

    odom_dx = calib_odom_x - calib_pos_base_odom_x;
    odom_dy = calib_odom_y - calib_pos_base_odom_y;
    lidar_dx = lidar_x_filt - calib_pos_base_lidar_x;
    lidar_dy = lidar_y_filt - calib_pos_base_lidar_y;
    abs_lidar_dx = fabsf(lidar_dx);
    abs_lidar_dy = fabsf(lidar_dy);

    if ((abs_lidar_dx >= LOCATOR_CALIB_MIN_TRANSLATION) &&
        (abs_lidar_dx >= abs_lidar_dy * LOCATOR_CALIB_AXIS_DOMINANCE) &&
        (fabsf(odom_dx) >= LOCATOR_CALIB_MIN_AXIS_DELTA))
    {
        candidate = lidar_dx / odom_dx;
        if ((fabsf(candidate) >= LOCATOR_CALIB_MIN_FACTOR) &&
            (fabsf(candidate) <= LOCATOR_CALIB_MAX_FACTOR))
        {
            locator_calib.calib_kx = LOCATOR_POS_X_CORR * candidate;
        }
    }

    if ((abs_lidar_dy >= LOCATOR_CALIB_MIN_TRANSLATION) &&
        (abs_lidar_dy >= abs_lidar_dx * LOCATOR_CALIB_AXIS_DOMINANCE) &&
        (fabsf(odom_dy) >= LOCATOR_CALIB_MIN_AXIS_DELTA))
    {
        candidate = lidar_dy / odom_dy;
        if ((fabsf(candidate) >= LOCATOR_CALIB_MIN_FACTOR) &&
            (fabsf(candidate) <= LOCATOR_CALIB_MAX_FACTOR))
        {
            locator_calib.calib_ky = LOCATOR_POS_Y_CORR * candidate;
        }
    }

    odom_dyaw = calib_odom_yaw - calib_yaw_base_odom;
    lidar_dyaw = calib_lidar_yaw_unwrapped - calib_yaw_base_lidar;
    if (fabsf(lidar_dyaw) >= LOCATOR_CALIB_MIN_YAW_DEG)
    {
        if (fabsf(odom_dyaw) >= LOCATOR_CALIB_MIN_YAW_DEG)
        {
            candidate = lidar_dyaw / odom_dyaw;
            if ((fabsf(candidate) >= LOCATOR_CALIB_MIN_FACTOR) &&
                (fabsf(candidate) <= LOCATOR_CALIB_MAX_FACTOR))
            {
                if (lidar_dyaw >= 0.0f)
                {
                    locator_calib.calib_kyaw = LOCATOR_YAW_CORR_CCW * candidate;
                }
                else
                {
                    locator_calib.calib_kyaw = LOCATOR_YAW_CORR_CW * candidate;
                }
            }
        }
    }
}
void Locator_ApplyLidarPose(LocatorDataTypedef *locator, float x, float y, float yaw)
{
    uint8_t lidar_first_sample = 0;
    float dx;
    float dy;
    float dyaw;
    float mix_dx;
    float mix_dy;
    float mix_dyaw;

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
        lidar_first_sample = 1;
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

    Locator_UpdateAutoCalib(lidar_filter_x, lidar_filter_y, lidar_filter_yaw);

    if (lidar_first_sample != 0)
    {
        locator->pos_x = lidar_filter_x;
        locator->pos_y = lidar_filter_y;
        locator->yaw = lidar_filter_yaw;
    }
    else
    {
        mix_dx = lidar_filter_x - locator->pos_x;
        mix_dy = lidar_filter_y - locator->pos_y;
        mix_dyaw = AngleDiff(lidar_filter_yaw, locator->yaw);

        if ((fabsf(mix_dx) > MIX_POSE_SNAP_DISTANCE) || (fabsf(mix_dy) > MIX_POSE_SNAP_DISTANCE))
        {
            locator->pos_x = lidar_filter_x;
            locator->pos_y = lidar_filter_y;
        }
        else
        {
            locator->pos_x += Locator_SmoothCorrection(mix_dx, MIX_POSE_CORR_DEADBAND, MIX_POSE_CORR_ALPHA, MIX_POSE_CORR_MAX_STEP);
            locator->pos_y += Locator_SmoothCorrection(mix_dy, MIX_POSE_CORR_DEADBAND, MIX_POSE_CORR_ALPHA, MIX_POSE_CORR_MAX_STEP);
        }

        if (fabsf(mix_dyaw) > MIX_YAW_SNAP_DEG)
        {
            locator->yaw = lidar_filter_yaw;
        }
        else
        {
            locator->yaw += Locator_SmoothCorrection(mix_dyaw, MIX_YAW_CORR_DEADBAND, MIX_YAW_CORR_ALPHA, MIX_YAW_CORR_MAX_STEP);
            AngleNormal(&locator->yaw);
        }
    }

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
    float yaw_delta;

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
    locator_last_gyro_err = gyro_err;
    locator_debug.gyro_err = gyro_err;

    if (locator_still_lock)
    {
        if (fabsf(gyro_err) < LOCATOR_STILL_GYRO_BIAS_GATE)
        {
            GYRO_OFFSET += gyro_err * LOCATOR_STILL_BIAS_ALPHA;
        }
        locator_calib.pos_yaw = calib_odom_yaw;
        AngleNormal(&locator_calib.pos_yaw);
        return;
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
        yaw_delta = yaw_rate * GYRO_SCALE_FACTOR_Z;
    }
    else
    {
        yaw_delta = yaw_rate * GYRO_SCALE_FACTOR_F;
    }

    // GYRO_SCALE_FACTOR_Z/F 已经包含方向和主比例；这里仅保留正反转微调入口。
    if (yaw_delta >= 0.0f)
    {
        yaw_delta *= LOCATOR_YAW_CORR_CCW;
    }
    else
    {
        yaw_delta *= LOCATOR_YAW_CORR_CW;
    }

    locator->yaw += yaw_delta;
    calib_odom_yaw += yaw_delta;
    locator_calib.pos_yaw = calib_odom_yaw;
    AngleNormal(&locator_calib.pos_yaw);
}
//读入编码器的数值，与此时的姿态角计算新的空间坐标系中的坐标
void Locator_Calculate(LocatorDataTypedef *locator)
{
    {
        float angleCal;
        float shadowAngleCal;
        float dYaw;
        float shadowDYaw;
        float dTheta;
        float shadowDTheta;
        float dis_p_base;
        float dis_q_base;
        float correction;
        float shadowCorrection;
        float live_dis_p;
        float live_dis_q;
        float shadow_dis_p;
        float shadow_dis_q;
        float live_dx;
        float live_dy;
        float shadow_dx;
        float shadow_dy;
        int encoder1;
        int encoder2;

        encoder1 = TIM2_Encoder_Read();
        encoder2 = TIM4_Encoder_Read();
        locator_debug.enc1_cnt = encoder1;
        locator_debug.enc2_cnt = encoder2;

        Locator_UpdateStillLock(encoder1, encoder2);
        if (locator_still_lock)
        {
            locator->dis_p = 0.0f;
            locator->dis_q = 0.0f;
            locator_debug.dis_p_raw = 0.0f;
            locator_debug.dis_q_raw = 0.0f;
            locator_debug.rotation_correction = 0.0f;
            locator_prev_yaw = locator->yaw;
            calib_odom_prev_yaw = calib_odom_yaw;
            locator_calib.pos_x = calib_odom_x;
            locator_calib.pos_y = calib_odom_y;
            locator_calib.pos_yaw = calib_odom_yaw;
            AngleNormal(&locator_calib.pos_yaw);
            return;
        }

        angleCal = locator->yaw + OFFSET_ANGLE;
        AngleNormal(&angleCal);
        dYaw = AngleDiff(locator->yaw, locator_prev_yaw);
        dTheta = Angle2Rad(dYaw);
        locator_prev_yaw = locator->yaw;

        shadowAngleCal = calib_odom_yaw + OFFSET_ANGLE;
        AngleNormal(&shadowAngleCal);
        shadowDYaw = calib_odom_yaw - calib_odom_prev_yaw;
        shadowDTheta = Angle2Rad(shadowDYaw);
        calib_odom_prev_yaw = calib_odom_yaw;

        if (abs(encoder1) > ENCODER_NOISE_THRESHOLD)
        {
            locator_debug.dis_p_raw = (float)encoder1 * ENCODER_SCALE_FACTOR_P;
        }
        else
        {
            locator_debug.dis_p_raw = 0.0f;
        }

        if (abs(encoder2) > ENCODER_NOISE_THRESHOLD)
        {
            locator_debug.dis_q_raw = -(float)encoder2 * ENCODER_SCALE_FACTOR_Q;
        }
        else
        {
            locator_debug.dis_q_raw = 0.0f;
        }

        dis_p_base = locator_debug.dis_p_raw + locator_debug.dis_q_raw * ENC_CROSS_P_FROM_Q;
        dis_q_base = locator_debug.dis_q_raw + locator_debug.dis_p_raw * ENC_CROSS_Q_FROM_P;

        locator_debug.enc1_cnt = encoder1;
        locator_debug.enc2_cnt = encoder2;

        correction = LOCATOR_OFFSET_L * dTheta * INV_SQRT2 * ROTATION_COMP_GAIN;
        live_dis_p = dis_p_base - correction;
        live_dis_q = dis_q_base + correction;
        locator->dis_p = live_dis_p;
        locator->dis_q = live_dis_q;
        locator_debug.rotation_correction = correction;

        shadowCorrection = LOCATOR_OFFSET_L * shadowDTheta * INV_SQRT2 * ROTATION_COMP_GAIN;
        shadow_dis_p = dis_p_base - shadowCorrection;
        shadow_dis_q = dis_q_base + shadowCorrection;

        live_dx = live_dis_p * arm_cos_f32(Angle2Rad(angleCal))
                - live_dis_q * arm_sin_f32(Angle2Rad(angleCal));
        live_dy = live_dis_p * arm_sin_f32(Angle2Rad(angleCal))
                + live_dis_q * arm_cos_f32(Angle2Rad(angleCal));
        live_dx *= LOCATOR_POS_X_CORR;
        live_dy *= LOCATOR_POS_Y_CORR;
        locator->pos_x += live_dx;
        locator->pos_y += live_dy;

        shadow_dx = shadow_dis_p * arm_cos_f32(Angle2Rad(shadowAngleCal))
                  - shadow_dis_q * arm_sin_f32(Angle2Rad(shadowAngleCal));
        shadow_dy = shadow_dis_p * arm_sin_f32(Angle2Rad(shadowAngleCal))
                  + shadow_dis_q * arm_cos_f32(Angle2Rad(shadowAngleCal));
        shadow_dx *= LOCATOR_POS_X_CORR;
        shadow_dy *= LOCATOR_POS_Y_CORR;
        calib_odom_x += shadow_dx;
        calib_odom_y += shadow_dy;
        locator_calib.pos_x = calib_odom_x;
        locator_calib.pos_y = calib_odom_y;
        locator_calib.pos_yaw = calib_odom_yaw;
        AngleNormal(&locator_calib.pos_yaw);
        return;
    }

#if 0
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
#endif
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

static float AngleDiff(float now, float before)
{
    float diff = now - before;
    AngleNormal(&diff);
    return diff;
}
