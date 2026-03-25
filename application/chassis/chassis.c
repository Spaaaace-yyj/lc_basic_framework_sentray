//
// Created by spaaaaace on 2025/12/29.
//

#include "chassis.h"
#include "robot_def.h"
#include "cmsis_os.h"
//modules
#include "dji_motor.h"
#include "general_def.h"
#include "message_center.h"
#include "controller.h"
#include "bmi088.h"
#include "controller.h"
#include "super_cap.h"
//c
#include "stdlib.h"
#include "time.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长

#define STOP_THRESHOLD 10.0f

float debug = 0;

float sin_speed, sin_speed_2;

static Subscriber_t *chassis_sub;
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;

static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy, chassis_w, chassis_v;     // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb; // 底盘速度解算后的临时输出,待进行限幅

static PIDInstance chassis_follow_gimbal_controller;

static SuperCapInstance *super_cap;
bool cap_charging = false;

void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 10, // 10
                .Ki = 10,  // 0
                .Kd = 0.0f,  // 0
                .IntegralLimit = 5000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
            },
            .current_PID = {
                .Kp = 0.5, // 0.5
                .Ki = 0,   // 0
                .Kd = 0,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },
        .motor_type = M3508,
    };

    chassis_motor_config.can_init_config.tx_id = 2;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rf = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_lb = DJIMotorInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    motor_rb = DJIMotorInit(&chassis_motor_config);

    //超级电容
    SuperCap_Init_Config_s cap_init_config = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x210,
            .rx_id = 0x211,
        }
    };

    super_cap = SuperCapInit(&cap_init_config);

    //注册底盘消息订阅者
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));

    PID_Init_Config_s chassis_follow_gimbal_pid_config = {
        .Kp = 60,
        .Ki = 20,
        .Kd = 0.1,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
        .IntegralLimit = 2000,
        .MaxOut = 5000,
        .DeadBand = 0.1,

    };

    PIDInit(&chassis_follow_gimbal_controller, &chassis_follow_gimbal_pid_config);
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)

static void MecanumCalculate()
{
    vt_lf = -chassis_vx - chassis_vy - chassis_w * LF_CENTER;
    vt_rf = -chassis_vx + chassis_vy - chassis_w * RF_CENTER;
    vt_lb = chassis_vx - chassis_vy - chassis_w * LB_CENTER;
    vt_rb = chassis_vx + chassis_vy - chassis_w * RB_CENTER;
}

void UpdateMotorRef()
{
    DJIMotorSetRef(motor_lf, vt_lf);
    DJIMotorSetRef(motor_rf, vt_rf);
    DJIMotorSetRef(motor_lb, vt_lb);
    DJIMotorSetRef(motor_rb, vt_rb);

}

void UpdateSpeed()
{
    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD * -1.0f);
    sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD * -1.0f);
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
    // chassis_vx = chassis_cmd_recv.vx;
    // chassis_vy = chassis_cmd_recv.vy;
}

void SuperCapCtrl(int p_limit)
{
    uint8_t data[8] = {0};
    uint16_t p_send = (uint16_t)(p_limit * 100);
    data[0] = p_send >> 8;
    data[1] = p_send;
    SuperCapSend(super_cap, &data);
}

//底盘任务主逻辑
void ChassisTask()
{
    sin_speed = arm_sin_f32(15 * (DWT_GetTimeline_ms() * 0.001f));
    sin_speed_2 = arm_sin_f32(5 * (DWT_GetTimeline_ms() * 0.001f));
    //更新消息
    SubGetMessage(chassis_sub, &chassis_cmd_recv);

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    {
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);


    }else
    {
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);

    }

    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW:
        chassis_w = 0.0f;
        UpdateSpeed();
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW:
        // chassis_w = chassis_cmd_recv.offset_angle * 50.0f;
        chassis_w = -1.0f * PIDCalculate(&chassis_follow_gimbal_controller, chassis_cmd_recv.offset_angle, 0.0f);
        UpdateSpeed();
        break;
    case CHASSIS_ROTATE:
        if (abs(chassis_cmd_recv.vx) > STOP_THRESHOLD || abs(chassis_cmd_recv.vy) > STOP_THRESHOLD)
        {
            chassis_w = -3000.0f;
        }else
        {
            chassis_w = -2600.0f;
        }
        UpdateSpeed();
        break;
    case CHASSIS_AUTO_MODE:
        chassis_cmd_recv.vx = chassis_cmd_recv.vx * 1000;
        chassis_cmd_recv.vy = chassis_cmd_recv.vy * 1000;
        // chassis_w = -1.0f * PIDCalculate(&chassis_follow_gimbal_controller, chassis_cmd_recv.offset_angle, 0.0f);
        if (abs(chassis_cmd_recv.vx) > STOP_THRESHOLD || abs(chassis_cmd_recv.vy) > STOP_THRESHOLD)
        {
            chassis_w = chassis_cmd_recv.wz;

        }else
        {
            chassis_w = chassis_cmd_recv.wz + 400.0f;
        }
        UpdateSpeed();
        // chassis_w = 0;
        // chassis_w = -1.0f * PIDCalculate(&chassis_follow_gimbal_controller, chassis_cmd_recv.offset_angle, 0.0f);
        break;
    }

    //超级电容功率控制
    // if (super_cap->cap_msg.cap_vol <= 15.0f && !cap_charging)
    // {
    //     cap_charging = true;
    // }else if (super_cap->cap_msg.cap_vol >= 24.0f)
    // {
    //     cap_charging = false;
    // }
    // if (cap_charging)
    // {
    //     chassis_w = chassis_w < 0 ? chassis_w + 1000.0f : chassis_w - 1000.0f;
    // }

    //舵轮底盘运动学正解
    MecanumCalculate();
    //更新电机目标
    UpdateMotorRef();
    SuperCapCtrl(100);

}