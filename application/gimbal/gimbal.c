//
// Created by spaaaaace on 2026/1/1.
//

#include "gimbal.h"
#include "robot_def.h"
//module
#include "message_center.h"
#include "dji_motor.h"
#include "dmmotor.h"

static attitude_t *gimbal_IMU_data;

static Subscriber_t *gimbal_sub;
static Publisher_t *gimbal_pub;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;
static Gimbal_Upload_Data_s gimbal_upload_data;

static DJIMotorInstance *motor_gimbal_small_yaw, *motor_gimbal_pitch;
static DMMotorInstance *motor_gimbal_big_yaw;

static float big_yaw_imu_angle = 0;

void GimbalInit()
{
    gimbal_IMU_data = INS_Init();

    Motor_Init_Config_s gimbal_small_yaw_motor_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 1
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 100,
                .Ki = 50,
                .Kd = 3,
                // .DeadBand = 0.0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 30,
                .Ki = 350,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 20000,
            },

            .other_angle_feedback_ptr = &gimbal_IMU_data->Yaw,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = GM6020
    };

    Motor_Init_Config_s gimbal_big_yaw_motor_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 5,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 50,
                .Ki = 30,
                .Kd = 4,
                .DeadBand = 0.01f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 1000,
                .MaxOut = 10000,
            },
            .speed_PID = {
                .Kp = 10,
                .Ki = 100,
                .Kd = 0,
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 100000,
            },
            .other_angle_feedback_ptr = &big_yaw_imu_angle,
            // .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[2],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = DM4310
    };

    Motor_Init_Config_s gimbal_pitch_motor_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 100,
                .Ki = 2.0f,
                .Kd = 1.5f,
                .DeadBand = 0.0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
            },
            .speed_PID = {
                .Kp = 30,
                .Ki = 350,
                .Kd = 0,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 20000,
            },
            .other_angle_feedback_ptr = &gimbal_IMU_data->Pitch,
            .other_speed_feedback_ptr = &gimbal_IMU_data->Gyro[0],
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE,
        },
        .motor_type = GM6020
    };

    motor_gimbal_big_yaw = DMMotorInit(&gimbal_big_yaw_motor_config);

    motor_gimbal_small_yaw = DJIMotorInit(&gimbal_small_yaw_motor_config);
    motor_gimbal_pitch = DJIMotorInit(&gimbal_pitch_motor_config);

    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));

}

void EnableAllGimbalMotor()
{
    DMMotorEnable(motor_gimbal_big_yaw);
    DJIMotorEnable(motor_gimbal_small_yaw);
    DJIMotorEnable(motor_gimbal_pitch);
}

void DisableAllGimbalMotor()
{
    DMMotorStop(motor_gimbal_big_yaw);
    DJIMotorStop(motor_gimbal_small_yaw);
    DJIMotorStop(motor_gimbal_pitch);
}

void GimbalTask()
{
    //更新cmd控制消息
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    big_yaw_imu_angle = gimbal_IMU_data->Yaw - (motor_gimbal_small_yaw->measure.angle_single_round -
        YAW_SMALL_ALIGN_ANGLE);

    //遥控器控制模式下，小yaw锁定，大yaw带动整个云台，分为底盘跟随云台，底盘云台分离，小陀螺模式
    //上位机控制模式下，底盘一直小陀螺，大yaw跟随上位机角速度，小yaw上下扫动，直到遇到自瞄触发
    //大yaw的控制在世界坐标系下（imu坐标系）将小yaw的imu值通过小yaw电机的角度测量值变换到大yaw当前的朝向
    switch (gimbal_cmd_recv.gimbal_mode)
    {
        // 停止所有电机
    case GIMBAL_ZERO_FORCE:
        DisableAllGimbalMotor();
        break;
        //云台自由模式，底盘不动
    case GIMBAL_FREE_MODE:
        EnableAllGimbalMotor();
        break;
        //底盘跟随云台/小陀螺
    case GIMBAL_GYRO_MODE:
        EnableAllGimbalMotor();
        DJIMotorChangeFeed(motor_gimbal_small_yaw, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(motor_gimbal_small_yaw, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(motor_gimbal_pitch, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(motor_gimbal_pitch, SPEED_LOOP, OTHER_FEED);
        DMMotorChangeFeed(motor_gimbal_big_yaw, ANGLE_LOOP, OTHER_FEED);

        DMMotorSetRef(motor_gimbal_big_yaw, gimbal_cmd_recv.yaw);
        DJIMotorSetRef(motor_gimbal_pitch, gimbal_cmd_recv.pitch);
        DJIMotorSetRef(motor_gimbal_small_yaw, gimbal_cmd_recv.yaw);
        break;
    case GIMBAL_AUTO_MODE:
        EnableAllGimbalMotor();
        DJIMotorChangeFeed(motor_gimbal_small_yaw, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(motor_gimbal_small_yaw, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(motor_gimbal_pitch, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(motor_gimbal_pitch, SPEED_LOOP, OTHER_FEED);
        DMMotorChangeFeed(motor_gimbal_big_yaw, ANGLE_LOOP, OTHER_FEED);
        // DJIMotorStop(motor_gimbal_pitch);
        // DJIMotorStop(motor_gimbal_small_yaw);
        // DMMotorSetRef(motor_gimbal_big_yaw, YAW_BIG_ALIGN_ANGLE);
        // DJIMotorSetRef(motor_gimbal_pitch, 57.0f);
        // DJIMotorSetRef(motor_gimbal_small_yaw, YAW_SMALL_ALIGN_ANGLE);
        DMMotorSetRef(motor_gimbal_big_yaw, gimbal_cmd_recv.yaw);
        DJIMotorSetRef(motor_gimbal_pitch, gimbal_cmd_recv.pitch);
        DJIMotorSetRef(motor_gimbal_small_yaw, gimbal_cmd_recv.yaw);
        break;
    default:
        break;
    }
    // DisableAllGimbalMotor();
    gimbal_upload_data.yaw = gimbal_IMU_data->Yaw;
    gimbal_upload_data.yaw_motor_single_round_angle = motor_gimbal_big_yaw->measure.position;
    gimbal_upload_data.yaw_motor_total_angle = motor_gimbal_big_yaw->measure.total_angle;

    PubPushMessage(gimbal_pub, &gimbal_upload_data);
}