//
// Created by spaaaaace on 2026/1/19.
//
#include "shoot.h"
#include "robot_def.h"

#include "dji_motor.h"
#include "message_center.h"
#include "general_def.h"
#include "dmmotor.h"

static DJIMotorInstance *friction_l, *friction_r, *loader;

static Publisher_t *shoot_pub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Subscriber_t *shoot_sub;
static Shoot_Upload_Data_s shoot_feedback_data;

static float hibernate_time = 0, dead_time = 0;

void ShootInit()
{
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = &hcan2,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 30, // 20
                .Ki = 1, // 1
                .Kd = 0.02f,
                .Improve = PID_Integral_Limit | PID_DerivativeFilter,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
                .Derivative_LPF_RC = 0.01f,
            },
            .current_PID = {
                .Kp = 0.7, // 0.7
                .Ki = 0.1, // 0.1
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 10000,
                .MaxOut = 15000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,

            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
        .motor_type = M3508
    };

    friction_config.can_init_config.tx_id = 4;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    friction_l = DJIMotorInit(&friction_config);

    friction_config.can_init_config.tx_id = 3;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&friction_config);

    // 拨盘电机
    Motor_Init_Config_s loader_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
        },
        .controller_param_init_config = {
            .angle_PID = {
                // 如果启用位置环来控制发弹,需要较大的I值保证输出力矩的线性度否则出现接近拨出的力矩大幅下降
                .Kp = 80, // 10
                .Ki = 20.0f,
                .Kd = 0.0f,
                .MaxOut = 20000,
            },
            .speed_PID = {
                .Kp = 40, // 10 600
                .Ki = 10.0f, // 1 250
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement | PID_ErrorHandle,
                .IntegralLimit = 3000,
                .MaxOut = 8000,
            },
            .current_PID = {
                .Kp = 15.0f, // 0.7 15
                .Ki = 0.1f, // 0.1 0.2
                .Kd = 0,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5000,
                .MaxOut = 6500,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED, .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 初始化成SPEED_LOOP,让拨盘停在原地,防止拨盘上电时乱转
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 注意方向设置为拨盘的拨出的击发方向
        },
        .motor_type = M2006
    };

    loader = DJIMotorInit(&loader_config);

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));

}

float last_time;
float target_angle = 0;
bool init_target_angle = false;
bool loader_block = false;

void ShootTask()
{
    SubGetMessage(shoot_sub, &shoot_cmd_recv);
    if (!init_target_angle)
    {
        target_angle = loader->measure.total_angle;
        init_target_angle = true;
    }

    if (shoot_cmd_recv.shoot_mode == SHOOT_OFF)
    {
        DJIMotorStop(friction_l);
        DJIMotorStop(friction_r);
        DJIMotorStop(loader);
    }else
    {
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        DJIMotorEnable(loader);
    }


    //摩擦轮状态
    if (shoot_cmd_recv.friction_mode == FRICTION_ON)
    {
        switch (shoot_cmd_recv.bullet_speed)
        {
        case SMALL_AMU_15:
            break;
        case SMALL_AMU_18:
            break;
        case SMALL_AMU_30:
            break;
        default:
            DJIMotorSetRef(friction_l, 39000);
            DJIMotorSetRef(friction_r, 39000);
            break;
        }
    }else
    {
        DJIMotorSetRef(friction_l, 0);
        DJIMotorSetRef(friction_r, 0);
    }

    if (hibernate_time + dead_time > DWT_GetTimeline_ms())
        return;
    //拨盘状态
    switch (shoot_cmd_recv.load_mode)
    {
    case LOAD_STOP:
        DJIMotorOuterLoop(loader, SPEED_LOOP);
        DJIMotorSetRef(loader, 0);
        DJIMotorStop(loader);
        break;
    case LOAD_1_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        // DJIMotorSetRef(loader, 20000);
        if (abs(loader->measure.total_angle - target_angle) <= 20.0 * REDUCTION_RATIO_LOADER)
        {
            target_angle += ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
        }else if (loader->measure.total_angle - target_angle >= 20.0 * REDUCTION_RATIO_LOADER)
        {
            target_angle = loader->measure.total_angle;
        }
        DJIMotorSetRef(loader, target_angle);
        hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
        dead_time = 150; //150                                                                   // 完成1发弹丸发射的时间
        break;
    case LOAD_3_BULLET:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);                                                  // 切换到速度环
        DJIMotorSetRef(loader, loader->measure.total_angle + 3 * ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER); // 增加3发
        hibernate_time = DWT_GetTimeline_ms();                                                  // 记录触发指令的时间
        dead_time = 300;                                                                        // 完成3发弹丸发射的时间
        break;
    case LOAD_BURSTFIRE:
        DJIMotorOuterLoop(loader, ANGLE_LOOP);
        // DJIMotorSetRef(loader, 20000);
        if (abs(loader->measure.total_angle - target_angle) <= 20.0 * REDUCTION_RATIO_LOADER)
        {
            target_angle += ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER;
        }else if (loader->measure.total_angle - target_angle >= 20.0 * REDUCTION_RATIO_LOADER)
        {
            target_angle = loader->measure.total_angle;
        }
        DJIMotorSetRef(loader, target_angle);
        hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
        dead_time = 0; //150
        break;
    case LOAD_REVERSE:
        break;
    }

    // 堵转检测
     // if (loader->motor_controller.speed_PID.ERRORHandler.ERRORType == PID_MOTOR_BLOCKED_ERROR)
     // {
     //     DJIMotorOuterLoop(loader, ANGLE_LOOP);
     //     DJIMotorSetRef(loader, loader->measure.total_angle - ONE_BULLET_DELTA_ANGLE * REDUCTION_RATIO_LOADER);
     //     hibernate_time = DWT_GetTimeline_ms();                                              // 记录触发指令的时间
     //     dead_time = 150;
     //     loader->motor_controller.speed_PID.ERRORHandler.ERRORType = PID_ERROR_NONE;
     // }

    PubPushMessage(shoot_pub, (void*)&shoot_feedback_data);
}
