//
// Created by spaaaaace on 2025/12/31.
//

#include "robot_cmd.h"
#include "robot_def.h"
//module
#include "message_center.h"
#include "remote_control.h"
#include "dji_motor.h"
#include "master_process.h"
#include "buzzer.h"
#include "rm_referee.h"

#include "stdbool.h"

static Publisher_t *chassis_cmd_pub;    //底盘控制消息发布者
static Chassis_Ctrl_Cmd_s chassis_cmd_msg; //发送给底盘的消息类型

static Publisher_t *gimbal_cmd_pub;
static Subscriber_t *gimbal_feed_sub;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_msg;
static Gimbal_Upload_Data_s gimbal_feed_msg;

static Publisher_t *shoot_cmd_pub;
static Subscriber_t *shoot_feed_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_msg;
static Shoot_Upload_Data_s shoot_feed_msg;

static Vision_Recv_s *vision_recv_data;

static RC_ctrl_t *rc_data;

BuzzzerInstance *buzzer_test;

referee_info_t *referee_data;

//云台世界坐标系下的目标角度
static float gimbal_target_yaw = 0.0f, gimbal_target_pitch = 0.0f, now_gimbal_yaw;

void RobotCMDInit()
{
    Buzzer_config_s buzzer_config ={
        .alarm_level = ALARM_LEVEL_HIGH, //设置警报等级 同一状态下 高等级的响应
        .loudness=  0.4, //设置响度
        .octave=  OCTAVE_2, // 设置音阶
    };
    buzzer_test = BuzzerRegister(&buzzer_config);

    referee_data = RefereeInit(&huart6);

    rc_data = RemoteControlInit(&huart3);
    vision_recv_data = VisionInit(&huart1);

    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));

    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

}

bool checkShooterHeat()
{
    int now_heat = referee_data->PowerHeatData.shooter_17mm_1_barrel_heat;
    int max_heat = referee_data->GameRobotState.shooter_barrel_heat_limit;
    float heat_rate = (float)now_heat / (float)max_heat;
    if (max_heat != 0)
    {
        if (heat_rate >= MAX_SHOOT_HEAT)
        {
            return false;
        }
    }
    return true;
}

void CalcOffsetAngle(bool reverse_flag)
{
    float angle = gimbal_feed_msg.yaw_motor_single_round_angle;
    // float angle = gimbal_feed_msg.yaw_motor_total_angle;
    chassis_cmd_msg.yaw_motor_angle = angle;

    if (angle > YAW_BIG_ALIGN_ANGLE){
        chassis_cmd_msg.offset_angle = angle - YAW_BIG_ALIGN_ANGLE;
    }else if (angle <= YAW_BIG_ALIGN_ANGLE && angle >= YAW_BIG_ALIGN_ANGLE - 180.0f){
        chassis_cmd_msg.offset_angle = angle - YAW_BIG_ALIGN_ANGLE;
    }else{
        chassis_cmd_msg.offset_angle = angle - YAW_BIG_ALIGN_ANGLE + 360.0f;
    }
    if (chassis_cmd_msg.offset_angle > 180.0f)
    {
        chassis_cmd_msg.offset_angle -= 360.0f;
    }else if (chassis_cmd_msg.offset_angle < -180.0f)
    {
        chassis_cmd_msg.offset_angle += 360.0f;
    }
    if (reverse_flag)
    {
        chassis_cmd_msg.offset_angle *= -1.0f;
    }
}

void RemoteControlSet()
{
    //感觉全向轮不需要做底盘跟随云台，全向轮底盘可以没有正方向
    if (switch_is_down(rc_data[TEMP].rc.switch_right))  //右下，大yaw跟随小yaw，底盘跟随大yaw
    {
        chassis_cmd_msg.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_msg.gimbal_mode = GIMBAL_GYRO_MODE;

    }else if (switch_is_up(rc_data[TEMP].rc.switch_right)) //右上，小陀螺
    {
        chassis_cmd_msg.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_msg.gimbal_mode = GIMBAL_GYRO_MODE;

    }else if (switch_is_mid(rc_data[TEMP].rc.switch_right))  //右中
    {
        chassis_cmd_msg.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_msg.gimbal_mode = GIMBAL_GYRO_MODE;
    }

    shoot_cmd_msg.shoot_mode = SHOOT_ON;
    if (rc_data[TEMP].rc.dial < -100)
    {
        shoot_cmd_msg.friction_mode = FRICTION_ON;
    }else
    {
        shoot_cmd_msg.friction_mode = FRICTION_OFF;
    }
    if (rc_data[TEMP].rc.dial < -500 && checkShooterHeat())
    {
        shoot_cmd_msg.load_mode = LOAD_BURSTFIRE;
    }else
    {
        shoot_cmd_msg.load_mode = LOAD_STOP;
    }
    shoot_cmd_msg.shoot_rate = 20;

    gimbal_target_yaw -= 0.0003f * (float)rc_data[TEMP].rc.rocker_r_;
    gimbal_target_pitch += 0.0003f * (float)rc_data[TEMP].rc.rocker_r1;

    if (gimbal_target_yaw - now_gimbal_yaw > 180.0f){
        gimbal_target_yaw -= 360.0f;
    }else if (gimbal_target_yaw - now_gimbal_yaw < -180.0f){
        gimbal_target_yaw += 360.0f;
    }

    //Pitch软件限位
    gimbal_target_pitch = gimbal_target_pitch > PITCH_MAX_ANGLE ? PITCH_MAX_ANGLE : gimbal_target_pitch < PITCH_MIN_ANGLE ? PITCH_MIN_ANGLE : gimbal_target_pitch;

    gimbal_cmd_msg.pitch = gimbal_target_pitch;
    gimbal_cmd_msg.yaw = gimbal_target_yaw;

    //底盘速度
    chassis_cmd_msg.vy = 60.0f * (float)rc_data[TEMP].rc.rocker_l1;
    chassis_cmd_msg.vx = 60.0f * (float)rc_data[TEMP].rc.rocker_l_;

}

void AutoControlMode()
{
    if (switch_is_down(rc_data[TEMP].rc.switch_right))  //右下,导航和自动瞄准
    {
        shoot_cmd_msg.friction_mode = FRICTION_ON;
        chassis_cmd_msg.chassis_mode = CHASSIS_AUTO_MODE;
        gimbal_cmd_msg.gimbal_mode = GIMBAL_AUTO_MODE;
        if (checkShooterHeat() && vision_recv_data->is_fire == 1.0f)//左边拨轮向上，并且收到火控
        {
            shoot_cmd_msg.load_mode = LOAD_BURSTFIRE;
        }else
        {
            shoot_cmd_msg.load_mode = LOAD_STOP;
        }

        chassis_cmd_msg.vx = vision_recv_data->v_x;
        chassis_cmd_msg.vy = vision_recv_data->v_y;
        if ((float)referee_data->GameState.game_progress == 4)
        {
            if (vision_recv_data->nav_state == 1)
            {
                chassis_cmd_msg.wz = -3000.0f;
            }else
            {
                chassis_cmd_msg.wz = 0.0f;
            }
        }else
        {
            chassis_cmd_msg.wz = -2000.0f;
        }

        gimbal_cmd_msg.pitch = vision_recv_data->pitch > PITCH_MAX_ANGLE ? PITCH_MAX_ANGLE : vision_recv_data->pitch < PITCH_MIN_ANGLE ? PITCH_MIN_ANGLE : vision_recv_data->pitch;
        gimbal_cmd_msg.yaw = vision_recv_data->yaw;

        if (gimbal_cmd_msg.yaw - now_gimbal_yaw > 180.0f){
            gimbal_cmd_msg.yaw -= 360.0f;
        }else if (gimbal_cmd_msg.yaw - now_gimbal_yaw < -180.0f){
            gimbal_cmd_msg.yaw += 360.0f;
        }
    }else if (switch_is_up(rc_data[TEMP].rc.switch_right)) //右上，单导航，调试用
    {
        shoot_cmd_msg.friction_mode = FRICTION_OFF;
        chassis_cmd_msg.chassis_mode = CHASSIS_AUTO_MODE;
        gimbal_cmd_msg.gimbal_mode = GIMBAL_GYRO_MODE;
        chassis_cmd_msg.vx = vision_recv_data->v_x;
        chassis_cmd_msg.vy = vision_recv_data->v_y;
        chassis_cmd_msg.wz = 0.0;
        gimbal_target_yaw -= 0.0003f * (float)rc_data[TEMP].rc.rocker_r_;
        gimbal_target_pitch += 0.0003f * (float)rc_data[TEMP].rc.rocker_r1;
        gimbal_target_pitch = gimbal_target_pitch > PITCH_MAX_ANGLE ? PITCH_MAX_ANGLE : gimbal_target_pitch < PITCH_MIN_ANGLE ? PITCH_MIN_ANGLE : gimbal_target_pitch;

    }else if (switch_is_mid(rc_data[TEMP].rc.switch_right))  //右中，单自动瞄准，调试用
    {
        shoot_cmd_msg.friction_mode = FRICTION_ON;
        gimbal_cmd_msg.gimbal_mode = GIMBAL_AUTO_MODE;
        chassis_cmd_msg.chassis_mode = CHASSIS_NO_FOLLOW;

        if (checkShooterHeat() && rc_data[TEMP].rc.dial < -500 && vision_recv_data->is_fire == 1.0f)//左边拨轮向上，并且收到火控
        {
            shoot_cmd_msg.load_mode = LOAD_BURSTFIRE;
        }else
        {
            shoot_cmd_msg.load_mode = LOAD_STOP;
        }

        gimbal_cmd_msg.pitch = vision_recv_data->pitch > PITCH_MAX_ANGLE ? PITCH_MAX_ANGLE : vision_recv_data->pitch < PITCH_MIN_ANGLE ? PITCH_MIN_ANGLE : vision_recv_data->pitch;
        gimbal_cmd_msg.yaw = vision_recv_data->yaw;

        if (gimbal_cmd_msg.yaw - now_gimbal_yaw > 180.0f){
            gimbal_cmd_msg.yaw -= 360.0f;
        }else if (gimbal_cmd_msg.yaw - now_gimbal_yaw < -180.0f){
            gimbal_cmd_msg.yaw += 360.0f;
        }
        //底盘速度
        chassis_cmd_msg.vy = 35.0f * (float)rc_data[TEMP].rc.rocker_l1;
        chassis_cmd_msg.vx = 35.0f * (float)rc_data[TEMP].rc.rocker_l_;
        chassis_cmd_msg.wz = 0.0f;
    }
}

void EmergencyHandler()
{
    gimbal_cmd_msg.gimbal_mode = GIMBAL_ZERO_FORCE;
    chassis_cmd_msg.chassis_mode = CHASSIS_ZERO_FORCE;
    shoot_cmd_msg.friction_mode = FRICTION_OFF;
    shoot_cmd_msg.load_mode = LOAD_STOP;
    shoot_cmd_msg.shoot_mode = SHOOT_OFF;
}

void RobotCMDTask()
{
    //更新云台反馈
    SubGetMessage(gimbal_feed_sub, &gimbal_feed_msg);
    now_gimbal_yaw = gimbal_feed_msg.yaw;

    if (switch_is_mid(rc_data[TEMP].rc.switch_left))//左边中遥控器模式
    {
        RemoteControlSet();
    }else if (switch_is_up(rc_data[TEMP].rc.switch_left))//左上，上位机全权控制机器人
    {
        AutoControlMode();
    }
    if (switch_is_down(rc_data[TEMP].rc.switch_left))
    {
        EmergencyHandler();
    }

    //设置裁判系统发送消息
    VisionSetFlag((float)referee_data->GameState.game_progress, (float)referee_data->GameRobotState.current_HP);

    CalcOffsetAngle(true);

    PubPushMessage(chassis_cmd_pub, (void*)&chassis_cmd_msg);
    PubPushMessage(gimbal_cmd_pub, (void*)&gimbal_cmd_msg);
    PubPushMessage(shoot_cmd_pub, (void*)&shoot_cmd_msg);
}