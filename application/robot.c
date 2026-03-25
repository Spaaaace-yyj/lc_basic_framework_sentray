#include "bsp_init.h"
#include "robot.h"
#include "robot_def.h"
#include "robot_task.h"

//自定义应用层模块
#include "chassis.h"
#include "robot_cmd.h"
#include "gimbal.h"
#include "shoot.h"

#include "dmmotor.h"
// 编译warning,提醒开发者修改机器人参数
#ifndef ROBOT_DEF_PARAM_WARNING
#define ROBOT_DEF_PARAM_WARNING
#pragma message "check if you have configured the parameters in robot_def.h, IF NOT, please refer to the comments AND DO IT, otherwise the robot will have FATAL ERRORS!!!"
#endif // !ROBOT_DEF_PARAM_WARNING

void RobotInit()
{  
    // 关闭中断,防止在初始化过程中发生中断
    // 请不要在初始化过程中使用中断和延时函数！
    // 若必须,则只允许使用DWT_Delay()
    __disable_irq();
    
    BSPInit();
    //自定义应用层初始化
    RobotCMDInit();
    ChassisInit();
    GimbalInit();
    ShootInit();

    //模块初始化
    BuzzerInit();

    //DM电机初始化要在所有任务初始化后完成
    DMMotorControlInit();

    OSTaskInit(); // 创建基础任务

    // 初始化完成,开启中断
    __enable_irq();
}

void RobotTask()
{
    RobotCMDTask();
    ChassisTask();
    GimbalTask();
    ShootTask();

}