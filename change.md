在框架的基础上

*  增加了半轮距和半轴距的定义(chassis.c)
*  修改了运动学逆解公式(chassis.c)

*  修改了遥控器控制pitch轴角度的最大限位(robot_def.h)
*  增加了pitch轴限位限制(robot_cmd.c)

>原代码
控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    }
    else if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
    }
修改了robot_cmd.c中底盘和云台联动的模式选择

*     右侧开关上  云台自由 底盘随动      GYRO  FOLLOW
*     右侧开关中  云台自由 底盘不转动    FREE  NOFOLLOW
*     右侧开关下  云台自由 底盘小陀螺    GYRO  ROTATE



>AI修改
// 修复IntelliSense路径,外部D:/cubemx_repository/路径改为本地${workspaceFolder}/basic_framework/路径(c_cpp_properties.json)
// 添加-Wno-error=unused-variable,将unused-variable降级为warning不阻止编译(CMakeLists.txt)(Makefile)
// 修复Makefile缺少-specs=nosys.specs导致_close等syscall未定义(Makefile)


*  完成了底盘的运动学正解(chassis.c)

*  Robot_Status_e 添加了一个ROOT_INIT状态(robot_def.h)
*  修改RobotCMDInit(),使其初始化时进入Init状态
*  遥控器控制模式RemoteControlSet()开头加入了一个判断是不是init状态，是的话退出(robot_cmd.c)
*  


//地盘运动
//云台运动
//


/* 
初始化
>robo_def.h里只有stop和ready两个状态
>应该再加一个init状态
>初始化时遥控器控制不了车

>初始化时将robot_state设置为init
>进入RTOS任务时确认四元数卡方稳定
>再把state调成ready,只有ready状态才可以进行发送和接收

但是我之前把拨杆右侧向上变成了底盘随动云台
现在EmergencyHandler
if (switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
定义向上为恢复正常运行，冲突了
于是删除这一段，改为播；轮向下播超过300进入stop
恢复通过RootCMDTask走stop-init-ready
x  再写一个函数state_init_to_ready封装一下从init-ready的逻辑
可以直接判断后return

考虑到如果imu出问题了就会一直卡在init
可以加一个超时
*/

/*
RobotCMDInit被RobotInit调用，RobotInit又在main.c里进行初始化
然后开始RTOS多线程
*/

//随动
//小陀螺
//
//