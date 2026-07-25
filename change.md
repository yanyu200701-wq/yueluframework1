在框架的基础上

*  增加了半轮距和半轴距的定义(chassis.c)
*  修改了运动学逆解公式(chassis.c)
*  修改了遥控器控制pitch轴角度的最大限位(robot_def.h)
*  增加了pitch轴限位限制(robot_cmd.c)
*  完成了底盘的运动学正解(chassis.c)
*  Robot_Status_e 添加了一个ROOT_INIT状态(robot_def.h)
*  修改RobotCMDInit(),使其初始化时进入Init状态
*  遥控器控制模式RemoteControlSet()开头加入了一个判断是不是init状态，是的话退出(robot_cmd.c)
*  修改了遥控器右向上随动模式和播轮向下播变成syop恢复时也是右向上的键位冲突(robot_cmd.c)
*  增加了RobotCMDTask中上电时先进入init，等到四元数卡方稳定时才进行下一步的逻辑(robot_cmd.c)
*  增加了RobotCMDTask中init时自动归中的逻辑(robot_cmd.c)
*  增加了RobotCMDTask中两处超时保护(robot_cmd.c)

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



>AI修改
// 修复IntelliSense路径,外部D:/cubemx_repository/路径改为本地${workspaceFolder}/basic_framework/路径(c_cpp_properties.json)
// 添加-Wno-error=unused-variable,将unused-variable降级为warning不阻止编译(CMakeLists.txt)(Makefile)
// 修复Makefile缺少-specs=nosys.specs导致_close等syscall未定义(Makefile)





//地盘运动
//云台运动
//




# 初始化
        robo_def.h里只有stop和ready两个状态
        应该再加一个init状态
        初始化时遥控器控制不了车
        初始化时将robot_state设置为init
        进入RTOS任务时确认四元数卡方稳定
        自动让云台和底盘对齐
        再把state调成ready,只有ready状态才可以进行发送和接收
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
        对于云台自动对齐，由于底盘和定子是固定不动的，只需要云台转到指定的位置。上电时计算出云台底盘的相对角度，这里默认安装的时候编码器正向和imu测出的偏航角正方向是一个方向，只需要设置目标角度是imu测算出的偏航角 + 计算出的相对角度，在RobotCMDTask里的init到ready状态进行pid计算，让偏航角等于目标角,计算出来的相对角度等于0   云台要设置为freemode，就可以进行pid，但是没调用RemoteControlSet就无法控制云台转动，所以为自动模式，也要考虑超时问题
        初始化时底盘和云台等app通过static已经让其默认mode为0电流了




/*
RobotCMDInit被RobotInit调用，RobotInit又在main.c里进行初始化
然后开始RTOS多线程
*/

//随动
# 小陀螺
    把底盘的转速当成前馈和云台的期望速度一起输入到云台速度环PID，但是框架中速度环的实际速度由imu提供，要保持实际速度为0，如果加了速度前馈，加入1000，那么目标速度-实际速度->(0+1000) - 0 =1000，本来实际速度已经达到了目标速度，但是由于加了前馈，让系统误以为没到。这个前馈不好加。



>CalcOffsetAngle 输出的是归一化后的底盘和云台的相对角度     通过can从编码器读取数值，进过dji_motor.c把编码器刻度数转化成角度，再通过gimbal.c调用全局变量把角度反馈给robot_cmd.c，经过CalcOffsetAngle算出云台和底盘的相对角度

# dji_motor.c把编码器值转换成角度是绝对角度，没有正负之分，而CalcOffsetAngle算出来的相对角度有正负之分(归中位置右边为正，归中位置左边为负)

>编码器有定子和转子，定子固定在地盘上，和底盘相对静止，而转子固定在云台上，可以指示编码刻度，底盘在安装编码器的时候已经把底盘正向和编码器值定好了   YAW_CHASSIS_ALIGN_ECD 2711 这是固定的值

>跃鹿框架实现的模式1.云台由遥控器控制自由转动，底盘不转动，由遥控器控制平动。2.云台由遥控器控制自由转动，底盘随云台转动，以云台正方向为参考，由遥控器控制平动3.云台由遥控器控制自由转动，底盘根据遥控器的拉杆位置以设定好的固定转速转动。

底盘的转速还可以根据遥控器摇杆的位置映射一个角速度，摇杆回到原处速度就变成0。但是遥控器通道不够了
通道值映射到-660到660，通过sbus_to_rc和RectifyRCjoystick，RectifyRCjoystick把通道值超出660的都设成。
左右拉杆的值也是在sbus_to_rc进行转换的(remote_control.c)


>     右侧开关上  云台自由 底盘随动      GYRO  FOLLOW
>     右侧开关中  云台自由 底盘不转动    FREE  NOFOLLOW
>     右侧开关下  云台自由 底盘小陀螺    GYRO  ROTATE

>     右侧拉杆up-mid-down控制的是底盘和云台的模式
>     左侧拉杆:up启用鼠标和键盘控制 mid控制视觉模式 down开启云台pitch,yaw电机手动控制，还启用遥控器控制

>     右侧摇杆控制底盘前进后退，左侧摇杆在左侧拉杆是down或者mid未找到目标的情况下控制云台的偏航和俯仰

>     右侧拉杆up同时控制了弹仓打开和模式底盘随动云台的选择



需要归一化的角度计算:底盘和云台之间相对角度，要的是最短路程
不需要归一化的角度计算:遥控器发来后累加的角度与云台imu反应的实际累加偏航角(偏航角范围是0-360)，ins在输出偏航角的时候做了两手准备，一是通过QEKF_INS.UpdateCount对转过的圈数进行计数，而是QEKF_INS.YawAngleLast = QEKF_INS.Yaw保存这一次的转动角度，用来判断下一次转动是否转过了一圈(判断边界是180度)

>红 3.3  白 gnd  棕 dio  黑 clk
>红 1-6  黑 1-7  黄 2-3  绿 2-10