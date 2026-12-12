// app
#include "robot_def.h"
#include "robot_cmd.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
#include "rm_referee.h"
#include "referee_task.h"


// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360


#define PITCH_MIN   (-5.0f)
#define PITCH_MAX   (20.0f)
#define PITCH_STEP  (0.15f)   // 每周期变化量，决定速度    0.35



/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
   
static RC_ctrl_t *rc_data;              // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data; // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;  // 视觉发送数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Subscriber_t *masterProcess_sub;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息

static Robot_Status_e robot_state; // 机器人整体工作状态




referee_info_t* refer_CMD_data; //裁判系统数据指针,初始化时返回



//哨兵模式pitch
static float pitch_target,yaw_target;
static int pitch_dir = 1;   // 1：向上，-1：向下
static float Sentry_Init_Pitch,Sentry_Init_Yaw; //初始位置
static uint8_t is_init = 0;      // 是否已记录初始位置


// 机器人控制模式枚举
typedef enum
{
    ROBOT_CONTROL_MODE_SAFE = 0,
    ROBOT_CONTROL_MODE_COMPETITION,
    ROBOT_CONTROL_MODE_GIMBAL_FIRE,
    ROBOT_CONTROL_MODE_MOVE,
    ROBOT_CONTROL_MODE_SPIN,
    ROBOT_CONTROL_MODE_FRICTION_ONLY,
    ROBOT_CONTROL_MODE_FIRE,
    ROBOT_CONTROL_MODE_ZERO_FORCE,
} RobotControlMode_e;




static RobotControlMode_e current_control_mode = ROBOT_CONTROL_MODE_SAFE;  // 当前机器人控制模式
static uint8_t gimbal_feedback_valid = 0;                                  // 云台反馈数据是否有效的标志位
static uint8_t gimbal_yaw_realign_required = 1;                            // 云台yaw目标是否需要重新对齐的标志位



/*******************************************************************************************/
// 视觉命令离线检测
static uint32_t last_vision_cmd_rx_time_ms = 0;

#define VISION_CMD_TIMEOUT_MS (120u)

static uint8_t VisionCmdIsOnline(void)
{
    uint32_t now_ms = DWT_GetTimeline_ms();

    if (VisionCmdHasNewFrame())
    {
        last_vision_cmd_rx_time_ms = VisionCmdLastRxTimeMs();
    }

    if (last_vision_cmd_rx_time_ms == 0)
    {
        return 0;
    }

    return (uint8_t)((uint32_t)(now_ms - last_vision_cmd_rx_time_ms) <= VISION_CMD_TIMEOUT_MS);
}
/*******************************************************************************************/






/*******************************************************************************************/
/**
 * @brief 将任意角度归一化到[-180,180)
 */
static float NormalizeTo180(float angle_deg)
{
    while (angle_deg >= 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

//角度归一化 
static float NormalizeTo180_Fmod(float angle_deg)
{
    float res=fmodf(angle_deg,360.0f);

    if(res>180.0f)
    {
        res-=360.0f;
    }
    else if(res<=-180.0f)
    {
        res+=360.0f;
    }

    return res;
}
/*******************************************************************************************/



void RobotCMDInit()
{
    // BMI088_Init_Config_s bmi088_config = {
    //     .cali_mode = BMI088_CALIBRATE_ONLINE_MODE,
    //     .work_mode = BMI088_BLOCK_TRIGGER_MODE,
    //     .spi_acc_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOA,
    //         .cs_pin = GPIO_PIN_4,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .acc_int_config = {
    //         .GPIOx = GPIOC,
    //         .GPIO_Pin = GPIO_PIN_4,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .spi_gyro_config = {
    //         .spi_handle = &hspi1,
    //         .GPIOx = GPIOB,
    //         .cs_pin = GPIO_PIN_0,
    //         .spi_work_mode = SPI_DMA_MODE,
    //     },
    //     .gyro_int_config = {
    //         .GPIO_Pin = GPIO_PIN_5,
    //         .GPIOx = GPIOC,
    //         .exti_mode = GPIO_EXTI_MODE_RISING,
    //     },
    //     .heat_pwm_config = {
    //         .htim = &htim10,
    //         .channel = TIM_CHANNEL_1,
    //         .period = 1,
    //     },
    //     .heat_pid_config = {
    //         .Kp = 0.5,
    //         .Ki = 0,
    //         .Kd = 0,
    //         .DeadBand = 0.1,
    //         .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    //         .IntegralLimit = 100,
    //         .MaxOut = 100,
    //     },
    // };
    //bmi088_test = BMI088Register(&bmi088_config);
    rc_data = RemoteControlInit(&huart3);   // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个
    vision_recv_data = VisionInit(&huart1); // 视觉通信串口
    refer_CMD_data=GetRefereeInfo();

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));


#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    gimbal_cmd_send.pitch = 0;

    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = gimbal_fetch_data.yaw_motor_single_round_angle;//gimbal_fetch_data.gimbal_imu_data.Yaw;// // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
    else
        chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
#endif
}


// 根据当前yaw电机角度和视觉目标计算新的yaw目标,保证视觉模式下的连续性和稳定性
static float yaw_angle_deal(float target_angle,float ref_angle)
{
    float nor_ref_angle=NormalizeTo180_Fmod(ref_angle);
    float error_angle=NormalizeTo180_Fmod(target_angle-nor_ref_angle);
    float next_target=ref_angle+error_angle;
    return next_target;
}






/*******************************************************************************************/
//哨兵巡查
static void sentry_patrol(float init_pitch, float init_yaw)
{
    if (is_init==0)
    {
        pitch_target = init_pitch;
        yaw_target = init_yaw;
        is_init = 1;
    }

    // pitch_target += pitch_dir * PITCH_STEP;
    pitch_target=0;
    if (pitch_target >= PITCH_MAX)
    {
        pitch_target = PITCH_MAX;
        pitch_dir = -1;
    }
    else if (pitch_target <= PITCH_MIN)
    {
        pitch_target = PITCH_MIN;
        pitch_dir = 1;
    }
    // if(refer_CMD_data->GameRobotState.current_HP!=0)
    // {
    //     yaw_target+=0.4f;
    // }
    yaw_target=0;
    gimbal_cmd_send.pitch = pitch_target;
    gimbal_cmd_send.yaw = yaw_target;


}
/*******************************************************************************************/








/*******************************************************************************************/

/**
 * @brief 根据遥控器左右三段开关的组合解析机器人控制模式
 *
 * @param left_switch  遥控器左侧三段开关原始值
 * @param right_switch 遥控器右侧三段开关原始值
 * @return RobotControlMode_e 解析得到的控制模式；组合无效时返回安全模式
 */
static RobotControlMode_e robot_mode_choose(uint16_t left_switch, uint16_t right_switch)
{
    switch (left_switch)
    {
    case RC_SW_DOWN:
        switch (right_switch)
        {
        case RC_SW_DOWN:
            return ROBOT_CONTROL_MODE_ZERO_FORCE;
        case RC_SW_MID:
            return ROBOT_CONTROL_MODE_FRICTION_ONLY;
        case RC_SW_UP:
            return ROBOT_CONTROL_MODE_FIRE;
        default:
            return ROBOT_CONTROL_MODE_SAFE;
        }

    case RC_SW_MID:
        switch (right_switch)
        {
        case RC_SW_DOWN:
            return ROBOT_CONTROL_MODE_COMPETITION;
        case RC_SW_MID:
        case RC_SW_UP:
        default:
            return ROBOT_CONTROL_MODE_SAFE;
        }

    case RC_SW_UP:
        switch (right_switch)
        {
        case RC_SW_DOWN:
            return ROBOT_CONTROL_MODE_MOVE;
        case RC_SW_MID:
            return ROBOT_CONTROL_MODE_SPIN;
        case RC_SW_UP:
            return ROBOT_CONTROL_MODE_GIMBAL_FIRE;
        default:
            return ROBOT_CONTROL_MODE_SAFE;
        }

    default:
        return ROBOT_CONTROL_MODE_SAFE;
    }
}
/*******************************************************************************************/










/***************************************************************************************************/
/**
 * @brief 将本周期各执行机构命令重置为安全默认值
 *
 * @note 该函数不会清零云台yaw和pitch目标，以保持正常模式下的角度连续性。
 */
static void reset_control_outputs(void)
{
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_send.mode = 2;
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.wz = 0.0f;
    chassis_cmd_send.chassis_spin_speed = 0.0f;

    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;

    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
}

/**
 * @brief 判断指定控制模式是否要求云台保持零力
 *
 * @param mode 待判断的机器人控制模式
 * @return uint8_t 返回1表示云台应保持零力，返回0表示云台可以进入工作状态
 */
static uint8_t judge_zero_force_mode(RobotControlMode_e mode)
{
    return (uint8_t)(mode == ROBOT_CONTROL_MODE_SAFE ||
                     mode == ROBOT_CONTROL_MODE_ZERO_FORCE);
}

/**
 * @brief 标记云台在下次恢复工作前需要重新对齐yaw目标角度
 *
 * @note 进入安全、无力或急停状态时调用，同时重置哨兵巡查初始化状态。
 */
static void MarkGimbalYawRealignRequired(void)
{
    gimbal_yaw_realign_required = 1;
    is_init = 0;
    pitch_dir = 1;
}

/**
 * @brief 将云台yaw控制目标和巡查中心同步到最新IMU反馈角度
 *
 * @return uint8_t 返回1表示同步成功，返回0表示尚未收到有效云台反馈
 * @note yaw电机配置为反向控制，因此控制目标使用IMU反馈角度的相反数；pitch目标保持不变。
 */
static uint8_t zero_force_feedback(void)
{
    if (!gimbal_feedback_valid)
    {
        return 0;
    }

    gimbal_cmd_send.yaw = -gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;

    Sentry_Init_Yaw = gimbal_cmd_send.yaw;
    yaw_target = gimbal_cmd_send.yaw;
    is_init = 0;
    pitch_dir = 1;

    return 1;
}

/**
 * @brief 处理机器人控制模式切换并重置模式内部状态
 *
 * @param next_mode 下一周期需要运行的控制模式
 */
static void robot_mode_transition(RobotControlMode_e next_mode)
{
    if (current_control_mode == next_mode)
    {
        return;
    }

    if (judge_zero_force_mode(next_mode))   //判断是否云台应无力
    {
        gimbal_yaw_realign_required = 1; // 标记云台yaw目标需要重新对齐
        is_init = 0;                     // 重置哨兵巡查初始化状态
        pitch_dir = 1;
    }
    else
    {
        // 工作模式之间切换时只重置巡查轨迹，不重新对齐连续控制目标
        is_init = 0;
        pitch_dir = 1;
    }

    current_control_mode = next_mode;
}

/**
 * @brief 视觉命令离线时设置云台保持和底盘停止命令
 *
 * @param chassis_coordinate_mode 底盘坐标变换模式，比赛模式使用1，其他模式使用2
 */
static void vision_off_deal(uint8_t chassis_coordinate_mode)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    chassis_cmd_send.mode = chassis_coordinate_mode;
    chassis_cmd_send.vx = 0.0f;
    chassis_cmd_send.vy = 0.0f;
    chassis_cmd_send.chassis_spin_speed = 0.0f;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    is_init = 0;
    pitch_dir = 1;
}
/***************************************************************************************************/







/***************************************************************************************************/
//-----------比赛模式------------//
/**
 * @brief 运行比赛模式，使用视觉控制导航、云台和发射机构
 *
 * @param vision_cmd_online 视觉命令在线标志，非零表示在线
 */
static void RunCompetitionMode(uint8_t vision_cmd_online)
{
    if (!vision_cmd_online)
    {
        vision_off_deal(1);
        return;
    }

    //设置模式
    // shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
    chassis_cmd_send.mode = 1; //导航模式
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    shoot_cmd_send.load_mode = LOAD_STOP;


    //云台
    if (vision_recv_data->cmd.data.tracking.tracking == 1)
    {
        float vision_yaw = -(vision_recv_data->cmd.data.gimbal.yaw * 180.0f / 3.14515926f + 0.65f); //-right
        //对角度进行处理,保证连续性,适应反馈角度的计圈方式
        Sentry_Init_Yaw = gimbal_cmd_send.yaw = yaw_angle_deal(vision_yaw, -gimbal_fetch_data.gimbal_imu_data.YawTotalAngle);
        Sentry_Init_Pitch = gimbal_cmd_send.pitch = -(vision_recv_data->cmd.data.gimbal.pitch * 180.0f / 3.14515926f - 16.5f); //-up16.5 degrees compensation
        is_init = 0; // 确保丢失目标后，巡查模式能以最后记录的追踪位置为中心重新开始
    }
    else
    {
        sentry_patrol(Sentry_Init_Pitch, Sentry_Init_Yaw); //哨兵巡查，传入初始pitch和yaw
    }

    if (gimbal_cmd_send.pitch >= 10.0f)
    {
        gimbal_cmd_send.pitch = 10.0f;
    }
    if (gimbal_cmd_send.pitch <= -10.0f)
    {
        gimbal_cmd_send.pitch = -10.0f;
    }

    //底盘
    chassis_cmd_send.vy = 1400.0f * (float)vision_recv_data->cmd.data.speed_vector.vy;    //1300
    chassis_cmd_send.vx = -1400.0f * (float)vision_recv_data->cmd.data.speed_vector.vx;
    // chassis_cmd_send.chassis_spin_speed = 2 * (float)vision_recv_data->cmd.data.speed_vector.wz;
    chassis_cmd_send.chassis_spin_speed = 0.0f;

    // chassis_cmd_send.chassis_spin_speed = 10.0f;

    //发射机构

    // //摩擦轮
    // if (vision_recv_data->cmd.data.shoot.fric_on)
    // {
    //     shoot_cmd_send.friction_mode = FRICTION_ON;
    // }
    // else
    // {
    //     shoot_cmd_send.friction_mode = FRICTION_OFF;
    // }

    // //拨蛋轮
    // if (vision_recv_data->cmd.data.shoot.fire)
    // {
    //     shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    // }
    // else
    // {
    //     shoot_cmd_send.load_mode = LOAD_STOP;
    // }
}

//-----------云台打弹模式------------//
/**
 * @brief 运行云台打弹模式，控制底盘定速旋转并根据视觉命令瞄准发射
 *
 * @param vision_cmd_online 视觉命令在线标志，非零表示在线
 */
static void RunGimbalFireMode(uint8_t vision_cmd_online)
{
    if (!vision_cmd_online)
    {
        vision_off_deal(2);
        return;
    }

    shoot_cmd_send.shoot_mode = SHOOT_ON;
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;  //CHASSIS_ROTATE
    chassis_cmd_send.mode = 2;
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    shoot_cmd_send.load_mode = LOAD_STOP;


    //云台
    if (vision_recv_data->cmd.data.tracking.tracking == 1)
    {
        float vision_yaw = -(vision_recv_data->cmd.data.gimbal.yaw * 180.0f / 3.14515926f + 0.65f); //-right
        //对角度进行处理,保证连续性,适应反馈角度的计圈方式
        Sentry_Init_Yaw = gimbal_cmd_send.yaw = yaw_angle_deal(vision_yaw, -gimbal_fetch_data.gimbal_imu_data.YawTotalAngle);
        Sentry_Init_Pitch = gimbal_cmd_send.pitch = -(vision_recv_data->cmd.data.gimbal.pitch * 180.0f / 3.14515926f - 16.5f); //-up16.5 degrees compensation
        is_init = 0; // 确保丢失目标后，巡查模式能以最后记录的追踪位置为中心重新开始
    }
    else
    {
        sentry_patrol(Sentry_Init_Pitch, Sentry_Init_Yaw); //哨兵巡查，传入初始pitch和yaw
    }

    if (gimbal_cmd_send.pitch >= 10.0f)
    {
        gimbal_cmd_send.pitch = 10.0f;
    }
    if (gimbal_cmd_send.pitch <= -10.0f)
    {
        gimbal_cmd_send.pitch = -10.0f;
    }

    // chassis_cmd_send.chassis_spin_speed = 10.0f;

    //发射机构
    //摩擦轮
    if (vision_recv_data->cmd.data.shoot.fric_on)
    {
        shoot_cmd_send.friction_mode = FRICTION_ON;
    }
    else
    {
        shoot_cmd_send.friction_mode = FRICTION_OFF;
    }

    //拨蛋轮
    if (vision_recv_data->cmd.data.shoot.fire)
    {
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }

}

//-----------移动模式--------------//
/**
 * @brief 运行遥控器移动模式，底盘跟随云台并关闭发射机构
 */
static void RunMoveMode(void)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    chassis_cmd_send.mode = 2;

    chassis_cmd_send.vy = 7.0f * (float)rc_data[TEMP].rc.rocker_r_;
    chassis_cmd_send.vx = -7.0f * (float)rc_data[TEMP].rc.rocker_r1;
    gimbal_cmd_send.yaw += 0.0008f * (float)rc_data[TEMP].rc.rocker_l_;
    gimbal_cmd_send.pitch += 0.002f * (float)rc_data[TEMP].rc.rocker_l1; //1

    if (gimbal_cmd_send.pitch >= 10.0f)
    {
        gimbal_cmd_send.pitch = 10.0f;
    }
    if (gimbal_cmd_send.pitch <= -10.0f)
    {
        gimbal_cmd_send.pitch = -10.0f;
    }

}

//-----------小陀螺模式------------//
/**
 * @brief 运行小陀螺模式，底盘定速旋转并响应遥控器移动输入
 */
static void RunSpinMode(void)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    chassis_cmd_send.chassis_spin_speed = 25.0f;
    chassis_cmd_send.mode = 2;

    chassis_cmd_send.vy = 7.0f * (float)rc_data[TEMP].rc.rocker_r_;
    chassis_cmd_send.vx = -7.0f * (float)rc_data[TEMP].rc.rocker_r1;
    gimbal_cmd_send.yaw += 0.0008f * (float)rc_data[TEMP].rc.rocker_l_;
    gimbal_cmd_send.pitch += 0.002f * (float)rc_data[TEMP].rc.rocker_l1; //1

    if (gimbal_cmd_send.pitch >= 10.0f)
    {
        gimbal_cmd_send.pitch = 10.0f;
    }
    if (gimbal_cmd_send.pitch <= -10.0f)
    {
        gimbal_cmd_send.pitch = -10.0f;
    }

}

//-----------摩擦轮单开模式------------//
/**
 * @brief 运行摩擦轮单开模式，开启摩擦轮并保持拨弹轮停止
 */
static void RunFrictionOnlyMode(void)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = FRICTION_ON;
    shoot_cmd_send.load_mode = LOAD_STOP;
    chassis_cmd_send.mode = 2;

    chassis_cmd_send.vy = 7.0f * (float)rc_data[TEMP].rc.rocker_r_;
    chassis_cmd_send.vx = -7.0f * (float)rc_data[TEMP].rc.rocker_r1;
    gimbal_cmd_send.yaw += 0.0008f * (float)rc_data[TEMP].rc.rocker_l_;
    gimbal_cmd_send.pitch += 0.002f * (float)rc_data[TEMP].rc.rocker_l1; //1

    if (gimbal_cmd_send.pitch >= 10.0f)
    {
        gimbal_cmd_send.pitch = 10.0f;
    }
    if (gimbal_cmd_send.pitch <= -10.0f)
    {
        gimbal_cmd_send.pitch = -10.0f;
    }

}

//-----------打弹模式------------//
/**
 * @brief 运行遥控器打弹模式，开启摩擦轮和拨弹轮连续发射
 */
static void RunFireMode(void)
{
    gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = FRICTION_ON;
    shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    chassis_cmd_send.mode = 2;

    chassis_cmd_send.vy = 7.0f * (float)rc_data[TEMP].rc.rocker_r_;
    chassis_cmd_send.vx = -7.0f * (float)rc_data[TEMP].rc.rocker_r1;
    gimbal_cmd_send.yaw += 0.0008f * (float)rc_data[TEMP].rc.rocker_l_;
    gimbal_cmd_send.pitch += 0.002f * (float)rc_data[TEMP].rc.rocker_l1; //1

    if (gimbal_cmd_send.pitch >= 10.0f)
    {
        gimbal_cmd_send.pitch = 10.0f;
    }
    if (gimbal_cmd_send.pitch <= -10.0f)
    {
        gimbal_cmd_send.pitch = -10.0f;
    }

}
/***************************************************************************************************/












/***************************************************************************************************/
/**
 * @brief 根据当前状态分发并运行对应的机器人控制模式
 *
 * @param mode              当前机器人控制模式
 * @param vision_cmd_online 视觉命令在线标志，非零表示在线
 */
static void RunRobotControlMode(RobotControlMode_e mode, uint8_t vision_cmd_online)
{
    switch (mode)
    {
    case ROBOT_CONTROL_MODE_COMPETITION:
        RunCompetitionMode(vision_cmd_online);    //比赛上场模式
        break;
    case ROBOT_CONTROL_MODE_GIMBAL_FIRE:
        RunGimbalFireMode(vision_cmd_online);   //单视觉调试模式
        break;
    case ROBOT_CONTROL_MODE_MOVE:
        RunMoveMode();                        //遥控器移动模式
        break;
    case ROBOT_CONTROL_MODE_SPIN:
        RunSpinMode();                       //遥控器小陀螺模式
        break;
    case ROBOT_CONTROL_MODE_FRICTION_ONLY:
        RunFrictionOnlyMode();                //摩擦轮单开模式
        break;
    case ROBOT_CONTROL_MODE_FIRE:
        RunFireMode();                       //退蛋模式
        break;
    case ROBOT_CONTROL_MODE_ZERO_FORCE:
    case ROBOT_CONTROL_MODE_SAFE:
    default:
        // reset_control_outputs()设置
        break;
    }
}
/***************************************************************************************************/














/***************************************************************************************************/
/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{

    uint8_t vision_cmd_online = VisionCmdIsOnline();  //上位机通信在线标志


    //模式选择
    RobotControlMode_e next_mode = robot_mode_choose(rc_data[TEMP].rc.switch_left,rc_data[TEMP].rc.switch_right);  //根据遥控器左右开关选择模式
    robot_mode_transition(next_mode);     //无力状态切换后重新对齐控制标志，赋值current_control_mode
    reset_control_outputs();      //清理控制值

    // 急停期间冻结巡查和手动目标更新，恢复后再执行yaw无扰对齐
    if (robot_state == ROBOT_STOP)
    {
        return;
    }
    // 退出无力模式后，若重对齐标志置位，则重新对齐 yaw 目标和巡查起点
    if (!judge_zero_force_mode(current_control_mode) && gimbal_yaw_realign_required)
    {
        if (!zero_force_feedback())
        {
            return;
        }
        gimbal_yaw_realign_required = 0;
    }
    //模式状态机
    RunRobotControlMode(current_control_mode, vision_cmd_online);



    
}
/***************************************************************************************************/











/***************************************************************************************************/
/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    chassis_cmd_send.vx = rc_data[TEMP].key[KEY_PRESS].w * 300 - rc_data[TEMP].key[KEY_PRESS].s * 300; // 系数待测
    chassis_cmd_send.vy = rc_data[TEMP].key[KEY_PRESS].s * 300 - rc_data[TEMP].key[KEY_PRESS].d * 300;

    gimbal_cmd_send.yaw += (float)rc_data[TEMP].mouse.x / 660 * 10; // 系数待测
    gimbal_cmd_send.pitch += (float)rc_data[TEMP].mouse.y / 660 * 10;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置发射模式
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_STOP;
        break;
    case 1:
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
        break;
    case 2:
        shoot_cmd_send.load_mode = LOAD_3_BULLET;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键开关弹舱
    {
    case 0:
        shoot_cmd_send.lid_mode = LID_OPEN;
        break;
    default:
        shoot_cmd_send.lid_mode = LID_CLOSE;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    {
    case 0:
        chassis_cmd_send.chassis_speed_buff = 40;
        break;
    case 1:
        chassis_cmd_send.chassis_speed_buff = 60;
        break;
    case 2:
        chassis_cmd_send.chassis_speed_buff = 80;
        break;
    default:
        chassis_cmd_send.chassis_speed_buff = 100;
        break;
    }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:

        break;

    default:

        break;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{
    uint8_t emergency_requested = (uint8_t)(rc_data[TEMP].rc.dial > 300);

    // 拨轮的向下拨超过一半进入急停模式.注意向打时下拨轮是正
    if (emergency_requested) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
    }

    if (robot_state != ROBOT_STOP)
    {
        return;
    }

    MarkGimbalYawRealignRequired();
    reset_control_outputs();

    // 遥控器右侧开关为[上],恢复正常运行
    if (!emergency_requested && switch_is_up(rc_data[TEMP].rc.switch_right))
    {
        robot_state = ROBOT_READY;
        LOGINFO("[CMD] reinstate, robot ready");
        return;
    }

    LOGERROR("[CMD] emergency stop!");
}
/***************************************************************************************************/













/***************************************************************************************************/
/* 机器人核心控制任务,200Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
   // BMI088Acquire(bmi088_test,&bmi088_data) ;
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    if (SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data))
    {
        gimbal_feedback_valid = 1;
    }

    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    CalcOffsetAngle();
    // 根据遥控器左侧开关,确定当前使用的控制模式为遥控器调试还是键鼠
    // if (switch_is_down(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[下],遥控器控制
    RemoteControlSet();

    // else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 遥控器左侧开关状态为[上],键盘控制
    //     MouseKeySet();
    // gimbal_cmd_send.pitch = 0.5;
    // gimbal_cmd_send.yaw = 0.1;
    EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 设置视觉发送数据,还需增加加速度和角速度数据
    // VisionSetFlag(chassis_fetch_data.enemy_color,,chassis_fetch_data.bullet_speed)

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
