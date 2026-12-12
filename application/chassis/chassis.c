/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "power_control.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include "master_process.h"
#include "gimbal.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长


/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static PIDInstance buffer_PID;             // 用于底盘的缓冲能量PID
static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap;                                       // 超级电容
static DJIMotorInstance *motor_lf, *motor_rf, *motor_lb, *motor_rb; // left right forward back

static attitude_t* IMU_DATA;

static float normalize_rad(float deg);

/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
static float chassis_vx, chassis_vy;                      // 将云台系的速度投影到底盘
static float vt_lf, vt_rf, vt_lb, vt_rb;                  // 底盘速度解算后的临时输出,待进行限幅

static float chassis_angle;   //底盘绝对角度


referee_info_t* get_referr_data_pr(void)
{
    return referee_data;
}




/**
  *  角度归一化处理（单位deg）
 **/
static float normalize_rad(float deg)
{
    // 把任意角度归一化到 [-PI, PI]
    while (deg > 180.0f)   deg -= 360.0f;
    while (deg < -180.0f)  deg += 360.0f;
    return deg;	
}


void ChassisInit()
{
    // 四个轮子的参数一样,改tx_id和反转标志位即可
    Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,    //暂时改为can2
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = 10, // 4.5
                .Ki = 0,   // 0
                .Kd = 0,   // 0
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 15000,
                .Output_LPF_RC = 0.3,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP, // 设置为开环，电机设定值由下面的功率控制设定，不走普通的pid
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };
    //  @todo: 当前还没有设置电机的正反转,仍然需要手动添加reference的正负号,需要电机module的支持,待修改.
    //使用功率控制的电机需要使用PowerControlInit()函数初始化,因为电机的控制方式不同
    chassis_motor_config.can_init_config.tx_id = 2;  //1
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lf = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 3; //2   1
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rf = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 4; //4
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_lb = PowerControlInit(&chassis_motor_config);

    chassis_motor_config.can_init_config.tx_id = 1;  //3
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_rb = PowerControlInit(&chassis_motor_config);


    IMU_DATA=get_IMU_data();
    referee_data = UITaskInit(&huart6, &ui_data); // 裁判系统初始化,会同时初始化UI

/* Buffer环暂未测试，逻辑是计算期望buffer与实际buffer的差值，转换为冗余的功率，todo：输入给功率控制部分，待完善 */
    PID_Init_Config_s Buffer_pid_conf = {
        .Kp = 0.1,
        .Ki = 0,
        .Kd = 0,
        .IntegralLimit = 1000,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = 1000,
    };
    PIDInit(&buffer_PID, &Buffer_pid_conf); // 缓冲能量PID初始化
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x061, // 超级电容默认接收id
            .rx_id = 0x052, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化

    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

/* ---------------- 小陀螺变速(半正弦) ----------------
 * chassis_spin_speed 由"定速"改成"峰值转速", 实际转速按"已自转角度"调制:
 *     [0, SPIN_SLOW_DEG)    恒速慢转 = SPIN_SLOW_RATIO * 峰值   <-- 视觉停滞段
 *     [SPIN_SLOW_DEG, 360)  半正弦: 慢段转速 -> 峰值 -> 慢段转速  <-- 快扫段
 * 相位取 offset_angle(云台相对底盘的偏航角): 底盘自转一圈它正好扫过 360°,
 * 因此不需要累加器、不会漂, 也不用改 robot_cmd.c。
 * 调参: SPIN_SLOW_DEG 决定"慢的那段转过多大角度"(视觉主旋钮, 0~360),
 *       SPIN_SLOW_RATIO 决定"慢到多少"(0~1), 两者别同时压太狠。
 * 注意: 相位依赖云台 gyro 稳向(RunSpinMode 已设 GIMBAL_GYRO_MODE);
 *       若云台改为跟随底盘, offset_angle 不再扫动, 需改成内部累加相位。
 */
#define SPIN_SLOW_RATIO 0.2f  // 慢段转速 / 峰值转速, 越小越"停"
#define SPIN_SLOW_DEG   125.0f // 慢段占一圈的角度, 必须在 (0, 360) 之间

/**
 * @brief 小陀螺变速: 按"已自转角度"给出转速系数(相位锁在角度上而非时间上)
 * @param deg 底盘相对角度(度), 任意范围均可
 */
static float SpinSpeedFactor(float deg)
{
    float p = deg;
    while (p >= 360.0f) p -= 360.0f;
    while (p < 0.0f) p += 360.0f;
    if (p < SPIN_SLOW_DEG) return SPIN_SLOW_RATIO;            // 慢段: 恒速
    float u = (p - SPIN_SLOW_DEG) / (360.0f - SPIN_SLOW_DEG); // 快段 0~1
    return SPIN_SLOW_RATIO + (1.0f - SPIN_SLOW_RATIO) * arm_sin_f32(3.14159265f * u);
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
static void MecanumCalculate()
{
    vt_lf = -chassis_vx - chassis_vy - chassis_cmd_recv.wz * LF_CENTER;
    vt_rf = -chassis_vx + chassis_vy - chassis_cmd_recv.wz * RF_CENTER;
    vt_lb = chassis_vx - chassis_vy - chassis_cmd_recv.wz * LB_CENTER;
    vt_rb = chassis_vx + chassis_vy - chassis_cmd_recv.wz * RB_CENTER;
}

/**
 * @brief 全向轮正解
 * 
 */
static void OminiCalculate()
{
    //float vx = chassis_vx * 1.0f;
    //float vy = chassis_vy * 1.0f;
    float vx = chassis_vx * SQRT_OVER_TWO;
    float vy = chassis_vy * SQRT_OVER_TWO;
    float vw = chassis_cmd_recv.wz * CHASSIS_CENTER;

    if(chassis_cmd_recv.mode==1)
    {
        //导航模式底盘
        vt_rf =   vx - vy + vw; 
        vt_lf =   - vx - vy + vw;
        vt_rb =  vx + vy + vw;
        vt_lb =   -vx + vy + vw;        
    }
    else if(chassis_cmd_recv.mode==2)
    {
        //小陀螺跟随模式底盘
        vt_lf =   vx - vy + vw; 
        vt_rf =   - vx - vy + vw;
        vt_lb =  vx + vy + vw;
        vt_rb =   -vx + vy + vw;
    }







}

static void OminiInverseCalculate()
{
   // 获取四个轮子的实际速度反馈 (单位: rad/s)
   float speed_lf = motor_lf->measure.speed_aps;
   float speed_rf = motor_rf->measure.speed_aps;
   float speed_lb = motor_lb->measure.speed_aps;
   float speed_rb = motor_rb->measure.speed_aps;
    
   // 逆运动学解算公式 (需要根据实际的麦轮布局调整系数)
   // 这里假设是标准的麦轮布局
   float vx = (-speed_lf + speed_rf - speed_lb + speed_rb) * SQRT_OVER_TWO * RADIUS_WHEEL;
   float vy = (-speed_lf - speed_rf + speed_lb + speed_rb) * SQRT_OVER_TWO * RADIUS_WHEEL;
   float wz = ( speed_lf + speed_rf + speed_lb + speed_rb) * RADIUS_WHEEL / (CHASSIS_CENTER * 2.0f);   
   //float vx = (-speed_lf - speed_rf + speed_lb + speed_rb) * SQRT_OVER_TWO * RADIUS_WHEEL;
   //float vy = (-speed_lf + speed_rf + speed_lb - speed_rb) * SQRT_OVER_TWO * RADIUS_WHEEL;
   //float wz = (-speed_lf + speed_rf - speed_lb + speed_rb) * RADIUS_WHEEL / (CHASSIS_CENTER * 2.0f);
    
   // 将计算得到的底盘速度反馈给上位机
   VisionSetChassisVel(vx, vy, wz);
    
   // 同时更新反馈数据结构
   chassis_feedback_data.real_vx = vx;
   chassis_feedback_data.real_vy = vy;
   chassis_feedback_data.real_wz = wz;
}
/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;

    // 完成功率限制后进行电机参考输入设定
    DJIMotorSetRef(motor_lf, vt_lf);
    DJIMotorSetRef(motor_rf, vt_rf);
    DJIMotorSetRef(motor_lb, vt_lb);
    DJIMotorSetRef(motor_rb, vt_rb);
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD

    SetPowerLimit(referee_data->GameRobotState.chassis_power_limit);//设置功率限制
    const uint8_t stopped = chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE;
    if (stopped)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
        chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,不单独设置pid,以误差角度平方为速度输出
        chassis_cmd_recv.wz = 0.15 *chassis_cmd_recv.offset_angle ;//+ 0.00f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        break;
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;半正弦变速:慢转段保证视觉停滞,快扫段保证威胁
        /* offset_angle(云台相对底盘偏航角)自转一圈正好扫 360°,直接当相位,无需累加 */
        chassis_cmd_recv.wz = chassis_cmd_recv.chassis_spin_speed * SpinSpeedFactor(-chassis_cmd_recv.offset_angle);
        // chassis_cmd_recv.wz = 12.0f;
        break;
    default:
        break;
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)

    if(chassis_cmd_recv.mode==1)
    {
        chassis_angle=IMU_DATA->Yaw-chassis_cmd_recv.offset_angle;      
         
    }
    else if(chassis_cmd_recv.mode==2)
    {
        chassis_angle=chassis_cmd_recv.offset_angle; 
    }
    //归一化处理
    chassis_angle = normalize_rad(chassis_angle);

    static float sin_theta, cos_theta;
    cos_theta = arm_cos_f32(chassis_angle * DEGREE_2_RAD);
    sin_theta = arm_sin_f32(chassis_angle * DEGREE_2_RAD);    
    // cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    // sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
   
    chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;     



    // 根据控制模式进行正运动学解算,计算底盘输出
    OminiCalculate();
    OminiInverseCalculate();

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();
    if (!stopped)
    {
        DJIMotorEnable(motor_lf);
        DJIMotorEnable(motor_rf);
        DJIMotorEnable(motor_lb);
        DJIMotorEnable(motor_rb);
    }

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}
