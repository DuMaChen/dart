/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       missile_task.c/h
  * @brief      missile control task, because use the euler angle calculated by
  *             gyro sensor, range (-pi,pi), angle set-point must be in this 
  *             range.missile has two control mode, gyro mode and enconde mode
  *             gyro mode: use euler angle to control, encond mode: use enconde
  *             angle to control. and has some special mode:cali mode, motionless
  *             mode.
  *             完成云台控制任务，由于云台使用陀螺仪解算出的角度，其范围在（-pi,pi）
  *             故而设置目标角度均为范围，存在许多对角度计算的函数。云台主要分为2种
  *             状态，陀螺仪控制状态是利用板载陀螺仪解算的姿态角进行控制，编码器控制
  *             状态是通过电机反馈的编码值控制的校准，此外还有校准状态，停止状态等。
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add some annotation
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "missile_task.h"

#include "main.h"

#include "cmsis_os.h"

#include "arm_math.h"
#include "CAN_receive.h"
#include "user_lib.h"
#include "detect_task.h"
#include "remote_control.h"
#include "gimbal_behaviour.h"
#include "INS_task.h"
#include "shoot.h"
#include "pid.h"
#include "AutoGimbal.h"
#include "tim.h"
#include "struct_typedef.h"

extern void user_delay_us(uint16_t us);
extern void user_delay_ms(uint16_t ms);

int LOADING = 1;
int LAUNCHCOMPLETE = 1;
int TIME = 0;
int CHECK3508 = 0;
int CHECK_3508_R = 0;
int CHECK_3508_L = 0;
int CHECK2006 = 0;
int AGAINCHECKLIMIT = 0;
int CHECKSLIDEMAKEWAY = 0;
int CHECK2006BACK = 1;

gimbal_control_t Auto_Gimbal_data;
missile_control_t Missle_control;
extern shoot_control_t shoot_control;          //射击数据


//motor enconde value format, range[0-8191]
//电机编码值规整 0—8191
#define ecd_format(ecd)         \
    {                           \
        if ((ecd) > ECD_RANGE)  \
            (ecd) -= ECD_RANGE; \
        else if ((ecd) < 0)     \
            (ecd) += ECD_RANGE; \
    }

#define gimbal_total_pid_clear(gimbal_clear)                                                   \
    {                                                                                          \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid);   \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_relative_angle_pid);   \
        PID_clear(&(gimbal_clear)->gimbal_yaw_motor.gimbal_motor_gyro_pid);                    \
                                                                                               \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid); \
        gimbal_PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_relative_angle_pid); \
        PID_clear(&(gimbal_clear)->gimbal_pitch_motor.gimbal_motor_gyro_pid);                  \
    }

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t gimbal_high_water;
#endif
//微动开关IO
#define BUTTEN_TRIG_PIN_L HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin_L)
#define BUTTEN_TRIG_PIN_R HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin_R)
#define BUTTEN_TRIG_PIN_R1 HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_R1_Port, BUTTON_TRIG_Pin_R1)
/**
  * @brief          "gimbal_control" valiable initialization, include pid initialization, remote control data point initialization, missile motors
  *                 data point initialization, and gyro sensor angle point initialization.
  * @param[out]     init: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
  * @param[out]     init:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_init(gimbal_control_t *init);


/**
  * @brief          set missile control mode, mainly call 'gimbal_behaviour_mode_set' function
  * @param[out]     gimbal_set_mode: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          设置云台控制模式，主要在'gimbal_behaviour_mode_set'函数中改变
  * @param[out]     gimbal_set_mode:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_set_mode(gimbal_control_t *set_mode);
/**
  * @brief          missile some measure data updata, such as motor enconde, euler angle, gyro
  * @param[out]     gimbal_feedback_update: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
  * @param[out]     gimbal_feedback_update:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_feedback_update(gimbal_control_t *feedback_update);

/**
  * @brief          when missile mode change, some param should be changed, suan as  yaw_set should be new yaw
  * @param[out]     mode_change: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          云台模式改变，有些参数需要改变，例如控制yaw角度设定值应该变成当前yaw角度
  * @param[out]     mode_change:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_mode_change_control_transit(gimbal_control_t *mode_change);

/**
  * @brief          calculate the relative angle between ecd and offset_ecd
  * @param[in]      ecd: motor now encode
  * @param[in]      offset_ecd: missile offset encode
  * @retval         relative angle, unit rad
  */
/**
  * @brief          计算ecd与offset_ecd之间的相对角度
  * @param[in]      ecd: 电机当前编码
  * @param[in]      offset_ecd: 电机中值编码
  * @retval         相对角度，单位rad
  */
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);
/**
  * @brief          set missile control set-point, control set-point is set by "gimbal_behaviour_control_set".         
  * @param[out]     gimbal_set_control: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          设置云台控制设定值，控制值是通过gimbal_behaviour_control_set函数设置的
  * @param[out]     gimbal_set_control:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_set_control(gimbal_control_t *set_control);
/**
  * @brief          control loop, according to control set-point, calculate motor current, 
  *                 motor current will be sent to motor
  * @param[out]     gimbal_control_loop: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
  * @param[out]     gimbal_control_loop:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_control_loop(gimbal_control_t *control_loop);

/**
  * @brief          missile control mode :GIMBAL_MOTOR_GYRO, use euler angle calculated by gyro sensor to control. 
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_motor_absolute_angle_control(gimbal_motor_t *gimbal_motor);
/**
  * @brief          missile control mode :GIMBAL_MOTOR_ENCONDE, use the encode relative angle  to control. 
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_motor_relative_angle_control(gimbal_motor_t *gimbal_motor);
/**
  * @brief          missile control mode :GIMBAL_MOTOR_RAW, current  is sent to CAN bus. 
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          云台控制模式:GIMBAL_MOTOR_RAW，电流值直接发送到CAN总线.
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_motor_raw_angle_control(gimbal_motor_t *gimbal_motor);


/******AUTOAIM********/	
static void gimbal_motor_auto_angle_control(gimbal_motor_t *gimbal_motor);	
static void gimbal_absolute_angle_limit_autoooo(gimbal_motor_t *gimbal_motor, fp32 add);
/******小陀螺********/	
static void GIMBAL_absolute_angle_NOlimit(gimbal_motor_t *gimbal_motor, fp32 add);


/**
  * @brief          limit angle set in GIMBAL_MOTOR_GYRO mode, avoid exceeding the max angle
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          在GIMBAL_MOTOR_GYRO模式，限制角度设定,防止超过最大
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
	
static void gimbal_absolute_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add);
/**
  * @brief          limit angle set in GIMBAL_MOTOR_ENCONDE mode, avoid exceeding the max angle
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          在GIMBAL_MOTOR_ENCONDE模式，限制角度设定,防止超过最大
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_relative_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add);

/**
  * @brief          missile angle pid init, because angle is in range(-pi,pi),can't use PID in pid.c
  * @param[out]     pid: pid data pointer stucture
  * @param[in]      maxout: pid max out
  * @param[in]      intergral_limit: pid max iout
  * @param[in]      kp: pid kp
  * @param[in]      ki: pid ki
  * @param[in]      kd: pid kd
  * @retval         none
  */
/**
  * @brief          云台角度PID初始化, 因为角度范围在(-pi,pi)，不能用PID.c的PID
  * @param[out]     pid:云台PID指针
  * @param[in]      maxout: pid最大输出
  * @param[in]      intergral_limit: pid最大积分输出
  * @param[in]      kp: pid kp
  * @param[in]      ki: pid ki
  * @param[in]      kd: pid kd
  * @retval         none
  */
static void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 intergral_limit, fp32 kp, fp32 ki, fp32 kd);

/**
  * @brief          missile PID clear, clear pid.out, iout.
  * @param[out]     pid_clear: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          云台PID清除，清除pid的out,iout
  * @param[out]     pid_clear:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_PID_clear(gimbal_PID_t *pid_clear);
/**
  * @brief          missile angle pid calc, because angle is in range(-pi,pi),can't use PID in pid.c
  * @param[out]     pid: pid data pointer stucture
  * @param[in]      get: angle feeback
  * @param[in]      set: angle set-point
  * @param[in]      error_delta: rotation speed
  * @retval         pid out
  */
/**
  * @brief          云台角度PID计算, 因为角度范围在(-pi,pi)，不能用PID.c的PID
  * @param[out]     pid:云台PID指针
  * @param[in]      get: 角度反馈
  * @param[in]      set: 角度设定
  * @param[in]      error_delta: 角速度
  * @retval         pid 输出
  */
static fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 error_delta);

/**
  * @brief          missile calibration calculate
  * @param[in]      gimbal_cali: cali data
  * @param[out]     yaw_offset:yaw motor middle place encode
  * @param[out]     pitch_offset:pitch motor middle place encode
  * @param[out]     max_yaw:yaw motor max machine angle
  * @param[out]     min_yaw: yaw motor min machine angle
  * @param[out]     max_pitch: pitch motor max machine angle
  * @param[out]     min_pitch: pitch motor min machine angle
  * @retval         none
  */
/**
  * @brief          云台校准计算
  * @param[in]      gimbal_cali: 校准数据
  * @param[out]     yaw_offset:yaw电机云台中值
  * @param[out]     pitch_offset:pitch 电机云台中值
  * @param[out]     max_yaw:yaw 电机最大机械角度
  * @param[out]     min_yaw: yaw 电机最小机械角度
  * @param[out]     max_pitch: pitch 电机最大机械角度
  * @param[out]     min_pitch: pitch 电机最小机械角度
  * @retval         none
  */
static void calc_gimbal_cali(const gimbal_step_cali_t *gimbal_cali, uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch);




static void missile_feedback_update(missile_control_t *feedback_update);
	


static void missile_state_transition(missile_control_t *machine);



static void missile_init(void);



static void missile_control_loop(missile_control_t *control);
#if GIMBAL_TEST_MODE
//j-scope 帮助pid调参
static void J_scope_gimbal_test(void);
#endif




//missile control data
//云台控制所有相关数据
gimbal_control_t gimbal_control;


void calculate_motor3508_total_angle(motor_3508_t *motor_data)
{
	if(motor_data->offset_flag == 0)
	{
		motor_data->offset_ecd=motor_data->ecd;
		motor_data->round_cnt = 0;
		motor_data->offset_flag=1;
	}
	else
	{
		if(motor_data->ecd - motor_data->last_ecd >  4096) motor_data->round_cnt--;
		if(motor_data->ecd - motor_data->last_ecd < -4096) motor_data->round_cnt++;
	}
	motor_data->total_ecd=motor_data->round_cnt * (int64_t)8192 + motor_data->ecd - motor_data->offset_ecd;
	
}

//motor current 
//发送的电机电流
static int16_t yaw_can_set_current = 0, pitch_can_set_current = 0,shoot_can_set_current = 0;

/**
  * @brief          missile task, osDelay GIMBAL_CONTROL_TIME (1ms) 
  * @param[in]      pvParameters: null
  * @retval         none
  */
/**
  * @brief          云台任务，间隔 GIMBAL_CONTROL_TIME 1ms
  * @param[in]      pvParameters: 空
  * @retval         none
  */

void missile_task(void const *pvParameters)
{
    //等待陀螺仪任务更新陀螺仪数据
    //wait a time
    vTaskDelay(GIMBAL_TASK_INIT_TIME);
    //missile init
    //飞镖初始化
    missile_init();
    //wait for all motor online
    //判断电机是否都上线
	
	 
    missile_feedback_update(&Missle_control);

    while (1)
    {
		
				
				missile_feedback_update(&Missle_control);
				missile_control_loop(&Missle_control);	
				missile_state_transition(&Missle_control);
			
				if(switch_is_down(Missle_control.shoot_rc->rc.s[0]))		
				{
					CAN_cmd_shoot(0,0,0, 0);
					CAN_cmd_gimbal(0, 0, 0, 0);			 
				}			
				else
				{//left-p right-n loading
				//left-n right-p inverse
				CAN_cmd_shoot(Missle_control.L_3508.give_current,Missle_control.given_1_current,Missle_control.R_3508.give_current, Missle_control.given_2_current);//Missle_control.R_3508.give_current
				//CAN_cmd_shoot(2000,0, -2000, 0);
				CAN_cmd_gimbal(Missle_control.motor_6020.given_current, 0, 0, 0);			  
				}
				
        vTaskDelay(GIMBAL_CONTROL_TIME);

    }
}

static void missile_init(void)
{
	
    static const fp32 speed_6020_pid[3] = {3600, 0, 0};;
		static const fp32 R_3508_speed_pid[3] = {10,0.1,0};
		static const fp32 L_3508_speed_pid[3] = {10,0.1,0};
		static const fp32 Trigger_speed_pid[3] = {TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD};
		static const fp32 Trigger_angle_pid[3] = {TRIGGER_ANGLE_PID_KP, TRIGGER_ANGLE_PID_KI, TRIGGER_ANGLE_PID_KD};
		
    Missle_control.currentState = INITIALIZE;
		Missle_control.motor_6020.offset_ecd = 0;//6020电机编码器中值
    //遥控器指针
    Missle_control.shoot_rc = get_remote_control_point();
    //电机指针
		Missle_control.motor_2006_measure_1= get_motor_2006_1_measure_point();
		Missle_control.motor_2006_measure_2= get_motor_2006_2_measure_point();
    Missle_control.motor_6020.gimbal_motor_measure = get_yaw_gimbal_motor_measure_point();
		Missle_control.R_3508.motor_measure = get_R_3508_measure_point();
		Missle_control.L_3508.motor_measure = get_L_3508_measure_point();
    //初始化PID
		PID_init(&Missle_control.motor_2006_1_speed_pid, PID_POSITION, Trigger_speed_pid, TRIGGER_READY_PID_MAX_OUT, TRIGGER_READY_PID_MAX_IOUT);
		PID_init(&Missle_control.motor_2006_2_speed_pid, PID_POSITION, Trigger_speed_pid, TRIGGER_READY_PID_MAX_OUT, TRIGGER_READY_PID_MAX_IOUT);
		PID_init(&Missle_control.motor_2006_angle_pid, PID_POSITION, Trigger_angle_pid, -4, 4);
		gimbal_PID_init(&Missle_control.motor_6020.gimbal_motor_relative_angle_pid, 2, 0, 50,0, 0.1);
		PID_init(&Missle_control.motor_6020.gimbal_motor_gyro_pid, PID_POSITION, speed_6020_pid, 30000, 5000);
		PID_init(&Missle_control.R_3508_pid, PID_POSITION, R_3508_speed_pid, 10000, 7000);
		PID_init(&Missle_control.L_3508_pid, PID_POSITION, L_3508_speed_pid,	10000, 7000 );
		
    //更新数据
    missile_feedback_update(&Missle_control);
		Missle_control.R_3508.give_current = 0;
		Missle_control.L_3508.give_current = 0;
  
}


void user_delay_us(uint16_t us)
{
    for(; us > 0; us--)
    {
        for(uint8_t i = 50; i > 0; i--)
        {
            ;
        }
    }
}

void user_delay_ms(uint16_t ms)
{
    for(; ms > 0; ms--)
    {
        user_delay_us(1000);
    }
}
	

static void missile_feedback_update(missile_control_t *feedback_update)
{		
		if (feedback_update == NULL)
    {
        return;
    }
		static fp32 speed_fliter_1 = 0.0f;
    static fp32 speed_fliter_2 = 0.0f;
    static fp32 speed_fliter_3 = 0.0f;
		static fp32 speed_fliter_4 = 0.0f;
    static fp32 speed_fliter_5 = 0.0f;
    static fp32 speed_fliter_6 = 0.0f;
		static const fp32 fliter_num[3] = {1.725709860247969f, -0.75594777109163436f, 0.030237910843665373f};	
    
    //飞镖数据更新
		
		Missle_control.key_1 =	BUTTEN_TRIG_PIN_L;//bottom
		Missle_control.key_2 =	BUTTEN_TRIG_PIN_R;//top-R
		Missle_control.key_3 =	BUTTEN_TRIG_PIN_R1;//top-L
		feedback_update->motor_6020.relative_angle = motor_ecd_to_angle_change(feedback_update->motor_6020.gimbal_motor_measure->ecd,feedback_update->motor_6020.offset_ecd);
		//二阶低通滤波
    speed_fliter_1 = speed_fliter_2;
    speed_fliter_2 = speed_fliter_3;
    speed_fliter_3 = speed_fliter_2 * fliter_num[0] + speed_fliter_1 * fliter_num[1] + (Missle_control.motor_2006_measure_1->speed_rpm * MOTOR_RPM_TO_SPEED) * fliter_num[2];
    Missle_control.motor_2006_1_speed = speed_fliter_3;		
		//二阶低通滤波
		speed_fliter_4 = speed_fliter_5;
    speed_fliter_5 = speed_fliter_6;
    speed_fliter_6 = speed_fliter_5 * fliter_num[0] + speed_fliter_4 * fliter_num[1] + (Missle_control.motor_2006_measure_2->speed_rpm * MOTOR_RPM_TO_SPEED) * fliter_num[2];
    Missle_control.motor_2006_2_speed = speed_fliter_6;	

			//电机1圈数重置， 因为输出轴旋转一圈， 电机轴旋转 36圈，将电机轴数据处理成输出轴数据，用于控制输出轴角度
    if (Missle_control.motor_2006_measure_1->ecd - Missle_control.motor_2006_measure_1->last_ecd > HALF_ECD_RANGE)
    {
        Missle_control.ecd_2006_1_count--;
    }
    else if (Missle_control.motor_2006_measure_1->ecd - Missle_control.motor_2006_measure_1->last_ecd < -HALF_ECD_RANGE)
    {
        Missle_control.ecd_2006_1_count++;
    }

//    if (Missle_control.ecd_2006_1_count == FULL_COUNT)
//    {
//        Missle_control.ecd_2006_1_count = -(FULL_COUNT - 1);
//    }
//    else if (Missle_control.ecd_2006_1_count == -FULL_COUNT)
//    {
//        Missle_control.ecd_2006_1_count = FULL_COUNT - 1;
//    }
			//电机2圈数重置， 因为输出轴旋转一圈， 电机轴旋转 36圈，将电机轴数据处理成输出轴数据，用于控制输出轴角度
    if (Missle_control.motor_2006_measure_2->ecd - Missle_control.motor_2006_measure_2->last_ecd > HALF_ECD_RANGE)
    {
        Missle_control.ecd_2006_2_count--;
    }
    else if (Missle_control.motor_2006_measure_2->ecd - Missle_control.motor_2006_measure_2->last_ecd < -HALF_ECD_RANGE)
    {
        Missle_control.ecd_2006_2_count++;
    }

//    if (Missle_control.ecd_2006_2_count == FULL_COUNT)
//    {
//        Missle_control.ecd_2006_2_count = -(FULL_COUNT - 1);
//    }
//    else if (Missle_control.ecd_2006_2_count == -FULL_COUNT)
//    {
//        Missle_control.ecd_2006_2_count = FULL_COUNT - 1;
//    }
		Missle_control.L_3508.ecd = Missle_control.L_3508.motor_measure->ecd;
		Missle_control.R_3508.ecd = Missle_control.R_3508.motor_measure->ecd;
		Missle_control.L_3508.last_ecd = Missle_control.L_3508.motor_measure->last_ecd;
		Missle_control.R_3508.last_ecd = Missle_control.R_3508.motor_measure->last_ecd;
		calculate_motor3508_total_angle(&Missle_control.L_3508);
		calculate_motor3508_total_angle(&Missle_control.R_3508);
}
static void missile_control_loop(missile_control_t *control) 
{
		if (control->currentState == INITIALIZE)								
		{
//			  SysTick_Init();
//        control->motor_6020.given_current = 1;
				control->R_3508.speed_set = 0.0f;
				control->L_3508.speed_set = 0.0f;
				control->motor_2006_1_speed_set = 0;
				control->motor_2006_2_speed_set = 0;
			  control->ecd_2006_2_count = COUNT_2006;
			  control->L_3508.round_cnt = 0;
			  control->R_3508.round_cnt = 0;
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, TRIGGER_UP);//trigger舵机 
//        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, PUSH_DOWN);//trigger舵机 
    }
		else if (control->currentState == STRENGTH)								
		{
//					  control->motor_2006_1_speed_set = Missle_control.shoot_rc->rc.ch[3] * 0.05;
				control->motor_6020.relative_angle_set = 2.09;
		}
		else if (control->currentState == STRENGTH_STOP)								
		{
					  control->motor_2006_1_speed_set = 0;
		}
		else if (control->currentState == SLIDE_PUSH)								
		{
			
			
//			  if(control->ecd_2006_2_count == 10)
//			 {
//				 control->motor_2006_1_speed_set = 0;
//				control->motor_2006_2_speed_set = 0;
//			 }
//			if(control->L_3508.round_cnt == 10)
//			 {
//				 control->R_3508.speed_set = -500.0f;
//				control->L_3508.speed_set = 500.0f;	
//			 }
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, PUSH_UP);
			  control->R_3508.speed_set = -SPEED_3508;
				control->L_3508.speed_set = SPEED_3508;	
        
			
    }
		else if (control->currentState == CHECK_POSITION)								
		{
	
        control->R_3508.speed_set = -SPEED_3508;
				control->L_3508.speed_set = SPEED_3508;	
				control->motor_6020.relative_angle_set = 1;
				
			 
    }
		else if (control->currentState == SLIDE_MAKE_WAY)								
		{
			  
			  control->R_3508.speed_set = SPEED_3508;
				control->L_3508.speed_set = -SPEED_3508;	
    }
		
		else if (control->currentState == SLIDE_CHECK_MAKE_WAY)								
		{
			 if (Missle_control.key_2  ) //微动开关判断
						{
                control->L_3508.speed_set = 0.0f;
				        control->L_3508.round_cnt = 0;
            }
			 else if (Missle_control.key_3  ) //微动开关判断
						{
                control->R_3508.speed_set = 0.0f;
								control->R_3508.round_cnt = 0;

            }
			 
			
    }
		else if (control->currentState == SLIDE_LIMIT)								
		{
			  control->R_3508.speed_set = -SPEED_3508;
				control->L_3508.speed_set = SPEED_3508;	
			
    }
		else if (control->currentState == LAUNCH_PREPARE)								
		{
			        //			 //if(control->L_3508.total_ecd<=ERROR_ENC_3508 && control->L_3508.total_ecd>=-ERROR_ENC_3508 )
			
			if(control->L_3508.round_cnt == -COUNT_3508)
			 {
				 control->L_3508.speed_set = 0.0f;
				 CHECK_3508_L	= 1;			 
			 }
			 //if(control->R_3508.total_ecd<=ERROR_ENC_3508 && control->R_3508.total_ecd>=-ERROR_ENC_3508)
			 if(control->R_3508.round_cnt == COUNT_3508)
			 {
				 control->R_3508.speed_set = -0.0f;
				 CHECK_3508_R	= 1;
			 }
			 if(CHECK_3508_R && CHECK_3508_L)
			 {
				 CHECK3508 = 1;
			 }
//			  control->R_3508.speed_set = 0.0f;
//				control->L_3508.speed_set = -0.0f;	
			  control->motor_6020.relative_angle_set = 1;
			if(switch_is_mid(Missle_control.shoot_rc->rc.s[1]))	
				{
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, TRIGGER_DOWN);//trigger舵机 
							  control->motor_6020.relative_angle_set = 1;

			// __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, 2300);/kandao舵机 
  
				}
			}
		else if (control->currentState == LAUNCH_COMPLETE)								
		{
			  control->motor_6020.relative_angle_set = 1;
        
			
    }
		else if (control->currentState == AGAIN_INITIALIZE)								
		{																
	      //__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, 1000);//舵机打开   
			  //__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, -7000);
//			  SysTick_Init();
//        control->motor_6020.given_current = 1;
//				control->R_3508.speed_set = 0.0f;
//				control->L_3508.speed_set = 0.0f;
//			  control->motor_6020.relative_angle_set = 1;
				control->motor_2006_1_speed_set = 0;
				control->motor_2006_2_speed_set = 0;
			  control->ecd_2006_2_count = COUNT_2006;
			  control->motor_6020.relative_angle_set = 1 + 2.09 * TIME ;
				CHECK_3508_R = 0;
				CHECK_3508_L = 0;
			  CHECK3508 = 0;
			  CHECKSLIDEMAKEWAY = 0;
//				control->L_3508.round_cnt = 0;
//			  control->R_3508.round_cnt = 0;

				
			
    }
		else if (control->currentState == AGAIN_SLIDE_PUSH)								
		{
			  
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, PUSH_UP);
			  __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, TRIGGER_UP);//trigger back
			  control->R_3508.speed_set = -SPEED_3508;
				control->L_3508.speed_set = SPEED_3508;	
			  control->motor_6020.relative_angle_set = 1 + 2.09 * TIME ;
			  LOADING = 1;
			  LAUNCHCOMPLETE = 1;//reset trigger judgement
        
			
    }
		else if (control->currentState == AGAIN_CHECK_POSITION)								
		{
	
        control->R_3508.speed_set = -SPEED_3508;
				control->L_3508.speed_set = SPEED_3508;	
//				control->motor_6020.relative_angle_set = 1;
				control->motor_2006_1_speed_set = 0;
			 if (!Missle_control.key_1 ) //微动开关判断
			{
           control->R_3508.speed_set = SPEED_3508;
				   control->L_3508.speed_set = -SPEED_3508;	
      }
			
    }
		else if (control->currentState == AGAIN_SLIDE_MAKE_WAY)								
		{
			    if (Missle_control.key_2  ) //微动开关判断
						{
                control->L_3508.speed_set = 0.0f;
				        control->L_3508.round_cnt = 0;
            }
			 else if (Missle_control.key_3  ) //微动开关判断
						{
                control->R_3508.speed_set = 0.0f;
				        control->R_3508.round_cnt = 0;
            }
			
//			  control->R_3508.speed_set = 500.0f;
//				control->L_3508.speed_set = -500.0f;	
//			  control->motor_6020.relative_angle_set = 0.6+0.55*TIME ;
//			  TIME = TIME + 1;
						
//			//if(control->L_3508.total_ecd<=ERROR_ENC_3508 && control->L_3508.total_ecd>=-ERROR_ENC_3508 )
//			if(control->L_3508.round_cnt==0)
//			 {
//				 control->L_3508.speed_set = 0.0f;
//				 CHECK_3508_L	= 1;			 
//			 }
//			 //if(control->R_3508.total_ecd<=ERROR_ENC_3508 && control->R_3508.total_ecd>=-ERROR_ENC_3508)
//			 if(control->R_3508.round_cnt==0)
//			 {
//				 control->R_3508.speed_set = -0.0f;
//				 CHECK_3508_R	= 1;
//			 }
//			 if(CHECK_3508_R && CHECK_3508_L)
//			 {
//				 CHECK3508 = 1;
//			 }
    }
		else if (control->currentState == AGAIN_SLIDE_LIMIT)								
		{
//        control->motor_6020.relative_angle_set = 2.12+2.04*TIME;//0.6+0.55*TIME ;
			  if (TIME == 0)
				{
            control->motor_6020.relative_angle_set = 2.09;//0.6+0.55*TIME ;                        kuai 08 man 09
					// left + right -        0.02
			      control->motor_2006_2_speed_set = - SPEED_2006;
				}
        else if (TIME == 1)
				{
			      control->motor_6020.relative_angle_set = 2.12	+2.02;//0.6+0.55*TIME ;                   man 09
			      control->motor_2006_2_speed_set = - SPEED_2006;
				}
        else if (TIME == 2)
				{
            control->motor_6020.relative_angle_set = 2.11+2.04+2.11;//0.6+0.55*TIME ;                man 13
			      control->motor_2006_2_speed_set = - SPEED_2006;
				}
				TIME = TIME + 1;
			  control->R_3508.speed_set = 0.0f;
				control->L_3508.speed_set = -0.0f;
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, PUSH_DOWN);
//			  AGAINCHECKLIMIT = 1;
			
    }
		else if(control->currentState == AGAIN_BACK)
		{
			if(control->ecd_2006_2_count == 0)
			 {
				 control->motor_2006_2_speed_set = 0;
				  AGAINCHECKLIMIT = 1;
			 }
		}
		else if (control->currentState == AGAIN_LOADING)								
		{   
			  		
			  control->R_3508.speed_set = 0.0f;
				control->L_3508.speed_set = -0.0f;	
//			 control->motor_6020.relative_angle_set = 1;
			  LOADING = 0;
			
    }
		else if (control->currentState == AGAIN_PREPARING)	
		{
			control->motor_2006_2_speed_set = SPEED_2006;
		}
		else if (control->currentState == AGAIN_LAUNCH_PREPARE)								
		{
			if(control->ecd_2006_2_count == COUNT_2006)
			 {
				 control->motor_2006_2_speed_set = 0;
				 CHECK2006BACK = 0;
			 }	
			}
		else if (control->currentState == AGAIN_3508_BACK)	
		{
			  control->R_3508.speed_set = -SPEED_3508;
				control->L_3508.speed_set = SPEED_3508;	
		}
		else if(control->currentState == AGAIN_LAUNCH_PREPARED)
		{
			 			if(control->L_3508.round_cnt == -COUNT_3508)
			 {
				 control->L_3508.speed_set = 0.0f;
				 CHECK_3508_L	= 1;			 
			 }
			 //if(control->R_3508.total_ecd<=ERROR_ENC_3508 && control->R_3508.total_ecd>=-ERROR_ENC_3508)
			 if(control->R_3508.round_cnt == COUNT_3508)
			 {
				 control->R_3508.speed_set = -0.0f;
				 CHECK_3508_R	= 1;
			 }
			 if(CHECK_3508_R && CHECK_3508_L)
			 {
				 CHECK3508 = 1;
			 }

			  control->motor_6020.relative_angle_set = 1 + 2.09 * TIME ;
			__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, PUSH_UP);
			if(switch_is_mid(Missle_control.shoot_rc->rc.s[1]))	
				{
        __HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, TRIGGER_DOWN);//trigger舵机 
				LAUNCHCOMPLETE = 0;
				CHECK_3508_R = 0;
				CHECK_3508_L = 0;
				CHECK3508 = 0;
				AGAINCHECKLIMIT = 0;
				LOADING =1;
				CHECK2006BACK = 1;
		}
	}
		
		//右3508pid计算
		PID_calc(&control->R_3508_pid, control->R_3508.motor_measure->speed_rpm, control->R_3508.speed_set);
		control->R_3508.give_current = (int16_t)(control->R_3508_pid.out);
		//左3508pid计算
		PID_calc(&control->L_3508_pid, control->L_3508.motor_measure->speed_rpm, control->L_3508.speed_set);
		control->L_3508.give_current = (int16_t)(control->L_3508_pid.out);
		//2006_1pid计算
		PID_calc(&control->motor_2006_1_speed_pid, control->motor_2006_1_speed, control->motor_2006_1_speed_set);
    control->given_1_current = (int16_t)(control->motor_2006_1_speed_pid.out);
		//2006_2pid计算
	  PID_calc(&control->motor_2006_2_speed_pid, control->motor_2006_2_speed, control->motor_2006_2_speed_set);
    control->given_2_current = (int16_t)(control->motor_2006_2_speed_pid.out);
		//6020pid计算
		control->motor_6020.motor_gyro_set = gimbal_PID_calc(&control->motor_6020.gimbal_motor_relative_angle_pid, control->motor_6020.relative_angle, control->motor_6020.relative_angle_set, control->motor_6020.motor_gyro);
		control->motor_6020.current_set = PID_calc(&control->motor_6020.gimbal_motor_gyro_pid, control->motor_6020.motor_gyro, control->motor_6020.motor_gyro_set);
		control->motor_6020.given_current = (int16_t)(control->motor_6020.current_set);
}
static void missile_state_transition(missile_control_t *machine) 
{
    switch (machine->currentState) {
        case INITIALIZE:// 执行舵机控制撒播器打开操作
            
            if(switch_is_up(Missle_control.shoot_rc->rc.s[1]))		
				{
            machine->currentState = STRENGTH;
				}
            else if(switch_is_mid(Missle_control.shoot_rc->rc.s[0]))		
				{
            machine->currentState = SLIDE_PUSH;
				}
            break;
				case STRENGTH:
            if(switch_is_mid(Missle_control.shoot_rc->rc.s[0]) && switch_is_mid(Missle_control.shoot_rc->rc.s[1]))		
				{
            machine->currentState = STRENGTH_STOP;
				}
				case STRENGTH_STOP:
            if(switch_is_mid(Missle_control.shoot_rc->rc.s[0]) && switch_is_down(Missle_control.shoot_rc->rc.s[1]))		
				{
            machine->currentState = SLIDE_PUSH;
				}
            break;
        case SLIDE_PUSH:// 推动滑台推动已装载第一发镞体的发射滑台沿发射轨道向撒播器运动-3508正转
            
            machine->isSpringLoaded = 1; // 皮筋被拉长蓄力
						machine->currentState = CHECK_POSITION;
            break;
				
        case CHECK_POSITION: // 判断是否到达指定位置

            if (!Missle_control.key_1 ) //微动开关判断
						{
                machine->currentState = SLIDE_MAKE_WAY;
            }
            break;
						
        case SLIDE_MAKE_WAY: // 推动滑台向前给发射轨道让位-3508反转
					   
                machine->currentState = SLIDE_CHECK_MAKE_WAY;
            
//             if (CHECK3508 == 1)
//						{
//                machine->currentState = SLIDE_LIMIT;
//						}
            break;
				case SLIDE_CHECK_MAKE_WAY:
					  if (Missle_control.key_2 && Missle_control.key_3  ) //微动开关判断
						{
                machine->currentState = SLIDE_LIMIT;
            }
						break;
        case SLIDE_LIMIT:// 推动滑台向前撞到同步限位
            

            machine->currentState = LAUNCH_PREPARE;
            break;
        case LAUNCH_PREPARE:
            // 舵机控制撒播器打开，发射滑台在皮筋作用下发射	
				    if(switch_is_mid(Missle_control.shoot_rc->rc.s[0]))		
				{
					     if(switch_is_mid(Missle_control.shoot_rc->rc.s[1]))	
               {
							    machine->currentState = LAUNCH_COMPLETE;
							    break;
						   }		
					  
				}
            
        case LAUNCH_COMPLETE:
            if(switch_is_up(Missle_control.shoot_rc->rc.s[1]))		
				{
            machine->currentState = AGAIN_INITIALIZE;
				}
            break;
				
				
				case AGAIN_INITIALIZE:// 执行舵机控制撒播器打开操作
            if(switch_is_up(Missle_control.shoot_rc->rc.s[1]))
               {
							    machine->currentState = AGAIN_SLIDE_PUSH;
						   }	
            
            break;
        case AGAIN_SLIDE_PUSH:// The next push
            
            machine->isSpringLoaded = 1; // 皮筋被拉长蓄力
						machine->currentState = AGAIN_CHECK_POSITION;
            break;
        case AGAIN_CHECK_POSITION: // 判断是否到达指定位置

            if (!Missle_control.key_1 ) //微动开关判断
						{
                // 到达指定位置，舵机控制撒播器闭合
							//__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, 2300);//舵机闭合
							
                machine->currentState = AGAIN_SLIDE_MAKE_WAY;
            }

            break;
        case AGAIN_SLIDE_MAKE_WAY: // 推动滑台向前给发射轨道让位-3508反转
					  if (Missle_control.key_2 && Missle_control.key_3  ) //微动开关判断
						{
                machine->currentState = AGAIN_SLIDE_LIMIT;
            }
            
            break;
				case AGAIN_SLIDE_CHECK_MAKE_WAY:
					  if (Missle_control.key_2 && Missle_control.key_1  ) //微动开关判断
						{
                machine->currentState = AGAIN_SLIDE_LIMIT;
            }
						break;
        case AGAIN_SLIDE_LIMIT:// 推动滑台向前撞到同步限位
            
							machine->currentState = AGAIN_BACK;
						
            break;

				case AGAIN_BACK:
					  if(AGAINCHECKLIMIT == 1)
						{
							machine->currentState = AGAIN_LOADING;
						}
				    break;
				case AGAIN_LOADING:
					     if(LOADING == 0)	
               {
							    machine->currentState = AGAIN_PREPARING;
							   
						   }				
               else	
							 {
								 machine->currentState = AGAIN_LOADING;			 
              
							 }
//            user_delay_ms(5000);
           
            break;
				case AGAIN_PREPARING:
					     machine->currentState = AGAIN_LAUNCH_PREPARE;
            break;
				case AGAIN_LAUNCH_PREPARE:
               if(CHECK2006BACK == 0)
               {
							    machine->currentState = AGAIN_3508_BACK ;
						   }	
							 else	
							 {
								 machine->currentState = AGAIN_LAUNCH_PREPARE;			 
              
							 }
							 break; 
				case AGAIN_3508_BACK:
							  machine->currentState = AGAIN_LAUNCH_PREPARED ;
        case AGAIN_LAUNCH_PREPARED:
            // 舵机控制撒播器打开，发射滑台在皮筋作用下发射		
				       if(LAUNCHCOMPLETE == 0)
               {
							    machine->currentState = AGAIN_LAUNCH_COMPLETE;
						   }	
							 else	
							 {
								 machine->currentState = AGAIN_LAUNCH_PREPARED;			 
              
							 }
							 break;
				case AGAIN_LAUNCH_COMPLETE:
            if(switch_is_mid(Missle_control.shoot_rc->rc.s[1]))		
				{
            machine->currentState = AGAIN_INITIALIZE;
				}
							
            break;
    }
}

/**
  * @brief          missile cali data, set motor offset encode, max and min relative angle
  * @param[in]      yaw_offse:yaw middle place encode
  * @param[in]      pitch_offset:pitch place encode
  * @param[in]      max_yaw:yaw max relative angle
  * @param[in]      min_yaw:yaw min relative angle
  * @param[in]      max_yaw:pitch max relative angle
  * @param[in]      min_yaw:pitch min relative angle
  * @retval         none
  */
/**
  * @brief          云台校准设置，将校准的云台中值以及最小最大机械相对角度
  * @param[in]      yaw_offse:yaw 中值
  * @param[in]      pitch_offset:pitch 中值
  * @param[in]      max_yaw:max_yaw:yaw 最大相对角度
  * @param[in]      min_yaw:yaw 最小相对角度
  * @param[in]      max_yaw:pitch 最大相对角度
  * @param[in]      min_yaw:pitch 最小相对角度
  * @retval         返回空
  * @waring         这个函数使用到gimbal_control 静态变量导致函数不适用以上通用指针复用
  */
void set_cali_gimbal_hook(const uint16_t yaw_offset, const uint16_t pitch_offset, const fp32 max_yaw, const fp32 min_yaw, const fp32 max_pitch, const fp32 min_pitch)
{
    gimbal_control.gimbal_yaw_motor.offset_ecd = yaw_offset;
    gimbal_control.gimbal_yaw_motor.max_relative_angle = max_yaw;
    gimbal_control.gimbal_yaw_motor.min_relative_angle = min_yaw;

    gimbal_control.gimbal_pitch_motor.offset_ecd = pitch_offset;
    gimbal_control.gimbal_pitch_motor.max_relative_angle = max_pitch;
    gimbal_control.gimbal_pitch_motor.min_relative_angle = min_pitch;
}


/**
  * @brief          missile cali calculate, return motor offset encode, max and min relative angle
  * @param[out]     yaw_offse:yaw middle place encode
  * @param[out]     pitch_offset:pitch place encode
  * @param[out]     max_yaw:yaw max relative angle
  * @param[out]     min_yaw:yaw min relative angle
  * @param[out]     max_yaw:pitch max relative angle
  * @param[out]     min_yaw:pitch min relative angle
  * @retval         none
  */
/**
  * @brief          云台校准计算，将校准记录的中值,最大 最小值返回
  * @param[out]     yaw 中值 指针
  * @param[out]     pitch 中值 指针
  * @param[out]     yaw 最大相对角度 指针
  * @param[out]     yaw 最小相对角度 指针
  * @param[out]     pitch 最大相对角度 指针
  * @param[out]     pitch 最小相对角度 指针
  * @retval         返回1 代表成功校准完毕， 返回0 代表未校准完
  * @waring         这个函数使用到gimbal_control 静态变量导致函数不适用以上通用指针复用
  */
bool_t cmd_cali_gimbal_hook(uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch)
{
    if (gimbal_control.gimbal_cali.step == 0)
    {
        gimbal_control.gimbal_cali.step             = GIMBAL_CALI_START_STEP;
        //保存进入时候的数据，作为起始数据，来判断最大，最小值
        gimbal_control.gimbal_cali.max_pitch        = gimbal_control.gimbal_pitch_motor.absolute_angle;
        gimbal_control.gimbal_cali.max_pitch_ecd    = gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd;
        gimbal_control.gimbal_cali.max_yaw          = gimbal_control.gimbal_yaw_motor.absolute_angle;
        gimbal_control.gimbal_cali.max_yaw_ecd      = gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd;
        gimbal_control.gimbal_cali.min_pitch        = gimbal_control.gimbal_pitch_motor.absolute_angle;
        gimbal_control.gimbal_cali.min_pitch_ecd    = gimbal_control.gimbal_pitch_motor.gimbal_motor_measure->ecd;
        gimbal_control.gimbal_cali.min_yaw          = gimbal_control.gimbal_yaw_motor.absolute_angle;
        gimbal_control.gimbal_cali.min_yaw_ecd      = gimbal_control.gimbal_yaw_motor.gimbal_motor_measure->ecd;
        return 0;
    }
    else if (gimbal_control.gimbal_cali.step == GIMBAL_CALI_END_STEP)
    {
        calc_gimbal_cali(&gimbal_control.gimbal_cali, yaw_offset, pitch_offset, max_yaw, min_yaw, max_pitch, min_pitch);
        (*max_yaw) -= GIMBAL_CALI_REDUNDANT_ANGLE;
        (*min_yaw) += GIMBAL_CALI_REDUNDANT_ANGLE;
        (*max_pitch) -= GIMBAL_CALI_REDUNDANT_ANGLE;
        (*min_pitch) += GIMBAL_CALI_REDUNDANT_ANGLE;
        gimbal_control.gimbal_yaw_motor.offset_ecd              = *yaw_offset;
        gimbal_control.gimbal_yaw_motor.max_relative_angle      = *max_yaw;
        gimbal_control.gimbal_yaw_motor.min_relative_angle      = *min_yaw;
        gimbal_control.gimbal_pitch_motor.offset_ecd            = *pitch_offset;
        gimbal_control.gimbal_pitch_motor.max_relative_angle    = *max_pitch;
        gimbal_control.gimbal_pitch_motor.min_relative_angle    = *min_pitch;
        gimbal_control.gimbal_cali.step = 0;
        return 1;
    }
    else
    {
        return 0;
    }
}

/**
  * @brief          calc motor offset encode, max and min relative angle
  * @param[out]     yaw_offse:yaw middle place encode
  * @param[out]     pitch_offset:pitch place encode
  * @param[out]     max_yaw:yaw max relative angle
  * @param[out]     min_yaw:yaw min relative angle
  * @param[out]     max_yaw:pitch max relative angle
  * @param[out]     min_yaw:pitch min relative angle
  * @retval         none
  */
/**
  * @brief          云台校准计算，将校准记录的中值,最大 最小值
  * @param[out]     yaw 中值 指针
  * @param[out]     pitch 中值 指针
  * @param[out]     yaw 最大相对角度 指针
  * @param[out]     yaw 最小相对角度 指针
  * @param[out]     pitch 最大相对角度 指针
  * @param[out]     pitch 最小相对角度 指针
  * @retval         none
  */
static void calc_gimbal_cali(const gimbal_step_cali_t *gimbal_cali, uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch)
{
    if (gimbal_cali == NULL || yaw_offset == NULL || pitch_offset == NULL || max_yaw == NULL || min_yaw == NULL || max_pitch == NULL || min_pitch == NULL)
    {
        return;
    }

    int16_t temp_max_ecd = 0, temp_min_ecd = 0, temp_ecd = 0;

#if YAW_TURN
    temp_ecd = gimbal_cali->min_yaw_ecd - gimbal_cali->max_yaw_ecd;

    if (temp_ecd < 0)
    {
        temp_ecd += ecd_range;
    }
    temp_ecd = gimbal_cali->max_yaw_ecd + (temp_ecd / 2);

    ecd_format(temp_ecd);
    *yaw_offset = temp_ecd;
    *max_yaw = -motor_ecd_to_angle_change(gimbal_cali->max_yaw_ecd, *yaw_offset);
    *min_yaw = -motor_ecd_to_angle_change(gimbal_cali->min_yaw_ecd, *yaw_offset);

#else

    temp_ecd = gimbal_cali->max_yaw_ecd - gimbal_cali->min_yaw_ecd;

    if (temp_ecd < 0)
    {
        temp_ecd += ECD_RANGE;
    }
    temp_ecd = gimbal_cali->max_yaw_ecd - (temp_ecd / 2);
    
    ecd_format(temp_ecd);
    *yaw_offset = temp_ecd;
    *max_yaw = motor_ecd_to_angle_change(gimbal_cali->max_yaw_ecd, *yaw_offset);
    *min_yaw = motor_ecd_to_angle_change(gimbal_cali->min_yaw_ecd, *yaw_offset);

#endif

#if PITCH_TURN

    temp_ecd = (int16_t)(gimbal_cali->max_pitch / MOTOR_ECD_TO_RAD);
    temp_max_ecd = gimbal_cali->max_pitch_ecd + temp_ecd;
    temp_ecd = (int16_t)(gimbal_cali->min_pitch / MOTOR_ECD_TO_RAD);
    temp_min_ecd = gimbal_cali->min_pitch_ecd + temp_ecd;

    ecd_format(temp_max_ecd);
    ecd_format(temp_min_ecd);

    temp_ecd = temp_max_ecd - temp_min_ecd;

    if (temp_ecd > HALF_ECD_RANGE)
    {
        temp_ecd -= ECD_RANGE;
    }
    else if (temp_ecd < -HALF_ECD_RANGE)
    {
        temp_ecd += ECD_RANGE;
    }

    if (temp_max_ecd > temp_min_ecd)
    {
        temp_min_ecd += ECD_RANGE;
    }

    temp_ecd = temp_max_ecd - temp_ecd / 2;

    ecd_format(temp_ecd);

    *pitch_offset = temp_ecd;

    *max_pitch = -motor_ecd_to_angle_change(gimbal_cali->max_pitch_ecd, *pitch_offset);
    *min_pitch = -motor_ecd_to_angle_change(gimbal_cali->min_pitch_ecd, *pitch_offset);

#else
    temp_ecd = (int16_t)(gimbal_cali->max_pitch / MOTOR_ECD_TO_RAD);
    temp_max_ecd = gimbal_cali->max_pitch_ecd - temp_ecd;
    temp_ecd = (int16_t)(gimbal_cali->min_pitch / MOTOR_ECD_TO_RAD);
    temp_min_ecd = gimbal_cali->min_pitch_ecd - temp_ecd;

    ecd_format(temp_max_ecd);
    ecd_format(temp_min_ecd);

    temp_ecd = temp_max_ecd - temp_min_ecd;

    if (temp_ecd > HALF_ECD_RANGE)
    {
        temp_ecd -= ECD_RANGE;
    }
    else if (temp_ecd < -HALF_ECD_RANGE)
    {
        temp_ecd += ECD_RANGE;
    }

    temp_ecd = temp_max_ecd - temp_ecd / 2;

    ecd_format(temp_ecd);

    *pitch_offset = temp_ecd;

    *max_pitch = motor_ecd_to_angle_change(gimbal_cali->max_pitch_ecd, *pitch_offset);
    *min_pitch = motor_ecd_to_angle_change(gimbal_cali->min_pitch_ecd, *pitch_offset);
#endif
}

/**
  * @brief          return yaw motor data point
  * @param[in]      none
  * @retval         yaw motor data point
  */
/**
  * @brief          返回yaw 电机数据指针
  * @param[in]      none
  * @retval         yaw电机指针
  */
const gimbal_motor_t *get_yaw_motor_point(void)
{
    return &gimbal_control.gimbal_yaw_motor;
}

/**
  * @brief          return pitch motor data point
  * @param[in]      none
  * @retval         pitch motor data point
  */
/**
  * @brief          返回pitch 电机数据指针
  * @param[in]      none
  * @retval         pitch
  */
const gimbal_motor_t *get_pitch_motor_point(void)
{
    return &gimbal_control.gimbal_pitch_motor;
}

/**
  * @brief          "gimbal_control" valiable initialization, include pid initialization, remote control data point initialization, missile motors
  *                 data point initialization, and gyro sensor angle point initialization.
  * @param[out]     init: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
  * @param[out]     init:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_init(gimbal_control_t *init)
{

//    static const fp32 Pitch_speed_pid[3] = {PITCH_SPEED_PID_KP, PITCH_SPEED_PID_KI, PITCH_SPEED_PID_KD};
//    static const fp32 Yaw_speed_pid[3] = {YAW_SPEED_PID_KP, YAW_SPEED_PID_KI, YAW_SPEED_PID_KD};
//		static const fp32 Yaw_speed_AUTO_pid[3] = {YAW_SPEED_AUTO_PID_KP, YAW_SPEED_AUTO_PID_KI, YAW_SPEED_AUTO_PID_KD};
//		static const fp32 Pitch_speed_AUTO_pid[3] = {PITCH_SPEED_AUTO_PID_KP, PITCH_SPEED_AUTO_PID_KI, PITCH_SPEED_AUTO_PID_KD};
//    //电机数据指针获取
//    init->gimbal_yaw_motor.gimbal_motor_measure = get_yaw_gimbal_motor_measure_point();
//    init->gimbal_pitch_motor.gimbal_motor_measure = get_pitch_gimbal_motor_measure_point();
//    //陀螺仪数据指针获取
//    init->gimbal_INT_angle_point = get_INS_angle_point();
//    init->gimbal_INT_gyro_point = get_gyro_data_point();
//    //遥控器数据指针获取
//    init->gimbal_rc_ctrl = get_remote_control_point();
//		//自瞄数据获取
//		init->gimbal_AUTO_ctrl = get_AUTO_control_point();
//    //初始化电机模式
//    init->gimbal_yaw_motor.gimbal_motor_mode = init->gimbal_yaw_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_RAW;
//    init->gimbal_pitch_motor.gimbal_motor_mode = init->gimbal_pitch_motor.last_gimbal_motor_mode = GIMBAL_MOTOR_RAW;
//    //初始化yaw电机pid
//    gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_absolute_angle_pid, YAW_GYRO_ABSOLUTE_PID_MAX_OUT, YAW_GYRO_ABSOLUTE_PID_MAX_IOUT, YAW_GYRO_ABSOLUTE_PID_KP, YAW_GYRO_ABSOLUTE_PID_KI, YAW_GYRO_ABSOLUTE_PID_KD);
//    gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_relative_angle_pid, YAW_ENCODE_RELATIVE_PID_MAX_OUT, YAW_ENCODE_RELATIVE_PID_MAX_IOUT, YAW_ENCODE_RELATIVE_PID_KP, YAW_ENCODE_RELATIVE_PID_KI, YAW_ENCODE_RELATIVE_PID_KD);
//    gimbal_PID_init(&init->gimbal_yaw_motor.gimbal_motor_auto_angle_pid, YAW_AUTO_ABSOLUTE_PID_MAX_OUT, YAW_AUTO_ABSOLUTE_PID_MAX_IOUT, YAW_AUTO_ABSOLUTE_PID_KP, YAW_AUTO_ABSOLUTE_PID_KI, YAW_AUTO_ABSOLUTE_PID_KD);
//		PID_init(&init->gimbal_yaw_motor.gimbal_motor_gyro_pid, PID_POSITION, Yaw_speed_pid, YAW_SPEED_PID_MAX_OUT, YAW_SPEED_PID_MAX_IOUT);
//		PID_init(&init->gimbal_yaw_motor.gimbal_motor_AUTO_gyro_pid, PID_POSITION, Yaw_speed_AUTO_pid, YAW_SPEED_AUTO_PID_MAX_OUT, YAW_SPEED_AUTO_PID_MAX_IOUT);
//    //初始化pitch电机pid
//    gimbal_PID_init(&init->gimbal_pitch_motor.gimbal_motor_absolute_angle_pid, PITCH_GYRO_ABSOLUTE_PID_MAX_OUT, PITCH_GYRO_ABSOLUTE_PID_MAX_IOUT, PITCH_GYRO_ABSOLUTE_PID_KP, PITCH_GYRO_ABSOLUTE_PID_KI, PITCH_GYRO_ABSOLUTE_PID_KD);
//		gimbal_PID_init(&init->gimbal_pitch_motor.gimbal_motor_relative_angle_pid, PITCH_ENCODE_RELATIVE_PID_MAX_OUT, PITCH_ENCODE_RELATIVE_PID_MAX_IOUT, PITCH_ENCODE_RELATIVE_PID_KP, PITCH_ENCODE_RELATIVE_PID_KI, PITCH_ENCODE_RELATIVE_PID_KD);
//    gimbal_PID_init(&init->gimbal_pitch_motor.gimbal_motor_auto_angle_pid, PITCH_AUTO_ABSOLUTE_PID_MAX_OUT, PITCH_AUTO_ABSOLUTE_PID_MAX_IOUT, PITCH_AUTO_ABSOLUTE_PID_KP, PITCH_AUTO_ABSOLUTE_PID_KI, PITCH_AUTO_ABSOLUTE_PID_KD);
//		PID_init(&init->gimbal_pitch_motor.gimbal_motor_gyro_pid, PID_POSITION, Pitch_speed_pid, PITCH_SPEED_PID_MAX_OUT, PITCH_SPEED_PID_MAX_IOUT);
//		PID_init(&init->gimbal_pitch_motor.gimbal_motor_AUTO_gyro_pid, PID_POSITION, Pitch_speed_AUTO_pid, PITCH_SPEED_AUTO_PID_MAX_OUT, PITCH_SPEED_AUTO_PID_MAX_IOUT);
//    //清除所有PID
//    gimbal_total_pid_clear(init);

//    gimbal_feedback_update(init);

//    init->gimbal_yaw_motor.absolute_angle_set = init->gimbal_yaw_motor.absolute_angle;
//    init->gimbal_yaw_motor.relative_angle_set = init->gimbal_yaw_motor.relative_angle;
//    init->gimbal_yaw_motor.motor_gyro_set = init->gimbal_yaw_motor.motor_gyro;


//    init->gimbal_pitch_motor.absolute_angle_set = init->gimbal_pitch_motor.absolute_angle;
//    init->gimbal_pitch_motor.relative_angle_set = init->gimbal_pitch_motor.relative_angle;
//    init->gimbal_pitch_motor.motor_gyro_set = init->gimbal_pitch_motor.motor_gyro;


}

/**
  * @brief          set missile control mode, mainly call 'gimbal_behaviour_mode_set' function
  * @param[out]     gimbal_set_mode: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          设置云台控制模式，主要在'gimbal_behaviour_mode_set'函数中改变
  * @param[out]     gimbal_set_mode:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_set_mode(gimbal_control_t *set_mode)
{
    if (set_mode == NULL)
    {
        return;
    }
    gimbal_behaviour_mode_set(set_mode);
}
/**
  * @brief          missile some measure data updata, such as motor enconde, euler angle, gyro
  * @param[out]     gimbal_feedback_update: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
  * @param[out]     gimbal_feedback_update:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_feedback_update(gimbal_control_t *feedback_update)
{
    if (feedback_update == NULL)
    {
        return;
    }
    //云台数据更新
		if((*(feedback_update->gimbal_INT_angle_point + 2)>0) && (*(feedback_update->gimbal_INT_angle_point + 2)<3.1415))			
    feedback_update->gimbal_pitch_motor.absolute_angle = (*(feedback_update->gimbal_INT_angle_point + 2)) - 3.1415;
		
		else
		feedback_update->gimbal_pitch_motor.absolute_angle = (*(feedback_update->gimbal_INT_angle_point + 2)) + 3.1415;	

#if PITCH_TURN
    feedback_update->gimbal_pitch_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd,
                                                                                          feedback_update->gimbal_pitch_motor.offset_ecd);
#else

    feedback_update->gimbal_pitch_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_pitch_motor.gimbal_motor_measure->ecd,
                                                                                          feedback_update->gimbal_pitch_motor.offset_ecd);
#endif

    feedback_update->gimbal_pitch_motor.motor_gyro = *(feedback_update->gimbal_INT_gyro_point + 2);
		
		

    feedback_update->gimbal_yaw_motor.absolute_angle = *(feedback_update->gimbal_INT_angle_point + INS_YAW_ADDRESS_OFFSET);//fan

#if YAW_TURN
    feedback_update->gimbal_yaw_motor.relative_angle = -motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd,
                                                                                        feedback_update->gimbal_yaw_motor.offset_ecd);
#else
		
    feedback_update->gimbal_yaw_motor.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd,
                                                                                        feedback_update->gimbal_yaw_motor.offset_ecd);//fan
#endif
    feedback_update->gimbal_yaw_motor.motor_gyro =-( arm_cos_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_Z_ADDRESS_OFFSET)) 
		- arm_sin_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (*(feedback_update->gimbal_INT_gyro_point + INS_GYRO_X_ADDRESS_OFFSET)));
		
		
    feedback_update->angle_yaw = rad_format(*(feedback_update->gimbal_INT_angle_point + INS_YAW_ADDRESS_OFFSET));
    feedback_update->angle_pitch = (*(feedback_update->gimbal_INT_angle_point + 2));
    feedback_update->angle_roll = *(feedback_update->gimbal_INT_angle_point + 1);  
												
		feedback_update->angle_speed_yaw = *(feedback_update->gimbal_INT_gyro_point + INS_YAW_ADDRESS_OFFSET);
		feedback_update->angle_speed_pitch =  *(feedback_update->gimbal_INT_gyro_point + 2);
		feedback_update->angle_speed_roll = *(feedback_update->gimbal_INT_gyro_point + 1);											
		
}

/**
  * @brief          calculate the relative angle between ecd and offset_ecd
  * @param[in]      ecd: motor now encode
  * @param[in]      offset_ecd: missile offset encode
  * @retval         relative angle, unit rad
  */
/**
  * @brief          计算ecd与offset_ecd之间的相对角度
  * @param[in]      ecd: 电机当前编码
  * @param[in]      offset_ecd: 电机中值编码
  * @retval         相对角度，单位rad
  */
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
{
    int32_t relative_ecd = ecd - offset_ecd;
    if (relative_ecd > HALF_ECD_RANGE)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if (relative_ecd < -HALF_ECD_RANGE)
    {
        relative_ecd += ECD_RANGE;
    }

    return relative_ecd * MOTOR_ECD_TO_RAD;
}



/**
  * @brief          missile control mode :GIMBAL_MOTOR_GYRO, use euler angle calculated by gyro sensor to control. 
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_absolute_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add)
{
    static fp32 bias_angle;
    static fp32 angle_set;
    if (gimbal_motor == NULL)
    {
        return;
    }
    //now angle error
    //当前控制误差角度
    bias_angle = rad_format(gimbal_motor->absolute_angle_set - gimbal_motor->absolute_angle);
    //relative angle + angle error + add_angle > max_relative angle
    //云台相对角度+ 误差角度 + 新增角度 如果大于 最大机械角度
    if (gimbal_motor->relative_angle + bias_angle + add > gimbal_motor->max_relative_angle)
    {
        //如果是往最大机械角度控制方向
        if (add > 0.0f)
        {
            //calculate max add_angle
            //计算出一个最大的添加角度，
            add = gimbal_motor->max_relative_angle - gimbal_motor->relative_angle - bias_angle;
        }
    }
    else if (gimbal_motor->relative_angle + bias_angle + add < gimbal_motor->min_relative_angle)
    {
        if (add < 0.0f)
        {
            add = gimbal_motor->min_relative_angle - gimbal_motor->relative_angle - bias_angle;
        }
    }
    angle_set = gimbal_motor->absolute_angle_set;
    gimbal_motor->absolute_angle_set = rad_format(angle_set + add);
}




/**
  * @brief          missile control mode :GIMBAL_MOTOR_ENCONDE, use the encode relative angle  to control. 
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_relative_angle_limit(gimbal_motor_t *gimbal_motor, fp32 add)
{
    if (gimbal_motor == NULL)
    {
        return;
    }
    gimbal_motor->relative_angle_set += add;
    //是否超过最大 最小值
    if (gimbal_motor->relative_angle_set > gimbal_motor->max_relative_angle)
    {
        gimbal_motor->relative_angle_set = gimbal_motor->max_relative_angle;
    }
    else if (gimbal_motor->relative_angle_set < gimbal_motor->min_relative_angle)
    {
        gimbal_motor->relative_angle_set = gimbal_motor->min_relative_angle;
    }
}



/**
  * @brief          missile control mode :GIMBAL_MOTOR_GYRO, use euler angle calculated by gyro sensor to control. 
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_motor_absolute_angle_control(gimbal_motor_t *gimbal_motor)
{
    if (gimbal_motor == NULL)
    {
        return;
    }
    //角度环，速度环串级pid调试
    gimbal_motor->motor_gyro_set = gimbal_PID_calc(&gimbal_motor->gimbal_motor_absolute_angle_pid, gimbal_motor->absolute_angle, gimbal_motor->absolute_angle_set, gimbal_motor->motor_gyro);
    gimbal_motor->current_set = PID_calc(&gimbal_motor->gimbal_motor_gyro_pid, gimbal_motor->motor_gyro, gimbal_motor->motor_gyro_set);
    //控制值赋值
    gimbal_motor->given_current = (int16_t)(gimbal_motor->current_set);
}
/**
  * @brief          missile control mode :GIMBAL_MOTOR_ENCONDE, use the encode relative angle  to control. 
  * @param[out]     gimbal_motor: yaw motor or pitch motor
  * @retval         none
  */
/**
  * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
  * @param[out]     gimbal_motor:yaw电机或者pitch电机
  * @retval         none
  */
static void gimbal_motor_relative_angle_control(gimbal_motor_t *gimbal_motor)
{
    if (gimbal_motor == NULL)
    {
        return;
    }

    //角度环，速度环串级pid调试
    gimbal_motor->motor_gyro_set = gimbal_PID_calc(&gimbal_motor->gimbal_motor_relative_angle_pid, gimbal_motor->relative_angle, gimbal_motor->relative_angle_set, gimbal_motor->motor_gyro);
    gimbal_motor->current_set = PID_calc(&gimbal_motor->gimbal_motor_gyro_pid, gimbal_motor->motor_gyro, gimbal_motor->motor_gyro_set);
    //控制值赋值
    gimbal_motor->given_current = (int16_t)(gimbal_motor->current_set);
}

static void gimbal_motor_auto_angle_control(gimbal_motor_t *gimbal_motor)
{
    if (gimbal_motor == NULL)
    {
        return;
    }

    //角度环，速度环串级pid调试
    gimbal_motor->motor_gyro_set = gimbal_PID_calc(&gimbal_motor->gimbal_motor_auto_angle_pid, gimbal_motor->absolute_angle, gimbal_motor->absolute_angle_set, gimbal_motor->motor_gyro);
    gimbal_motor->current_set = PID_calc(&gimbal_motor->gimbal_motor_AUTO_gyro_pid, gimbal_motor->motor_gyro, gimbal_motor->motor_gyro_set);
    //控制值赋值
    gimbal_motor->given_current = (int16_t)(gimbal_motor->current_set);
		//gimbal_motor->given_current = 0;
}



/**
  * @brief          "gimbal_control" valiable initialization, include pid initialization, remote control data point initialization, missile motors
  *                 data point initialization, and gyro sensor angle point initialization.
  * @param[out]     gimbal_init: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
  * @param[out]     gimbal_init:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_PID_init(gimbal_PID_t *pid, fp32 maxout, fp32 max_iout, fp32 kp, fp32 ki, fp32 kd)
{
    if (pid == NULL)
    {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->err = 0.0f;
    pid->get = 0.0f;

    pid->max_iout = max_iout;
    pid->max_out = maxout;
}

static fp32 gimbal_PID_calc(gimbal_PID_t *pid, fp32 get, fp32 set, fp32 error_delta)
{
    fp32 err;
    if (pid == NULL)
    {
        return 0.0f;
    }
    pid->get = get;
    pid->set = set;

    err = set - get;
    pid->err = rad_format(err);
    pid->Pout = pid->kp * pid->err;
    pid->Iout += pid->ki * pid->err;
    pid->Dout = pid->kd * error_delta;
    abs_limit(&pid->Iout, pid->max_iout);
    pid->out = pid->Pout + pid->Iout + pid->Dout;
    abs_limit(&pid->out, pid->max_out);
    return pid->out;
}

/**
  * @brief          missile PID clear, clear pid.out, iout.
  * @param[out]     gimbal_pid_clear: "gimbal_control" valiable point
  * @retval         none
  */
/**
  * @brief          云台PID清除，清除pid的out,iout
  * @param[out]     gimbal_pid_clear:"gimbal_control"变量指针.
  * @retval         none
  */
static void gimbal_PID_clear(gimbal_PID_t *gimbal_pid_clear)
{
    if (gimbal_pid_clear == NULL)
    {
        return;
    }
    gimbal_pid_clear->err = gimbal_pid_clear->set = gimbal_pid_clear->get = 0.0f;
    gimbal_pid_clear->out = gimbal_pid_clear->Pout = gimbal_pid_clear->Iout = gimbal_pid_clear->Dout = 0.0f;
}

/**
  * @brief          获取遥控器数据指针
  * @param[in]      none
  * @retval         遥控器数据指针
  */
const gimbal_control_t *get_gimbal_control_point()
{
    return &Auto_Gimbal_data;
}