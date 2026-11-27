/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       missile_task.c/h
  * @brief      missile control task, because use the euler angle calculated by
  *             gyro sensor, range (-pi,pi), angle set-point must be in this 
  *             range.missile has two control mode, gyro mode and enconde mode
  *             gyro mode: use euler angle to control, encond mode: use enconde
  *             angle to control. and has some special mode:cali mode, motionless
  *             mode.
  *             �����̨��������������̨ʹ�������ǽ�����ĽǶȣ��䷶Χ�ڣ�-pi,pi��
  *             �ʶ�����Ŀ��ǶȾ�Ϊ��Χ����������ԽǶȼ���ĺ�������̨��Ҫ��Ϊ2��
  *             ״̬�������ǿ���״̬�����ð��������ǽ������̬�ǽ��п��ƣ�����������
  *             ״̬��ͨ����������ı���ֵ���Ƶ�У׼�����⻹��У׼״̬��ֹͣ״̬�ȡ�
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

#ifndef MISSILE_TASK_H
#define MISSILE_TASK_H
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
#include "AutoGimbal.h"

#define SPEED_3508        1500.0f			
#define COUNT_3508        -2
#define SPEED_2006        3       //kan dao zhuan su
#define COUNT_2006        65       //kan dao xing cheng
#define TRIGGER_UP        2500		//2500
#define TRIGGER_DOWN      1150		//1200
#define PUSH_UP           1500
#define PUSH_DOWN         2200     //shi wei shu
#define ERROR_ENC_3508    80.0f

//pitch speed close-loop PID params, max out and max iout
//pitch �ٶȻ� PID�����Լ� PID���������������
#define PITCH_SPEED_PID_KP        2900.0f				//3600
#define PITCH_SPEED_PID_KI        20.0f					//10
#define PITCH_SPEED_PID_KD        0.0f					//0
#define PITCH_SPEED_PID_MAX_OUT   30000.0f			//30000
#define PITCH_SPEED_PID_MAX_IOUT  10000.0f				//5000

//pitch encode angle close-loop PID params, max out and max iout
//pitch �ǶȻ� �Ƕ��ɱ����� PID�����Լ� PID���������������
#define PITCH_ENCODE_RELATIVE_PID_KP 8.0f
#define PITCH_ENCODE_RELATIVE_PID_KI 0.00f
#define PITCH_ENCODE_RELATIVE_PID_KD 0.5f

#define PITCH_ENCODE_RELATIVE_PID_MAX_OUT 10.0f
#define PITCH_ENCODE_RELATIVE_PID_MAX_IOUT 0.0f

//yaw speed close-loop PID params, max out and max iout
//yaw �ٶȻ� PID�����Լ� PID���������������
#define YAW_SPEED_PID_KP        3600.0f
#define YAW_SPEED_PID_KI        0.0f
#define YAW_SPEED_PID_KD        0.0f
#define YAW_SPEED_PID_MAX_OUT   30000.0f
#define YAW_SPEED_PID_MAX_IOUT  5000.0f

//yaw encode angle close-loop PID params, max out and max iout
//yaw �ǶȻ� �Ƕ��ɱ����� PID�����Լ� PID���������������
#define YAW_ENCODE_RELATIVE_PID_KP        8.0f
#define YAW_ENCODE_RELATIVE_PID_KI        0.0f
#define YAW_ENCODE_RELATIVE_PID_KD        0.0f
#define YAW_ENCODE_RELATIVE_PID_MAX_OUT   10.0f
#define YAW_ENCODE_RELATIVE_PID_MAX_IOUT  0.0f

//pitch gyro angle close-loop PID params, max out and max iout
//pitch �ǶȻ� �Ƕ��������ǽ��� PID�����Լ� PID���������������
#define PITCH_GYRO_ABSOLUTE_PID_KP 10.0f
#define PITCH_GYRO_ABSOLUTE_PID_KI 0.0f
#define PITCH_GYRO_ABSOLUTE_PID_KD 0.2f

#define PITCH_GYRO_ABSOLUTE_PID_MAX_OUT 10.0f
#define PITCH_GYRO_ABSOLUTE_PID_MAX_IOUT 0.0f



//yaw gyro angle close-loop PID params, max out and max iout
//yaw �ǶȻ� �Ƕ��������ǽ��� PID�����Լ� PID���������������
#define YAW_GYRO_ABSOLUTE_PID_KP        26.0f
#define YAW_GYRO_ABSOLUTE_PID_KI        0.2f
#define YAW_GYRO_ABSOLUTE_PID_KD        0.3f
#define YAW_GYRO_ABSOLUTE_PID_MAX_OUT   10.0f
#define YAW_GYRO_ABSOLUTE_PID_MAX_IOUT  0.0f

//PITCH AUTO AIM
#define PITCH_AUTO_ABSOLUTE_PID_KP 18.0f
#define PITCH_AUTO_ABSOLUTE_PID_KI 0.0f
#define PITCH_AUTO_ABSOLUTE_PID_KD 0.0f
#define PITCH_AUTO_ABSOLUTE_PID_MAX_OUT 50.0f
#define PITCH_AUTO_ABSOLUTE_PID_MAX_IOUT 0.0f

//pitch speed close-loop PID params, max out and max iout
//pitch �ٶȻ� PID�����Լ� PID���������������
#define PITCH_SPEED_AUTO_PID_KP        3600.0f				
#define PITCH_SPEED_AUTO_PID_KI        10.0f					
#define PITCH_SPEED_AUTO_PID_KD        0.0f					
#define PITCH_SPEED_AUTO_PID_MAX_OUT   30000.0f			
#define PITCH_SPEED_AUTO_PID_MAX_IOUT  5000.0f	

//YAW AUTO AIM
#define YAW_AUTO_ABSOLUTE_PID_KP        36.0f
#define YAW_AUTO_ABSOLUTE_PID_KI        0.0f
#define YAW_AUTO_ABSOLUTE_PID_KD        0.0f
#define YAW_AUTO_ABSOLUTE_PID_MAX_OUT   200.0f
#define YAW_AUTO_ABSOLUTE_PID_MAX_IOUT  0.0f

//yaw speed close-loop PID params, max out and max iout
//yaw �ٶȻ� PID�����Լ� PID���������������
#define YAW_SPEED_AUTO_PID_KP        5600.0f
#define YAW_SPEED_AUTO_PID_KI        0.0f
#define YAW_SPEED_AUTO_PID_KD        0.0f
#define YAW_SPEED_AUTO_PID_MAX_OUT   30000.0f
#define YAW_SPEED_AUTO_PID_MAX_IOUT  5000.0f

////PITCH AUTO AIM
//#define PITCH_AUTO_ABSOLUTE_PID_KP 18.0f
//#define PITCH_AUTO_ABSOLUTE_PID_KI 0.0f
//#define PITCH_AUTO_ABSOLUTE_PID_KD 0.0f
//#define PITCH_AUTO_ABSOLUTE_PID_MAX_OUT 50.0f
//#define PITCH_AUTO_ABSOLUTE_PID_MAX_IOUT 0.0f

////pitch speed close-loop PID params, max out and max iout
////pitch �ٶȻ� PID�����Լ� PID���������������
//#define PITCH_SPEED_AUTO_PID_KP        3600.0f				
//#define PITCH_SPEED_AUTO_PID_KI        10.0f					
//#define PITCH_SPEED_AUTO_PID_KD        0.0f					
//#define PITCH_SPEED_AUTO_PID_MAX_OUT   30000.0f			
//#define PITCH_SPEED_AUTO_PID_MAX_IOUT  5000.0f	

////YAW AUTO AIM
//#define YAW_AUTO_ABSOLUTE_PID_KP        30.0f
//#define YAW_AUTO_ABSOLUTE_PID_KI        0.0f
//#define YAW_AUTO_ABSOLUTE_PID_KD        0.0f
//#define YAW_AUTO_ABSOLUTE_PID_MAX_OUT   200.0f
//#define YAW_AUTO_ABSOLUTE_PID_MAX_IOUT  0.0f

////yaw speed close-loop PID params, max out and max iout
////yaw �ٶȻ� PID�����Լ� PID���������������
//#define YAW_SPEED_AUTO_PID_KP        3600.0f
//#define YAW_SPEED_AUTO_PID_KI        0.0f
//#define YAW_SPEED_AUTO_PID_KD        0.0f
//#define YAW_SPEED_AUTO_PID_MAX_OUT   30000.0f
//#define YAW_SPEED_AUTO_PID_MAX_IOUT  5000.0f


//�����ʼ�� ����һ��ʱ��
#define GIMBAL_TASK_INIT_TIME 201
//yaw,pitch����ͨ���Լ�״̬����ͨ��
#define YAW_CHANNEL   2
#define PITCH_CHANNEL 3
#define GIMBAL_MODE_CHANNEL 0

//turn 180��
//��ͷ180 ����
#define TURN_KEYBOARD KEY_PRESSED_OFFSET_F
//turn speed
//��ͷ��̨�ٶ�
#define TURN_SPEED    0.04f
//���԰�����δʹ��
#define TEST_KEYBOARD KEY_PRESSED_OFFSET_R
//rocker value deadband
//ң����������������Ϊң�������ڲ��죬ҡ�����м䣬��ֵ��һ��Ϊ��
#define RC_DEADBAND   10


#define YAW_RC_SEN    -0.000005f
#define PITCH_RC_SEN  -0.000006f //0.005

#define YAW_MOUSE_SEN   0.00005f
#define PITCH_MOUSE_SEN 0.00015f

#define YAW_ENCODE_SEN    0.01f
#define PITCH_ENCODE_SEN  0.01f

#define GIMBAL_CONTROL_TIME 1

//test mode, 0 close, 1 open
//��̨����ģʽ �궨�� 0 Ϊ��ʹ�ò���ģʽ
#define GIMBAL_TEST_MODE 0

#define PITCH_TURN  1
#define YAW_TURN    0

//�������ֵ����Լ���ֵ
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191
//��̨��ʼ������ֵ�����������,��������Χ��ֹͣһ��ʱ���Լ����ʱ��6s������ʼ��״̬��
#define GIMBAL_INIT_ANGLE_ERROR     0.1f
#define GIMBAL_INIT_STOP_TIME       100
#define GIMBAL_INIT_TIME            6000
#define GIMBAL_CALI_REDUNDANT_ANGLE 0.1f
//��̨��ʼ������ֵ���ٶ��Լ����Ƶ��ĽǶ�
#define GIMBAL_INIT_PITCH_SPEED     0.004f
#define GIMBAL_INIT_YAW_SPEED       0.005f

#define INIT_YAW_SET    0.0f
#define INIT_PITCH_SET  0.0f

//��̨У׼��ֵ��ʱ�򣬷���ԭʼ����ֵ���Լ���תʱ�䣬ͨ���������ж϶�ת
#define GIMBAL_CALI_MOTOR_SET   8000
#define GIMBAL_CALI_STEP_TIME   2000
#define GIMBAL_CALI_GYRO_LIMIT  0.1f

#define GIMBAL_CALI_PITCH_MAX_STEP  1
#define GIMBAL_CALI_PITCH_MIN_STEP  2
#define GIMBAL_CALI_YAW_MAX_STEP    3
#define GIMBAL_CALI_YAW_MIN_STEP    4

#define GIMBAL_CALI_START_STEP  GIMBAL_CALI_PITCH_MAX_STEP
#define GIMBAL_CALI_END_STEP    5

//�ж�ң�����������ʱ���Լ�ң�����������жϣ�������̨yaw����ֵ�Է�������Ư��
#define GIMBAL_MOTIONLESS_RC_DEADLINE 10
#define GIMBAL_MOTIONLESS_TIME_MAX    3000

//�������ֵת���ɽǶ�ֵ
#ifndef MOTOR_ECD_TO_RAD
#define MOTOR_ECD_TO_RAD 0.000766990394f //      2*  PI  /8192
#endif

typedef enum
{
    GIMBAL_MOTOR_RAW = 0, //���ԭʼֵ����
    GIMBAL_MOTOR_GYRO,    //��������ǽǶȿ���
    GIMBAL_MOTOR_ENCONDE, //�������ֵ�Ƕȿ���
		GIMBAL_MIX_CONTROL,
} gimbal_motor_mode_e;

typedef struct
{
    fp32 kp;
    fp32 ki;
    fp32 kd;

    fp32 set;
    fp32 get;
    fp32 err;

    fp32 max_out;
    fp32 max_iout;

    fp32 Pout;
    fp32 Iout;
    fp32 Dout;

    fp32 out;
} gimbal_PID_t;

typedef struct
{
    const motor_measure_t *gimbal_motor_measure;
    gimbal_PID_t gimbal_motor_absolute_angle_pid;
    gimbal_PID_t gimbal_motor_relative_angle_pid;
		gimbal_PID_t gimbal_motor_auto_angle_pid;
    pid_type_def gimbal_motor_gyro_pid;
		pid_type_def gimbal_motor_AUTO_gyro_pid;
    gimbal_motor_mode_e gimbal_motor_mode;
    gimbal_motor_mode_e last_gimbal_motor_mode;
    uint16_t offset_ecd;
    fp32 max_relative_angle; //rad
    fp32 min_relative_angle; //rad

    fp32 relative_angle;     //rad
    fp32 relative_angle_set; //rad
    fp32 absolute_angle;     //rad
    fp32 absolute_angle_set; //rad
    fp32 motor_gyro;         //rad/s
    fp32 motor_gyro_set;
    fp32 motor_speed;
    fp32 raw_cmd_current;
    fp32 current_set;
		fp32 aoto_angle_set;
    int16_t given_current;

} gimbal_motor_t;

typedef struct
{
    fp32 max_yaw;
    fp32 min_yaw;
    fp32 max_pitch;
    fp32 min_pitch;
    uint16_t max_yaw_ecd;
    uint16_t min_yaw_ecd;
    uint16_t max_pitch_ecd;
    uint16_t min_pitch_ecd;
    uint8_t step;
} gimbal_step_cali_t;

typedef union
{
	short f;
	char c[10];
}float2uchar;


typedef struct 
{
	float2uchar pitch_data_;
	float2uchar yaw_data_;
	unsigned char IsHaveArmor;
	unsigned char distance;
	unsigned char	IsShootBuff ;
}GetData;


typedef struct 
{
	float2uchar pitch_data_;
	float2uchar yaw_data_;
	uint8_t ShootSpeed ;
	unsigned char	ShootMode ;
}SendData;

extern GetData *get_AUTO_control_point(void);
extern GetData get_data;

typedef struct
{
    const RC_ctrl_t *gimbal_rc_ctrl;
		GetData *gimbal_AUTO_ctrl;
    const fp32 *gimbal_INT_angle_point;
    const fp32 *gimbal_INT_gyro_point;
    gimbal_motor_t gimbal_yaw_motor;
    gimbal_motor_t gimbal_pitch_motor;
    gimbal_step_cali_t gimbal_cali;
		unsigned char ShootMode;
		fp32 angle_yaw;
		fp32 angle_roll;
		fp32 angle_pitch;
		fp32 angle_speed_yaw;
		fp32 angle_speed_roll;
		fp32 angle_speed_pitch;
		uint8_t AUTO_AIM_KEY;
} gimbal_control_t;

typedef struct
{
  const motor_measure_t *motor_measure;
  fp32 speed;           //�������λ���ٶ�
	int16_t speed_set;           
	fp32 speed_filter;		//���˺���ٶ�ֵ
	fp32 omg;             //����������ת�ٶ�
	fp32 torque;          //����������
	fp32 torque_set;      //�����������趨ֵ
	fp32 x;								//λ����Ϣ
	fp32 last_ecd;				//��һ�εı�����ֵ
	fp32 ecd_error;				//������ֵ�����
  int16_t give_current; //������Ƶ����趨ֵ
	uint16_t offset_ecd;
	int64_t	total_ecd;
	uint8_t offset_flag;
	int16_t	round_cnt;
	uint16_t ecd;

} motor_3508_t;

typedef enum {
    INITIALIZE,
	  STRENGTH,
	  STRENGTH_STOP,
    SLIDE_PUSH,
    CHECK_POSITION,
    SLIDE_MAKE_WAY,
	  SLIDE_CHECK_MAKE_WAY,
    SLIDE_LIMIT,
    LAUNCH_PREPARE,
    LAUNCH_COMPLETE,
	  AGAIN_INITIALIZE,
    AGAIN_SLIDE_PUSH,
    AGAIN_CHECK_POSITION,
    AGAIN_SLIDE_MAKE_WAY,
	  AGAIN_SLIDE_CHECK_MAKE_WAY,
    AGAIN_SLIDE_LIMIT,
    AGAIN_LAUNCH_PREPARE,
	  AGAIN_3508_BACK,
	  AGAIN_PREPARING,
	  AGAIN_LOADING,
	  AGAIN_BACK,
		AGAIN_WAITING,
	  AGAIN_LAUNCH_PREPARED,
    AGAIN_LAUNCH_COMPLETE
} Missile_State;//����״̬ö��


typedef struct {
    Missile_State currentState;
		const RC_ctrl_t *shoot_rc;
    const motor_measure_t *motor_2006_measure_1;
		const motor_measure_t *motor_2006_measure_2;
    motor_3508_t R_3508;
    motor_3508_t L_3508;
		pid_type_def R_3508_pid;
    pid_type_def L_3508_pid;
		pid_type_def motor_2006_angle_pid;
    pid_type_def motor_2006_1_speed_pid;
		pid_type_def motor_2006_2_speed_pid;
		fp32 motor_2006_1_speed;
    fp32 motor_2006_1_speed_set;
		fp32 motor_2006_2_speed;
    fp32 motor_2006_2_speed_set;
		int16_t ecd_2006_1_count;
		int16_t ecd_2006_2_count;
		int16_t given_1_current;
		int16_t given_2_current;
    int isSpringLoaded;//1-Ƥ������
		bool_t key_2;
		bool_t key_1;
		bool_t key_3;
}  missile_control_t;
/**
  * @brief          return yaw motor data point
  * @param[in]      none
  * @retval         yaw motor data point
  */
/**
  * @brief          ����yaw �������ָ��
  * @param[in]      none
  * @retval         yaw���ָ��
  */
extern const gimbal_motor_t *get_yaw_motor_point(void);

/**
  * @brief          return pitch motor data point
  * @param[in]      none
  * @retval         pitch motor data point
  */
/**
  * @brief          ����pitch �������ָ��
  * @param[in]      none
  * @retval         pitch
  */
extern const gimbal_motor_t *get_pitch_motor_point(void);

extern const gimbal_control_t *get_gimbal_control_point(void);

/**
  * @brief          missile task, osDelay GIMBAL_CONTROL_TIME (1ms) 
  * @param[in]      pvParameters: null
  * @retval         none
  */
/**
  * @brief          ��̨���񣬼�� GIMBAL_CONTROL_TIME 1ms
  * @param[in]      pvParameters: ��
  * @retval         none
  */

extern void missile_task(void const *pvParameters);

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
  * @brief          ��̨У׼���㣬��У׼��¼����ֵ,��� ��Сֵ����
  * @param[out]     yaw ��ֵ ָ��
  * @param[out]     pitch ��ֵ ָ��
  * @param[out]     yaw �����ԽǶ� ָ��
  * @param[out]     yaw ��С��ԽǶ� ָ��
  * @param[out]     pitch �����ԽǶ� ָ��
  * @param[out]     pitch ��С��ԽǶ� ָ��
  * @retval         ����1 �����ɹ�У׼��ϣ� ����0 ����δУ׼��
  * @waring         �������ʹ�õ�gimbal_control ��̬�������º�������������ͨ��ָ�븴��
  */
extern bool_t cmd_cali_gimbal_hook(uint16_t *yaw_offset, uint16_t *pitch_offset, fp32 *max_yaw, fp32 *min_yaw, fp32 *max_pitch, fp32 *min_pitch);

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
  * @brief          ��̨У׼���ã���У׼����̨��ֵ�Լ���С����е��ԽǶ�
  * @param[in]      yaw_offse:yaw ��ֵ
  * @param[in]      pitch_offset:pitch ��ֵ
  * @param[in]      max_yaw:max_yaw:yaw �����ԽǶ�
  * @param[in]      min_yaw:yaw ��С��ԽǶ�
  * @param[in]      max_yaw:pitch �����ԽǶ�
  * @param[in]      min_yaw:pitch ��С��ԽǶ�
  * @retval         ���ؿ�
  * @waring         �������ʹ�õ�gimbal_control ��̬�������º�������������ͨ��ָ�븴��
  */
extern void set_cali_gimbal_hook(const uint16_t yaw_offset, const uint16_t pitch_offset, const fp32 max_yaw, const fp32 min_yaw, const fp32 max_pitch, const fp32 min_pitch);
#endif
