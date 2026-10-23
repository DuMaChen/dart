/*
@brief: 弹道解算 适配陈君的rm_vision
@author: CodeAlan  华南师大Vanguard战队
*/
// 近点只考虑水平方向的空气阻力



//TODO 完整弹道模型
//TODO 适配英雄机器人弹道解算


#include <math.h>
#include <stdio.h>
#include "arm_math.h"
#include "SolveTrajectory.h"
#include "struct_typedef.h"
#include "AutoGimbal.h"
struct tar_pos tar_position[4]; //最多只有四块装甲板
fp32 t = 0.5f; // 飞行时间

void initSTValue(void)
{
    st.k = 0.038;//弹道系数
    st.bullet_type = BULLET_17;
    st.current_v = 28;
    st.current_pitch = 0;
    st.current_yaw = 0;
    st.xw = 0.0;
    // st.yw = 0.0159;
    st.yw = 0;
    // st.zw = -0.2898;
    st.zw = 0.0;

    st.vxw = 0;
    st.vyw = 0;
    st.vzw = 0;
    st.v_yaw = 0;
		st.lastv_yaw = 0;
    st.tar_yaw = 0.09131;
    st.r1 = 0.2;
    st.r2 = 0.2;
    st.dz = 0.02;
    st.bias_time = 200;
		st.s_bias = 0.16;//yaw轴电机到枪口水平距离
    st.z_bias = 0.28;//yaw轴电机到枪口水平高度
    st.armor_id = ARMOR_INFANTRY3;
    st.armor_num = ARMOR_NUM_NORMAL;
}

/*
@brief 单方向空气阻力弹道模型
@param s:m 距离
@param v:m/s 速度
@param angle:rad 角度
@return z:m
*/
fp32 monoDirectionalAirResistanceModel(fp32 s, fp32 v, fp32 angle)
{
    fp32 z;
    //t为给定v与angle时的飞行时间
    t = (fp32)((exp(st.k * s) - 1) / (st.k * v * cos(angle)));
    //z为给定v与angle时的高度
    z = (fp32)(v * sin(angle) * t - GRAVITY * t * t / 2);
    return z;
}


/*
@brief 完整弹道模型
@param s:m 距离
@param v:m/s 速度
@param angle:rad 角度
@return z:m
*/
//TODO 完整弹道模型
fp32 completeAirResistanceModel(fp32 s, fp32 v, fp32 angle)
{
    // continue;


}



/*
@brief pitch轴解算
@param s:m 距离
@param z:m 高度
@param v:m/s
@return angle_pitch:rad
*/
fp32 pitchTrajectoryCompensation(fp32 s, fp32 z, fp32 v)
{
    fp32 z_temp, z_actual, dz;
    fp32 angle_pitch;
    int i = 0;
    z_temp = z;
    // iteration
    for (i = 0; i < 20; i++)
    {
        angle_pitch = atan2(z_temp, s); // rad
        z_actual = monoDirectionalAirResistanceModel(s, v, angle_pitch);
        dz = 0.3*(z - z_actual);
        z_temp = z_temp + dz;
        if (fabsf(dz) < 0.00001)
        {
            break;
        }
    }
//		if(s>2.7){
//			if(s>3.2){angle_pitch +=0.0349;}
//			else{angle_pitch -=0.01745;}
//		}
//		if(s<2){
//			if(s<1.4){angle_pitch +=0.069813;}
//			else{angle_pitch +=0.0349;}
//		}
    return angle_pitch;
}

/*
@brief 根据最优决策得出被击打装甲板 自动解算弹道
@param pitch:rad  传出pitch
@param yaw:rad    传出yaw
@param aim_x:传出aim_x  打击目标的x
@param aim_y:传出aim_y  打击目标的y
@param aim_z:传出aim_z  打击目标的z
*/
void autoSolveTrajectory(fp32 *pitch, fp32 *yaw, fp32 *aim_x, fp32 *aim_y, fp32 *aim_z)
{

    // 线性预测
    fp32 timeDelay = st.bias_time/1000.0 + t;
    st.tar_yaw += st.v_yaw * timeDelay;

    //计算四块装甲板的位置
    //装甲板id顺序，以四块装甲板为例，逆时针编号
    //      2
    //   3     1
    //      0
	int use_1 = 1;
	int i = 0;
    int idx = 0; // 选择的装甲板
    //armor_num = ARMOR_NUM_BALANCE 为平衡步兵
    if (st.armor_num == ARMOR_NUM_BALANCE) {
        for (i = 0; i<2; i++) {
            fp32 tmp_yaw = st.tar_yaw + i * PI;
            fp32 r = st.r1;
            tar_position[i].x = st.xw - r*cos(tmp_yaw);
            tar_position[i].y = st.yw - r*sin(tmp_yaw);
            tar_position[i].z = st.zw;
            tar_position[i].yaw = tmp_yaw;
        }

        fp32 yaw_diff_min = fabsf(*yaw - tar_position[0].yaw);

        //因为是平衡步兵 只需判断两块装甲板即可
        fp32 temp_yaw_diff = fabsf(*yaw - tar_position[1].yaw);
        if (temp_yaw_diff < yaw_diff_min)
        {
            yaw_diff_min = temp_yaw_diff;
            idx = 1;
        }


    } else if (st.armor_num == ARMOR_NUM_OUTPOST) {  //前哨站
        for (i = 0; i<3; i++) {
            fp32 tmp_yaw = st.tar_yaw + i * 2.0 * PI/3.0;  // 2/3PI
            fp32 r =  (st.r1 + st.r2)/2;   //理论上r1=r2 这里取个平均值
            tar_position[i].x = st.xw - r*cos(tmp_yaw);
            tar_position[i].y = st.yw - r*sin(tmp_yaw);
            tar_position[i].z = st.zw;
            tar_position[i].yaw = tmp_yaw;
        }

        //TODO 选择最优装甲板 选板逻辑你们自己写，这个一般给英雄用


    } else {

        for (i = 0; i<4; i++) {
            fp32 tmp_yaw = st.tar_yaw + i * PI/2.0;
            fp32 r = use_1 ? st.r1 : st.r2;
            tar_position[i].x = st.xw - r*cos(tmp_yaw);
            tar_position[i].y = st.yw - r*sin(tmp_yaw);
            tar_position[i].z = use_1 ? st.zw : st.zw + st.dz;
            tar_position[i].yaw = tmp_yaw;
            use_1 = !use_1;
        }

            //2种常见决策方案：
            //1.计算枪管到目标装甲板yaw最小的那个装甲板
            //2.计算距离最近的装甲板

            //计算距离最近的装甲板
        	fp32 dis_diff_min = sqrt(tar_position[0].x * tar_position[0].x + tar_position[0].y * tar_position[0].y);
        	int idx = 0;
        	for (i = 1; i<4; i++)
        	{
        		fp32 temp_dis_diff = sqrt(tar_position[i].x * tar_position[0].x + tar_position[i].y * tar_position[0].y);
        		if (temp_dis_diff < dis_diff_min)
        		{
        			dis_diff_min = temp_dis_diff;
        			idx = i;
        		}
        	}
        
 
            //计算枪管到目标装甲板yaw最小的那个装甲板
//				 fp32 yaw_diff_min = fabsf(*yaw - tar_position[0].yaw);
//				 for (i = 1; i<4; i++) {
//						 fp32 temp_yaw_diff = fabsf(*yaw - tar_position[i].yaw);
//						 if (temp_yaw_diff < yaw_diff_min)
//						 {
//								 yaw_diff_min = temp_yaw_diff;
//								 idx = i;
//						 }
//				 }

    }

	

//    *aim_z = tar_position[idx].z + st.vzw * timeDelay;
//    *aim_x = tar_position[idx].x + st.vxw * timeDelay;
//    *aim_y = tar_position[idx].y + st.vyw * timeDelay;
		
		  *aim_z = -(tar_position[idx].z + st.vzw * timeDelay);
			*aim_x = -(tar_position[idx].y + st.vyw * timeDelay);
			*aim_y = tar_position[idx].x + st.vxw * timeDelay;
//		
    
    // 这里符号给错了
    *pitch = pitchTrajectoryCompensation(sqrt((*aim_x) * (*aim_x) + (*aim_y) * (*aim_y)) - st.s_bias,
                                         st.z_bias - *aim_z, st.current_v);
    *yaw = (fp32)(atan2(*aim_x, -*aim_y));
}

// 从坐标轴正向看向原点，逆时针方向为正
