#include "pid.h"
#include "encoder.h"

// 陀螺仪主函数
#include "inv_mpu.h"
#include "inv_mpu_dmp_motion_driver.h"
#include "mpu6050.h"

#include "motor.h"

// 闭环控制中间变量
int Vertical_out, Velocity_out, Turn_out; // PID输出
int Target_Speed; 												// 目标速度
int Target_Turn;  												// 目标转向

int MOTO1, MOTO2;													// 左右电机

// 传感器数据变量
int Encoder_Left, Encoder_Right; // 编码器数据
float pitch, roll, yaw;					 // 陀螺仪数据
short gyrox, gyroy, gyroz;			 // 角速度数据
short aacx, aacy, aacz;


// ------------------------------ PID 调参 ------------------------------
// 1. 测试前后倾倒临界角度，取平均值，赋值给机械中值Med_Angle；
// 2. 分别给直立环（Kp & Kd）速度环（Kp，Ki）赋小值，测试极性（方向）是否正确；
// 3. 调直立环Kp（回中速度），从100开始每次加100，直到小幅高频回中摆动；
// 4. 调直立环Kd（回中阻尼），从1开始每次加1，直到高频抖动；
// 5. 直立环Kp & Kd的赋值此时处于临界值，*0.6，防止超调；
// 6. 调速度环，从Kp=0.4 Ki=0.002开始，直到稳定。如果总向一个方向偏，则返回归零调增机械中值。
// 7. 调转向环，从Kp=10 Turn_Kd=Velocity_Kp开始
float Med_Angle=0;														// 平衡时，角度值偏移量（机械中值）
float Vertical_Kp=0, Vertical_Kd=0;						// 直立环，数量级（Kp：0~1000；Kd：0~10）
float Velocity_Kp=0, Velocity_Ki;							// 速度环，数量级（Kp：0~1；	 通常Ki=Kp/200）
float Turn_Kp=0, Turn_Kd=0;										// 转向环


uint8_t stop;

extern TIM_HandleTypeDef htim2, htim4;
extern float distance;
extern uint8_t Fore, Back, Left, Right;
#define SPEED_Y 12	// 俯仰最大设定速度
#define SPEED_Z	150	// 偏航最大设定速度


// 串级PID - 直立环（内环）PD控制器
// 输入：Med:期望角度（由外环计算）; Angle:真实角度（陀螺仪读数）; gyro_y:角速度（陀螺仪读数）;
int Vertical(float Med, float Angle, float gyro_y){
	int temp;
	temp = Vertical_Kp * (Angle - Med) + Vertical_Kd * gyro_y;
	return temp;
}

// 串级PID - 速度环（外环）PI控制器
// 输入：Target:期望速度（给定）; Angle:真实速度（左电机编码器 & 右电机编码器）;
int Velocity(int Target, int encoder_L, int encoder_R){
	static int Err_LowOut_last, Encoder_S;
	static float a = 0.7;
	int Err, Err_LowOut, temp;
	Velocity_Ki = Velocity_Kp / 200;					// 根据工程经验，通常Ki=Kp/200
	// 1. 计算偏差值
	Err = encoder_L + encoder_R - Target;
	// 2. 低通滤波
	Err_LowOut = (1-a) * Err + Err_LowOut_last;
	Err_LowOut_last = Err_LowOut;
	// 3. 积分
	Encoder_S += Err_LowOut;
	// 4. 积分限幅（大于20000时取20000，小于-20000时取-20000）
	Encoder_S = Encoder_S > 20000 ? 20000:(Encoder_S < (-20000) ? (-20000):Encoder_S);
	if(stop==1)Encoder_S=0,stop=0;
	// 5. 速度环计算
	temp = Velocity_Kp * Err_LowOut + Velocity_Ki * Encoder_S;
	return temp;
}

// 串级PID - 转向环PD控制器
// 输入：gyro_z:角速度（给定）; Target_tuem:角度值（给定）;
int Turn(float gyro_Z, int Target_turn){
	int temp;
	temp = Turn_Kp * Target_turn + Turn_Kd * gyro_Z;
	return temp;
}

// 调用控制器函数
// 由GPIO5外部中断计时，每隔10ms调用一次
// 在"sr04.c"超声波测距功能的外部中断函数中调用
void Control(void)
{
	int PWM_out;
	// 1. 读取编码器和陀螺仪数据
	Encoder_Left = Read_Speed(&htim2);
	Encoder_Right = -Read_Speed(&htim4);
	mpu_dmp_get_data(&pitch, &roll, &yaw);      												// 获取姿态角度 （处理后的数据）
	MPU_Get_Gyroscope(&gyrox, &gyroy, &gyroz); 													// 获取角速度		（原始数据）
	MPU_Get_Accelerometer(&aacx, &aacy, &aacz);													// 获取加速度		（原始数据）
	
	// 遥控 - 前后
	if((Fore==0)&&(Back==0))Target_Speed=0;		// 未接收到前进后退指令-->速度归零
	if(Fore==1)
	{
//		// 超声波50cm避障
//		if(distance<50)Target_Speed++;
//		else
			Target_Speed--;												// ++ 或 -- 取决于实际极性，如果行使方向反了，则颠倒
	}
	if(Back==1){Target_Speed++;}
	Target_Speed=Target_Speed>SPEED_Y?SPEED_Y:(Target_Speed<-SPEED_Y?(-SPEED_Y):Target_Speed);	// 限幅
	// 遥控 - 左右
	if((Left==0)&&(Right==0))Target_Turn=0;
	if(Left==1)Target_Turn+=30;								// 左转
	if(Right==1)Target_Turn-=30;							// 右转
	Target_Turn=Target_Turn>SPEED_Z?SPEED_Z:(Target_Turn<-SPEED_Z?(-SPEED_Z):Target_Turn);	// 限幅
	// 遥控 - 转向约束
	if((Left==0)&&(Right==0))Turn_Kd=0.6;			// 若无转向指令，则开启转向约束
	else if((Left==1)||(Right==1))Turn_Kd=0;	// 若收到转向指令，	则关掉转向指令
	
	
	//2. 将数据传入到PID控制器，计算出输出结果，即左右两个电机的转速值
	Velocity_out = Velocity(Target_Speed, Encoder_Left, Encoder_Right); // 速度环
	Vertical_out = Vertical(Velocity_out + Med_Angle, pitch, gyroy);		// 直立环（角度值取决于MPU6050是什么方向安装的）
	Turn_out =  Turn(gyroz, Target_Turn);																// 转向环
	PWM_out = Vertical_out;
	MOTO1 = PWM_out - Turn_out;
	MOTO2 = PWM_out + Turn_out;
	Limit(&MOTO1, &MOTO2);  	// 限幅
	Load(MOTO1, MOTO2);				// 电机加载操作
//	Load(7200, 7200);  				// 测试两轮全速运转
}
