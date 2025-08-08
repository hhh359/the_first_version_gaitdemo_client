#include "pinctrl.h"
#include "i2c.h"
#include "mpu6050.h"
#include "soc_osal.h"
#include "app_init.h"
#include <stdint.h>
#include "gpio.h"
#include "osal_timer.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

// 函数原型声明
void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data);
uint8_t MPU6050_ReadReg(uint8_t RegAddress);
void MPU6050_Init(void);
void MPU6050_GetData(SensorData *data);

uint32_t baudrate = I2C_SET_BAUDRATE;
uint8_t hscode = I2C_MASTER_ADDR;



// Example data points representing standard gestures (simplified for demonstration)

#define NUM_FEATURES 6             // Number of features (3 Acc + 3 Gyro)
#define NUM_SAMPLES_PER_GESTURE 40 // Number of samples to average for each gesture
#define THRESHOLD 150              // Threshold to determine if the gesture matches

void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
    i2c_data_t mpudata = {0};
    uint8_t databuff[2] = {RegAddress, Data};
    mpudata.send_buf = databuff;
    mpudata.send_len = sizeof(databuff);
    uint32_t ret = uapi_i2c_master_write(CONFIG_I2C_MASTER_BUS_ID, MPU6050_ADDRESS, &mpudata);
    printf("ret is %lu",ret);
    if (ret != ERRCODE_SUCC)
    {
        osal_printk("MPU6050_WriteReg i2c%d master send error %x !\r\n", CONFIG_I2C_MASTER_BUS_ID, ret);
    }
}

uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
    i2c_data_t mpudata1 = {0};
    uint8_t databuff[2] = {0};
    mpudata1.send_buf = &RegAddress;
    mpudata1.send_len = sizeof(RegAddress);
    mpudata1.receive_buf = databuff;
    mpudata1.receive_len = sizeof(databuff);
    uint32_t ret = uapi_i2c_master_writeread(CONFIG_I2C_MASTER_BUS_ID, MPU6050_ADDRESS, &mpudata1);
    if (ret != ERRCODE_SUCC){
        osal_printk("MPU6050_ReadReg i2c%d master read error %x!\r\n", CONFIG_I2C_MASTER_BUS_ID, ret);
    }
    return databuff[0];
}

 /*MPU6050寄存器初始化，需要对照MPU6050手册的寄存器描述配置，此处仅配置了部分重要的寄存器*/
void MPU6050_Init(void)
{
   
    MPU6050_WriteReg(MPU6050_RA_PWR_MGMT_1, 0X80); // 复位MPU6050
    osal_udelay(20000);
    MPU6050_WriteReg(MPU6050_RA_PWR_MGMT_1, 0X00);  // 唤醒MPU6050
    MPU6050_WriteReg(MPU6050_RA_INT_ENABLE, 0X00);  // 关闭所有中断
    MPU6050_WriteReg(MPU6050_RA_USER_CTRL, 0X00);   // I2C主模式关闭
    MPU6050_WriteReg(MPU6050_RA_FIFO_EN, 0X00);     // 关闭FIFO
    MPU6050_WriteReg(MPU6050_RA_INT_PIN_CFG, 0X80); // 中断的逻辑电平模式,设置为0，中断信号为高电；设置为1，中断信号为低电平时。
    // MotionInterrupt();                              // 运动中断
    MPU6050_WriteReg(MPU6050_RA_CONFIG, 0x04);       // 配置外部引脚采样和DLPF数字低通滤波器
    MPU6050_WriteReg(MPU6050_RA_ACCEL_CONFIG, 0x00); // ±2g量程, 1.0g/LSB
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x00);
    MPU6050_WriteReg(MPU6050_RA_INT_PIN_CFG, 0X1C);  // INT引脚低电平平时
    MPU6050_WriteReg(MPU6050_RA_INT_ENABLE, 0x40);   // 中断使能寄存器
}


void MPU6050_GetData(SensorData *data)
{
    uint8_t DataH, DataL; // 定义数据高8位和低8位的变量

    // 读取加速度计和陀螺仪数据
    DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H);                  // 读取加速度计X轴的高8位数据
    DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_L);                  // 读取加速度计X轴的低8位数据
    data->acc_x = (int16_t)(DataH << 8) | DataL;                    // 数据拼接
    data->acc_x = data->acc_x / 16384.0f;                                    

    DataH = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_H);                  // 读取加速度计Y轴的高8位数据
    DataL = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_L);                  // 读取加速度计Y轴的低8位数据
    data->acc_y = (int16_t)(DataH << 8) | DataL;                    // 数据拼接
    data->acc_y = data->acc_y / 16384.0f;                                     

    DataH = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_H);                  // 读取加速度计Z轴的高8位数据
    DataL = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_L);                  // 读取加速度计Z轴的低8位数据
    data->acc_z = (int16_t)(DataH << 8) | DataL;                                    // 数据拼接
    data->acc_z = data->acc_z / 16384.0f; 
 
    DataH = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H);                    // 读取陀螺仪X轴的高8位数据
    DataL = MPU6050_ReadReg(MPU6050_GYRO_XOUT_L);                    // 读取陀螺仪X轴的低8位数据
    data->gyro_x = (int16_t)(DataH << 8) | DataL;                                    // 数据拼接
    data->gyro_x = data->gyro_x / 131.0f;

    DataH = MPU6050_ReadReg(MPU6050_GYRO_YOUT_H);                    // 读取陀螺仪Y轴的高8位数据
    DataL = MPU6050_ReadReg(MPU6050_GYRO_YOUT_L);                    // 读取陀螺仪Y轴的低8位数据
    data->gyro_y = (int16_t)(DataH << 8) | DataL;                                    // 数据拼接
    data->gyro_y = data->gyro_y / 131.0f;


    DataH = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_H);                    // 读取陀螺仪Z轴的高8位数据
    DataL = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_L);                    // 读取陀螺仪Z轴的低8位数据
    data->gyro_z = (int16_t)(DataH << 8) | DataL;                                    // 数据拼接
    data->gyro_z = data->gyro_z / 131.0f;

}

void Kalman_Init(Kalman* kf, float Q_angle, float Q_bias, float R_measure) {
    kf->Q_angle = Q_angle;
    kf->Q_bias = Q_bias;
    kf->R_measure = R_measure;
    
    kf->angle = 0.0f;
    kf->bias = 0.0f;
    kf->rate = 0.0f;
    
    // 初始化协方差矩阵
    kf->P[0][0] = 0.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 0.0f;
}

float Kalman_Update(Kalman* kf, float new_angle, float new_rate, float dt) {
    // 预测步骤
    kf->rate = new_rate - kf->bias;
    kf->angle += dt * kf->rate;
    
    // 更新协方差矩阵
    kf->P[0][0] += dt * (dt*kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + kf->Q_angle);
    kf->P[0][1] -= dt * kf->P[1][1];
    kf->P[1][0] -= dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_bias * dt;
    
    // 计算卡尔曼增益
    float S = kf->P[0][0] + kf->R_measure;
    float K[2];
    K[0] = kf->P[0][0] / S;
    K[1] = kf->P[1][0] / S;
    
    // 更新估计值
    float y = new_angle - kf->angle;
    kf->angle += K[0] * y;
    kf->bias += K[1] * y;
    
    // 更新协方差
    float P00_temp = kf->P[0][0];
    float P01_temp = kf->P[0][1];
    
    kf->P[0][0] -= K[0] * P00_temp;
    kf->P[0][1] -= K[0] * P01_temp;
    kf->P[1][0] -= K[1] * P00_temp;
    kf->P[1][1] -= K[1] * P01_temp;
    
    return kf->angle;
}

// 初始化姿态卡尔曼滤波器
void AttitudeKalman_Init(AttitudeKalman* kalman) {
    // 初始化两个卡尔曼滤波器（俯仰角和横滚角）
    Kalman_Init(&kalman->pitch_kalman, 0.001f, 0.003f, 0.03f);
    Kalman_Init(&kalman->roll_kalman, 0.001f, 0.003f, 0.03f);
    kalman->last_update_time = osal_get_jiffies();
}

// 使用卡尔曼滤波更新姿态
void UpdateAttitudeWithKalman(AttitudeKalman* kalman, SensorData* data, angle_t* result) {
    // 计算时间差（秒）
    uint32_t current_time = osal_get_jiffies();
    float dt = (current_time - kalman->last_update_time) * 0.001f; // 转换为秒
    kalman->last_update_time = current_time;
    
    // 限制最大时间差（防止异常值）
    if (dt > 0.3f) dt = 0.3f;
    
    // 从加速度计计算俯仰角和横滚角（弧度）
    float acc_pitch = atan2f(-data->acc_x, sqrtf(data->acc_y * data->acc_y + data->acc_z * data->acc_z));
    float acc_roll = atan2f(data->acc_y, data->acc_z);
    
    // 将加速度计的角度转换为角度值（度）
    acc_pitch = acc_pitch * (180.0f / M_PI);
    acc_roll = acc_roll * (180.0f / M_PI);
    
    // 使用卡尔曼滤波融合数据
    result->pitch = Kalman_Update(&kalman->pitch_kalman, acc_pitch, data->gyro_y, dt);
    result->roll = Kalman_Update(&kalman->roll_kalman, acc_roll, data->gyro_x, dt);
    
    // 偏航角需要磁力计，此处保持原始值
    // result->yaw = ...;
}

// 全局卡尔曼滤波器实例
static AttitudeKalman attitude_kalman;
static bool kalman_initialized = false;

MPU6050_TestData test_mpu6050(void) {
    MPU6050_TestData result;
    
    // 初始化卡尔曼滤波器（仅一次）
    if (!kalman_initialized) {
        AttitudeKalman_Init(&attitude_kalman);
        kalman_initialized = true;
    }
    
    // 获取传感器数据
    MPU6050_GetData(&result.sensor);
    
    // 使用卡尔曼滤波计算姿态
    UpdateAttitudeWithKalman(&attitude_kalman, &result.sensor, &result.euler);
    
    return result;
}

// /* 测试函数 - 获取MPU6050传感器数据和欧拉角 */
// MPU6050_TestData test_mpu6050(void) {
//     MPU6050_TestData result;

//     static uint32_t last_time = 0;

//     MPU6050_GetData(&result.sensor);

//     uint32_t current_time = (uint32_t)osal_get_jiffies(); // 转换为 uint32_t 避免类型警告
//     // 使用互补滤波融合传感器数据
//     calculate_fused_angle(result.sensor.acc_x, result.sensor.acc_y, result.sensor.acc_z,
//                          result.sensor.gyro_x, result.sensor.gyro_y, result.sensor.gyro_z,
//                          (current_time - last_time) * 0.01f);
    
//     result.euler = current_angle;
//     return result;
// }

