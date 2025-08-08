#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MQTTClient.h"
#include "MQTTClientPersistence.h"
#include "osal_debug.h"
#include "MQTTClient.h"
#include "los_memory.h"
#include "los_task.h"
#include "soc_osal.h"
#include "app_init.h"
#include "common_def.h"
// #include "wifi_connect.h"
#include "watchdog.h"
// #include "cjson_demo.h"
#include "pwm_demo.h"
#include "mqtt_demo.h"
#include "sle_speed_client.h"
// #include "sle_speed_server.h"
// #include "sle_speed_server_adv.h"
#include "sle_ssap_client.h"
// #include "sle_ssap_server.h"
// #include "pinctrl.h"
// #include "uart.h"
// #include "sle_low_latency.h"


// #define CONFIG_WIFI_SSID "Flyforward"       // 要连接的WiFi 热点账号
// #define CONFIG_WIFI_PWD "15236615592" // 要连接的WiFi 热点密码
// #define CONFIG_WIFI_SSID "Zm"       // 要连接的WiFi 热点账号
// #define CONFIG_WIFI_PWD "159159159" // 要连接的WiFi 热点密码
#define MQTT_STA_TASK_PRIO 24
#define MQTT_STA_TASK_STACK_SIZE 0x1000
#define TIMEOUT 10000L
//remain to be adapted TODO 1024肯定够用了吧，哈哈哈
#define MSG_MAX_LEN 60
#define MSG_QUEUE_SIZE 32 
#define SEVICE_ID "sensor"

#define SLE_SPEED_TASK_PRIO 26
#define SLE_SPEED_STACK_SIZE 0x2000

int16_t data[12]={0};

static unsigned long g_msg_queue;
MQTT_msg  mqtt_msg = {
    .msg_type = EN_MSG_REPORT,
    .adc_channel = {1}, // 显式初始化为0，或者可以写{0}，这样所有元素都是0
    .channel_pressure = {10000},
};



/* Simple semaphore implementation */
#define SEM_SIZE 32
static int up_sem = SEM_SIZE;    /* Upload semaphore */
//static int down_sem = SEM_SIZE;  /* Download semaphore */




static uint32_t convert_to_pressure(uint32_t voltage_mv) {
    uint32_t pressure_N;
    pressure_N = 110000/voltage_mv;
    return pressure_N;
}
void adc_callback(uint8_t ch, uint32_t *buffer, uint32_t length, bool *next) 
{ 
    UNUSED(next);
    uint32_t voltage=0;
    for (uint32_t i = 0; i < length; i++)  voltage += buffer[i]; 
    voltage = voltage/length; // 原始ADC转换的毫伏值
    uint16_t pressure = convert_to_pressure(voltage);
    printf("begin give pressure %hu to ch %hhu\n",pressure,ch);
    switch(ch) {
    case ADC_CHANNEL_1:
    mqtt_msg.channel_pressure[0] = pressure;
    printf("adc_callback::  ch: %d, voltage: %dmv, mqtt_msg.channel_pressure: %dmN,write success\r\n",
        ch, voltage , mqtt_msg.channel_pressure[0]);
        break;
    case ADC_CHANNEL_2:
    mqtt_msg.channel_pressure[1] = pressure;
    printf("adc_callback::  ch: %d, voltage: %dmv, mqtt_msg.channel_pressure: %dmN,write success\r\n",
        ch, voltage , mqtt_msg.channel_pressure[1]);
        break;
    case ADC_CHANNEL_3:
    mqtt_msg.channel_pressure[2] = pressure;
    printf("adc_callback::  ch: %d, voltage: %dmv, mqtt_msg.channel_pressure: %dmN,write success\r\n",
        ch, voltage , mqtt_msg.channel_pressure[2]);
        break;
    }
    // printf("adc_callback::  ch: %d, voltage: %dmv, pressure: %dN,write success\r\n", ch, voltage , pressure);
}


static void app_i2c_init_pin(void)
{
    printf("现在是app_i2c_init_pin\n");
    /* I2C pinmux. */
    uapi_pin_set_mode(CONFIG_I2C_SCL_MASTER_PIN, CONFIG_I2C_MASTER_PIN_MODE);
    uapi_pin_set_mode(CONFIG_I2C_SDA_MASTER_PIN, CONFIG_I2C_MASTER_PIN_MODE);
    // 设置数据线上拉
    uapi_pin_set_pull(CONFIG_I2C_SDA_MASTER_PIN, PIN_PULL_TYPE_STRONG_UP);
    uapi_pin_set_pull(CONFIG_I2C_SCL_MASTER_PIN, PIN_PULL_TYPE_STRONG_UP);
    // 设置默认为低电平
    uapi_gpio_set_val(CONFIG_I2C_SCL_MASTER_PIN, GPIO_LEVEL_HIGH);
    uapi_gpio_set_val(CONFIG_I2C_SDA_MASTER_PIN, GPIO_LEVEL_HIGH);
    printf("i2c_init_pin succ\n");
}

void MPU6050_Shoushi_init(void)
{
    printf("现在是MPU6050_Shoushi_init\n");
    app_i2c_init_pin();
    errcode_t ret = uapi_i2c_master_init(CONFIG_I2C_MASTER_BUS_ID, I2C_SET_BAUDRATE, I2C_MASTER_ADDR);
    if (ret != 0)
    {
        printf("i2c init failed, ret = %0x,if ret=80001301表示重复初始化\r\n", ret);
    }else printf("i2c init success!\n");
}


void environment_task_entry(void)
{
    MPU6050_Shoushi_init();
    printf("start gait demo test\n\n\n");
    uapi_adc_init(ADC_CLOCK_500KHZ);
    uapi_adc_power_en(AFE_SCAN_MODE_MAX_NUM, true);
    adc_scan_config_t config = {
        .type = 0,
        .freq = 1,
    };
    printf("start MPU6050 data getting\n\n\n");
    printf("start MPU6050 data getting\n\n\n");
    while (1) {
        if(up_sem < 12){
            osDelay(3000);
        }
      
        uapi_adc_auto_scan_ch_enable(ADC_CHANNEL_1, config, adc_callback);
        uapi_adc_auto_scan_ch_disable(ADC_CHANNEL_1);
        osal_msleep(10);

        uapi_adc_auto_scan_ch_enable(ADC_CHANNEL_2, config, adc_callback);
        uapi_adc_auto_scan_ch_disable(ADC_CHANNEL_2);
        osal_msleep(10);

        uapi_adc_auto_scan_ch_enable(ADC_CHANNEL_3, config, adc_callback);
        uapi_adc_auto_scan_ch_disable(ADC_CHANNEL_3);
        osal_msleep(10);
        //获取数据
        uint32_t flag = 1;
        for(uint32_t i = 0;i<3;i++){
            printf("现在的channel数据:%hu",mqtt_msg.channel_pressure[i]);
            if(mqtt_msg.channel_pressure[i] == 10000)
            flag = 0;
        }
        mqtt_msg.data = test_mpu6050();
        mqtt_msg.g_last_write_timestamp = LOS_TickCountGet();

        
        
        if(flag == 1){
            if(up_sem>0){
                printf("MQTT_msg's size is what?!!!!let us see::::::%d\n\n\n\n\n",sizeof(MQTT_msg));
                uint32_t ret = osal_msg_queue_write_copy(g_msg_queue, &mqtt_msg, sizeof(MQTT_msg), OSAL_WAIT_FOREVER);
                if (ret != 0) {
                    printf("ret = %#x\r\n", ret);
                    // osal_kfree(&mqtt_msg);  TODO 静态变量
                }else{ 
                    up_sem--;
                    printf("osal_msg_queue_write_copy's ret = %#x\r\n", ret);
                }
            }else printf("full,we dont have place for you !!!!!!!!!\n\n\n");


        }else printf("now flag is 0\n\n");

        printf("now is MPU6050_Shoushi_init\n\n\n");
        
        printf("MPU6050_Shoushi_ini over\n\n\n");
       
        printf("test_mpu6050 over\n\n\n");
        // 打印传感器数据
        static char templine[9][20] = {0};

        snprintf(templine[0], sizeof(templine[0]),"%.2f, ", mqtt_msg.data.sensor.acc_x);
        snprintf(templine[1], sizeof(templine[1]),"%.2f, ", mqtt_msg.data.sensor.acc_y);
        snprintf(templine[2], sizeof(templine[2]),"%.2f\n", mqtt_msg.data.sensor.acc_z);
        snprintf(templine[3], sizeof(templine[3]),"%.2f, ", mqtt_msg.data.sensor.gyro_x);
        snprintf(templine[4], sizeof(templine[4]),"%.2f, ", mqtt_msg.data.sensor.gyro_y);
        snprintf(templine[5], sizeof(templine[5]),"%.2f\n", mqtt_msg.data.sensor.gyro_z);
        snprintf(templine[6], sizeof(templine[6]),"%.2f, ", mqtt_msg.data.euler.pitch);
        snprintf(templine[7], sizeof(templine[7]),"%.2f, ", mqtt_msg.data.euler.roll);
        snprintf(templine[8], sizeof(templine[8]),"%.2f\n", mqtt_msg.data.euler.yaw);

        printf("Acc: X=%s, Y=%s, Z=%s\n ", 
               templine[0], templine[1], templine[2]);
        printf("Gyro: X=%s, Y=%s, Z=%s\n ", 
               templine[3], templine[4], templine[5]);
        printf("Angle: P=%s, R=%s, Y=%s\n",
               templine[6], templine[7], templine[8]);

        
        for(int i=0;i<3;i++) data[i]=mqtt_msg.channel_pressure[i];
        data[3]=mqtt_msg.data.sensor.acc_x*1000;
        data[4]=mqtt_msg.data.sensor.acc_y*1000;
        data[5]=mqtt_msg.data.sensor.acc_z*1000;
        data[6]=mqtt_msg.data.sensor.gyro_x*1000;
        data[7]=mqtt_msg.data.sensor.gyro_y*1000;
        data[8]=mqtt_msg.data.sensor.gyro_z*1000;
        data[9]=mqtt_msg.data.euler.pitch*1000;
        data[10]=mqtt_msg.data.euler.roll*1000;
        data[11]=mqtt_msg.data.euler.yaw*1000;
        printf("data: %d %d %d %d %d %d %d %d %d %d %d %d\n\n\n\n\n\n",
       data[0], data[1], data[2], data[3], data[4], data[5],
       data[6], data[7], data[8], data[9], data[10], data[11]);


        // uint8_t data[] = {0x22, 0x22, 0x33, 0x44};
        uint16_t len = sizeof(data);
        ssapc_write_param_t param = {0};
        param.handle = g_find_service_result.start_hdl;
        param.type = SSAP_PROPERTY_TYPE_VALUE;
        param.data_len = len;
        param.data = data;
        int sle_test=ssapc_write_cmd(0,0,&param);//客户端写请求
        printf("sle write result is %x\n\n\n\n\n\n\n",sle_test);
        osDelay(100); // 100ms间隔
        }
}
    

// void client_send_thread_function(void)
// {
//     sle_speed_init_client();
//     while (1) {
//         uint16_t len = sizeof(data);
//         ssapc_write_param_t param = {0};
//         param.handle = g_find_service_result.start_hdl;
//         param.type = SSAP_PROPERTY_TYPE_VALUE;
//         param.data_len = len;
//         param.data = data;
        
        
//         int ret = ssapc_write_req(0, 0, &param);
//         osal_printk("Client send ret: 0x%x\n\n\n\n\n",ret);
        
//         osal_msleep(1000); // 每秒发送一次
//     }
// }

static void mqtt_sample_entry(void)
{
    uint32_t ret;
    uapi_watchdog_disable();
    ret = osal_msg_queue_create("name", MSG_QUEUE_SIZE, &g_msg_queue, 0, MSG_MAX_LEN);
    if (ret != OSAL_SUCCESS) {
        printf("create queue failure!,error:%x\n", ret);
    }
    printf("create the queue success! queue_id = %d\n", g_msg_queue);  // queue_id = 1
    osal_task *env_task_handle = NULL;
    osal_task *task_handle_sleclient = NULL;
    osal_kthread_lock();
    env_task_handle =
    osal_kthread_create((osal_kthread_handler)environment_task_entry, 0, "EnvDemoTask", MQTT_STA_TASK_STACK_SIZE);
    if (env_task_handle != NULL) {
        osal_kthread_set_priority(env_task_handle,23);
        osal_kfree(env_task_handle);
    }
    task_handle_sleclient = osal_kthread_create((osal_kthread_handler)sle_speed_init_client, 0, "RadarTask", SLE_SPEED_STACK_SIZE);
    if (task_handle_sleclient != NULL) {
        osal_kthread_set_priority(task_handle_sleclient,23);
        osal_kfree(task_handle_sleclient);
    }
    osal_kthread_unlock();
}

/* Run the udp_client_sample_task. */
app_run(mqtt_sample_entry);