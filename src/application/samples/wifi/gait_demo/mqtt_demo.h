#ifndef MQTT_DEMO_H
#define MQTT_DEMO_H

/* ---------- 标准库 ---------- */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdarg.h>
#include <unistd.h>
#include <securec.h>

/* ---------- 硬件抽象层 ---------- */
#include "hal_gpio.h"
#include "i2c.h"
#include "adc.h"
#include "pinctrl.h"
#include "pwm.h"
#include "tcxo.h"
#include "uart.h"
#include "gpio.h"

/* ---------- 操作系统抽象层 ---------- */
#include "cmsis_os2.h"
#include "soc_osal.h"
#include "osal_debug.h"
#include "app_init.h"

/* ---------- 外设驱动 ---------- */
#include "adc_porting.h"

#include "mpu6050.h"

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

/* ---------- 网络组件 ---------- */
#include "wifi_hotspot.h"
#include "wifi_hotspot_config.h"
// #include "wifi_connect.h"
#include "wifi_device_config.h"
#include "lwip/netifapi.h"
#include "lwip/nettool/misc.h"

/* ---------- 平台相关 ---------- */
#include "td_base.h"
#include "td_type.h"

typedef enum {
    EN_MSG_PARS = 1,
    EN_MSG_REPORT = 2,
} en_msg_type_t;

// typedef struct {
//     int msg_type;
//     char temp[10];
//     char humi[10];
//     char *receive_payload;
// } MQTT_msg;//偏打印

typedef struct {
    int msg_type;
    uint8_t  adc_channel[3];    // 存储三个ADC通道
    uint16_t  channel_pressure[3];
    MPU6050_TestData data;
    char *receive_payload;
    uint32_t g_last_write_timestamp;
} MQTT_msg;

void delivered(void *context, MQTTClient_deliveryToken dt);
int msgArrved(void *context, char *topic_name, int topic_len, MQTTClient_message *message);
void connlost(void *context, char *cause);
int mqtt_subscribe(const char *topic);
int mqtt_publish(const char *topic, MQTT_msg *report_msg);
int mqtt_connect(void);
int mqtt_task(void);
void environment_task_entry(void);
#endif