#===============================================================================
# @brief    cmake file
# Copyright (c) CompanyNameMagicTag 2023-2023. All rights reserved.
#===============================================================================
if(DEFINED CONFIG_SAMPLE_SUPPORT_GAIT_DEMO)
    add_subdirectory_if_exist(gait_demo)
endif()

if(DEFINED CONFIG_SAMPLE_SUPPORT_INSOLE_DEMO)
    add_subdirectory_if_exist(insole_demo)
endif()

if(DEFINED CONFIG_SAMPLE_SUPPORT_MPU6050_DEMO)
    add_subdirectory_if_exist(mpu6050_demo)
endif()

if(DEFINED CONFIG_SAMPLE_SUPPORT_MQTT)
    add_subdirectory_if_exist(mqtt)
endif()

if(DEFINED CONFIG_SAMPLE_SUPPORT_STA_SAMPLE)
    add_subdirectory_if_exist(sta_sample)
endif()

if(DEFINED CONFIG_SAMPLE_SUPPORT_SOFTAP_SAMPLE)
    add_subdirectory_if_exist(softap_sample)
endif()

if(DEFINED CONFIG_SAMPLE_SUPPORT_UDP_CLIENT_SAMPLE)
    add_subdirectory_if_exist(udp_client)
endif()

set(SOURCES "${SOURCES}" PARENT_SCOPE)
set(PUBLIC_HEADER "${PUBLIC_HEADER}" PARENT_SCOPE)