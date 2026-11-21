
                       
idf_component_register(SRCS 
"imu_datalogger.c" 
"src/imu.c" 
"src/nvs.c" 
"src/gpio_module.c"
"src/uart.c"
"src/sd_card.c"
"src/lsm6ds3.c"
"src/i2c_module.c"
"src/datalogging.c"
"src/FusionAhrs.c"
"src/FusionBias.c"
"src/FusionCompass.c"
"src/haptics_lib.c"
"src/esp_max30102.c"
"src/TaskBLE.c"
"src/TaskGPIO.c"
"src/TaskUART.c"
"src/TaskSensors.c"
"src/TaskSensorFusion.c"
"src/TaskHaptics.c"
"src/TaskSDCard.c"
INCLUDE_DIRS "." 
"./include"
                    )

littlefs_create_partition_image(storage haptics_littlefs/littlefs_data FLASH_IN_PROJECT)
