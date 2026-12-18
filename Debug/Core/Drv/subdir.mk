################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Drv/btn.c \
../Core/Drv/encoder.c \
../Core/Drv/imu.c \
../Core/Drv/lcd.c \
../Core/Drv/led.c \
../Core/Drv/log.c \
../Core/Drv/motor.c \
../Core/Drv/sysinfo.c \
../Core/Drv/ultrasonic.c \
../Core/Drv/vmon.c 

OBJS += \
./Core/Drv/btn.o \
./Core/Drv/encoder.o \
./Core/Drv/imu.o \
./Core/Drv/lcd.o \
./Core/Drv/led.o \
./Core/Drv/log.o \
./Core/Drv/motor.o \
./Core/Drv/sysinfo.o \
./Core/Drv/ultrasonic.o \
./Core/Drv/vmon.o 

C_DEPS += \
./Core/Drv/btn.d \
./Core/Drv/encoder.d \
./Core/Drv/imu.d \
./Core/Drv/lcd.d \
./Core/Drv/led.d \
./Core/Drv/log.d \
./Core/Drv/motor.d \
./Core/Drv/sysinfo.d \
./Core/Drv/ultrasonic.d \
./Core/Drv/vmon.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Drv/%.o Core/Drv/%.su Core/Drv/%.cyclo: ../Core/Drv/%.c Core/Drv/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I"C:/Users/KCCISTC/Documents/STM/Project/TP_Auto_Balancing_Robot/Core/Drv" -I"C:/Users/KCCISTC/Documents/STM/Project/TP_Auto_Balancing_Robot/Core/App" -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -ftls-model=local-exec -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Drv

clean-Core-2f-Drv:
	-$(RM) ./Core/Drv/btn.cyclo ./Core/Drv/btn.d ./Core/Drv/btn.o ./Core/Drv/btn.su ./Core/Drv/encoder.cyclo ./Core/Drv/encoder.d ./Core/Drv/encoder.o ./Core/Drv/encoder.su ./Core/Drv/imu.cyclo ./Core/Drv/imu.d ./Core/Drv/imu.o ./Core/Drv/imu.su ./Core/Drv/lcd.cyclo ./Core/Drv/lcd.d ./Core/Drv/lcd.o ./Core/Drv/lcd.su ./Core/Drv/led.cyclo ./Core/Drv/led.d ./Core/Drv/led.o ./Core/Drv/led.su ./Core/Drv/log.cyclo ./Core/Drv/log.d ./Core/Drv/log.o ./Core/Drv/log.su ./Core/Drv/motor.cyclo ./Core/Drv/motor.d ./Core/Drv/motor.o ./Core/Drv/motor.su ./Core/Drv/sysinfo.cyclo ./Core/Drv/sysinfo.d ./Core/Drv/sysinfo.o ./Core/Drv/sysinfo.su ./Core/Drv/ultrasonic.cyclo ./Core/Drv/ultrasonic.d ./Core/Drv/ultrasonic.o ./Core/Drv/ultrasonic.su ./Core/Drv/vmon.cyclo ./Core/Drv/vmon.d ./Core/Drv/vmon.o ./Core/Drv/vmon.su

.PHONY: clean-Core-2f-Drv

