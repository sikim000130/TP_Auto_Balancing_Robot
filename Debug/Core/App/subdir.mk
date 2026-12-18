################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/App/app.c \
../Core/App/attitude.c \
../Core/App/bal_ctrl.c \
../Core/App/balance_app.c \
../Core/App/tune.c 

OBJS += \
./Core/App/app.o \
./Core/App/attitude.o \
./Core/App/bal_ctrl.o \
./Core/App/balance_app.o \
./Core/App/tune.o 

C_DEPS += \
./Core/App/app.d \
./Core/App/attitude.d \
./Core/App/bal_ctrl.d \
./Core/App/balance_app.d \
./Core/App/tune.d 


# Each subdirectory must supply rules for building sources it contributes
Core/App/%.o Core/App/%.su Core/App/%.cyclo: ../Core/App/%.c Core/App/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I"C:/Users/KCCISTC/Documents/STM/Project/TP_Auto_Balancing_Robot/Core/Drv" -I"C:/Users/KCCISTC/Documents/STM/Project/TP_Auto_Balancing_Robot/Core/App" -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -ftls-model=local-exec -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-App

clean-Core-2f-App:
	-$(RM) ./Core/App/app.cyclo ./Core/App/app.d ./Core/App/app.o ./Core/App/app.su ./Core/App/attitude.cyclo ./Core/App/attitude.d ./Core/App/attitude.o ./Core/App/attitude.su ./Core/App/bal_ctrl.cyclo ./Core/App/bal_ctrl.d ./Core/App/bal_ctrl.o ./Core/App/bal_ctrl.su ./Core/App/balance_app.cyclo ./Core/App/balance_app.d ./Core/App/balance_app.o ./Core/App/balance_app.su ./Core/App/tune.cyclo ./Core/App/tune.d ./Core/App/tune.o ./Core/App/tune.su

.PHONY: clean-Core-2f-App

