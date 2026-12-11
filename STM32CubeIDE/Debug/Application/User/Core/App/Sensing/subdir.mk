################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Sensing/CurrentSensor.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Sensing/Encoder.c 

OBJS += \
./Application/User/Core/App/Sensing/CurrentSensor.o \
./Application/User/Core/App/Sensing/Encoder.o 

C_DEPS += \
./Application/User/Core/App/Sensing/CurrentSensor.d \
./Application/User/Core/App/Sensing/Encoder.d 


# Each subdirectory must supply rules for building sources it contributes
Application/User/Core/App/Sensing/CurrentSensor.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Sensing/CurrentSensor.c Application/User/Core/App/Sensing/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/Sensing/Encoder.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Sensing/Encoder.c Application/User/Core/App/Sensing/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-User-2f-Core-2f-App-2f-Sensing

clean-Application-2f-User-2f-Core-2f-App-2f-Sensing:
	-$(RM) ./Application/User/Core/App/Sensing/CurrentSensor.cyclo ./Application/User/Core/App/Sensing/CurrentSensor.d ./Application/User/Core/App/Sensing/CurrentSensor.o ./Application/User/Core/App/Sensing/CurrentSensor.su ./Application/User/Core/App/Sensing/Encoder.cyclo ./Application/User/Core/App/Sensing/Encoder.d ./Application/User/Core/App/Sensing/Encoder.o ./Application/User/Core/App/Sensing/Encoder.su

.PHONY: clean-Application-2f-User-2f-Core-2f-App-2f-Sensing

