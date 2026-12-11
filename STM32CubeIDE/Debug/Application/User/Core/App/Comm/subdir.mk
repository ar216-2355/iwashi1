################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Comm/CanBus.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Comm/UartComm.c 

OBJS += \
./Application/User/Core/App/Comm/CanBus.o \
./Application/User/Core/App/Comm/UartComm.o 

C_DEPS += \
./Application/User/Core/App/Comm/CanBus.d \
./Application/User/Core/App/Comm/UartComm.d 


# Each subdirectory must supply rules for building sources it contributes
Application/User/Core/App/Comm/CanBus.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Comm/CanBus.c Application/User/Core/App/Comm/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/Comm/UartComm.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Comm/UartComm.c Application/User/Core/App/Comm/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-User-2f-Core-2f-App-2f-Comm

clean-Application-2f-User-2f-Core-2f-App-2f-Comm:
	-$(RM) ./Application/User/Core/App/Comm/CanBus.cyclo ./Application/User/Core/App/Comm/CanBus.d ./Application/User/Core/App/Comm/CanBus.o ./Application/User/Core/App/Comm/CanBus.su ./Application/User/Core/App/Comm/UartComm.cyclo ./Application/User/Core/App/Comm/UartComm.d ./Application/User/Core/App/Comm/UartComm.o ./Application/User/Core/App/Comm/UartComm.su

.PHONY: clean-Application-2f-User-2f-Core-2f-App-2f-Comm

