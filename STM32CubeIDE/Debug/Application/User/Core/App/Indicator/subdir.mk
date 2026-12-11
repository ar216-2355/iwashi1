################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/BoardId.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/Buzzer.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/GearPulse.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/Melody.c 

OBJS += \
./Application/User/Core/App/Indicator/BoardId.o \
./Application/User/Core/App/Indicator/Buzzer.o \
./Application/User/Core/App/Indicator/GearPulse.o \
./Application/User/Core/App/Indicator/Melody.o 

C_DEPS += \
./Application/User/Core/App/Indicator/BoardId.d \
./Application/User/Core/App/Indicator/Buzzer.d \
./Application/User/Core/App/Indicator/GearPulse.d \
./Application/User/Core/App/Indicator/Melody.d 


# Each subdirectory must supply rules for building sources it contributes
Application/User/Core/App/Indicator/BoardId.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/BoardId.c Application/User/Core/App/Indicator/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/Indicator/Buzzer.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/Buzzer.c Application/User/Core/App/Indicator/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/Indicator/GearPulse.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/GearPulse.c Application/User/Core/App/Indicator/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/Indicator/Melody.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/Indicator/Melody.c Application/User/Core/App/Indicator/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-User-2f-Core-2f-App-2f-Indicator

clean-Application-2f-User-2f-Core-2f-App-2f-Indicator:
	-$(RM) ./Application/User/Core/App/Indicator/BoardId.cyclo ./Application/User/Core/App/Indicator/BoardId.d ./Application/User/Core/App/Indicator/BoardId.o ./Application/User/Core/App/Indicator/BoardId.su ./Application/User/Core/App/Indicator/Buzzer.cyclo ./Application/User/Core/App/Indicator/Buzzer.d ./Application/User/Core/App/Indicator/Buzzer.o ./Application/User/Core/App/Indicator/Buzzer.su ./Application/User/Core/App/Indicator/GearPulse.cyclo ./Application/User/Core/App/Indicator/GearPulse.d ./Application/User/Core/App/Indicator/GearPulse.o ./Application/User/Core/App/Indicator/GearPulse.su ./Application/User/Core/App/Indicator/Melody.cyclo ./Application/User/Core/App/Indicator/Melody.d ./Application/User/Core/App/Indicator/Melody.o ./Application/User/Core/App/Indicator/Melody.su

.PHONY: clean-Application-2f-User-2f-Core-2f-App-2f-Indicator

