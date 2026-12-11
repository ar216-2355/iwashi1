################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/BldcMotor.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/BrushedMotor.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/GateDriver.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/HapticKnob.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/PositionCtrl.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/Servo.c \
/Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/ServoParams.c 

OBJS += \
./Application/User/Core/App/MotorCtrl/BldcMotor.o \
./Application/User/Core/App/MotorCtrl/BrushedMotor.o \
./Application/User/Core/App/MotorCtrl/GateDriver.o \
./Application/User/Core/App/MotorCtrl/HapticKnob.o \
./Application/User/Core/App/MotorCtrl/PositionCtrl.o \
./Application/User/Core/App/MotorCtrl/Servo.o \
./Application/User/Core/App/MotorCtrl/ServoParams.o 

C_DEPS += \
./Application/User/Core/App/MotorCtrl/BldcMotor.d \
./Application/User/Core/App/MotorCtrl/BrushedMotor.d \
./Application/User/Core/App/MotorCtrl/GateDriver.d \
./Application/User/Core/App/MotorCtrl/HapticKnob.d \
./Application/User/Core/App/MotorCtrl/PositionCtrl.d \
./Application/User/Core/App/MotorCtrl/Servo.d \
./Application/User/Core/App/MotorCtrl/ServoParams.d 


# Each subdirectory must supply rules for building sources it contributes
Application/User/Core/App/MotorCtrl/BldcMotor.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/BldcMotor.c Application/User/Core/App/MotorCtrl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/MotorCtrl/BrushedMotor.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/BrushedMotor.c Application/User/Core/App/MotorCtrl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/MotorCtrl/GateDriver.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/GateDriver.c Application/User/Core/App/MotorCtrl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/MotorCtrl/HapticKnob.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/HapticKnob.c Application/User/Core/App/MotorCtrl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/MotorCtrl/PositionCtrl.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/PositionCtrl.c Application/User/Core/App/MotorCtrl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/MotorCtrl/Servo.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/Servo.c Application/User/Core/App/MotorCtrl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"
Application/User/Core/App/MotorCtrl/ServoParams.o: /Users/saitoureiji/STM32CubeIDE/workspace_1.17.0/iwashi1/Core/Src/App/MotorCtrl/ServoParams.c Application/User/Core/App/MotorCtrl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../../Core/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc -I../../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-User-2f-Core-2f-App-2f-MotorCtrl

clean-Application-2f-User-2f-Core-2f-App-2f-MotorCtrl:
	-$(RM) ./Application/User/Core/App/MotorCtrl/BldcMotor.cyclo ./Application/User/Core/App/MotorCtrl/BldcMotor.d ./Application/User/Core/App/MotorCtrl/BldcMotor.o ./Application/User/Core/App/MotorCtrl/BldcMotor.su ./Application/User/Core/App/MotorCtrl/BrushedMotor.cyclo ./Application/User/Core/App/MotorCtrl/BrushedMotor.d ./Application/User/Core/App/MotorCtrl/BrushedMotor.o ./Application/User/Core/App/MotorCtrl/BrushedMotor.su ./Application/User/Core/App/MotorCtrl/GateDriver.cyclo ./Application/User/Core/App/MotorCtrl/GateDriver.d ./Application/User/Core/App/MotorCtrl/GateDriver.o ./Application/User/Core/App/MotorCtrl/GateDriver.su

.PHONY: clean-Application-2f-User-2f-Core-2f-App-2f-MotorCtrl

