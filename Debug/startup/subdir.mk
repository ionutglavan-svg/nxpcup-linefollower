################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../startup/boot_multicore_slave.c \
../startup/startup_mcxn947_cm33_core0.c 

C_DEPS += \
./startup/boot_multicore_slave.d \
./startup/startup_mcxn947_cm33_core0.d 

OBJS += \
./startup/boot_multicore_slave.o \
./startup/startup_mcxn947_cm33_core0.o 


# Each subdirectory must supply rules for building sources it contributes
startup/%.o: ../startup/%.c startup/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: MCU C Compiler'
	arm-none-eabi-gcc -std=gnu99 -D__REDLIB__ -DCPU_MCXN947VDF -DCPU_MCXN947VDF_cm33 -DCPU_MCXN947VDF_cm33_core0 -DMCUXPRESSO_SDK -DSDK_DEBUGCONSOLE=0 -DMCUX_META_BUILD -DMCXN947_cm33_core0_SERIES -DCR_INTEGER_PRINTF -DPRINTF_FLOAT_ENABLE=0 -D__MCUXPRESSO -D__USE_CMSIS -DDEBUG -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\drivers" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\CMSIS" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\CMSIS\m-profile" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\device" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\device\periph" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\utilities" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\utilities\str" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\utilities\debug_console_lite" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\component\uart" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\CMSIS_driver\Include" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\board" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\source" -I"E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\include" -O0 -fno-common -g3 -gdwarf-4 -mcpu=cortex-m33 -c -ffunction-sections -fdata-sections -fno-builtin -imacros "E:\NXP\Workspace\nxpcup-linefollower\nxpcup-linefollower\source\mcux_config.h" -fmerge-constants -fmacro-prefix-map="$(<D)/"= -mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb -D__REDLIB__ -fstack-usage -specs=redlib.specs -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@:%.o=%.o)" -MT"$(@:%.o=%.d)" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


clean: clean-startup

clean-startup:
	-$(RM) ./startup/boot_multicore_slave.d ./startup/boot_multicore_slave.o ./startup/startup_mcxn947_cm33_core0.d ./startup/startup_mcxn947_cm33_core0.o

.PHONY: clean-startup

