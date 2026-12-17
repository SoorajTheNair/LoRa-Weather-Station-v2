################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/sx126x_driver-master/src/lr_fhss_mac.c \
../Drivers/sx126x_driver-master/src/sx126x.c \
../Drivers/sx126x_driver-master/src/sx126x_bpsk.c \
../Drivers/sx126x_driver-master/src/sx126x_driver_version.c \
../Drivers/sx126x_driver-master/src/sx126x_lr_fhss.c 

OBJS += \
./Drivers/sx126x_driver-master/src/lr_fhss_mac.o \
./Drivers/sx126x_driver-master/src/sx126x.o \
./Drivers/sx126x_driver-master/src/sx126x_bpsk.o \
./Drivers/sx126x_driver-master/src/sx126x_driver_version.o \
./Drivers/sx126x_driver-master/src/sx126x_lr_fhss.o 

C_DEPS += \
./Drivers/sx126x_driver-master/src/lr_fhss_mac.d \
./Drivers/sx126x_driver-master/src/sx126x.d \
./Drivers/sx126x_driver-master/src/sx126x_bpsk.d \
./Drivers/sx126x_driver-master/src/sx126x_driver_version.d \
./Drivers/sx126x_driver-master/src/sx126x_lr_fhss.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/sx126x_driver-master/src/%.o Drivers/sx126x_driver-master/src/%.su Drivers/sx126x_driver-master/src/%.cyclo: ../Drivers/sx126x_driver-master/src/%.c Drivers/sx126x_driver-master/src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32L432xx -c -I../Core/Inc -I../Drivers/sx126x_driver-master/src -I../Drivers/STM32L4xx_HAL_Driver/Inc -I../Drivers/STM32L4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32L4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-sx126x_driver-2d-master-2f-src

clean-Drivers-2f-sx126x_driver-2d-master-2f-src:
	-$(RM) ./Drivers/sx126x_driver-master/src/lr_fhss_mac.cyclo ./Drivers/sx126x_driver-master/src/lr_fhss_mac.d ./Drivers/sx126x_driver-master/src/lr_fhss_mac.o ./Drivers/sx126x_driver-master/src/lr_fhss_mac.su ./Drivers/sx126x_driver-master/src/sx126x.cyclo ./Drivers/sx126x_driver-master/src/sx126x.d ./Drivers/sx126x_driver-master/src/sx126x.o ./Drivers/sx126x_driver-master/src/sx126x.su ./Drivers/sx126x_driver-master/src/sx126x_bpsk.cyclo ./Drivers/sx126x_driver-master/src/sx126x_bpsk.d ./Drivers/sx126x_driver-master/src/sx126x_bpsk.o ./Drivers/sx126x_driver-master/src/sx126x_bpsk.su ./Drivers/sx126x_driver-master/src/sx126x_driver_version.cyclo ./Drivers/sx126x_driver-master/src/sx126x_driver_version.d ./Drivers/sx126x_driver-master/src/sx126x_driver_version.o ./Drivers/sx126x_driver-master/src/sx126x_driver_version.su ./Drivers/sx126x_driver-master/src/sx126x_lr_fhss.cyclo ./Drivers/sx126x_driver-master/src/sx126x_lr_fhss.d ./Drivers/sx126x_driver-master/src/sx126x_lr_fhss.o ./Drivers/sx126x_driver-master/src/sx126x_lr_fhss.su

.PHONY: clean-Drivers-2f-sx126x_driver-2d-master-2f-src

