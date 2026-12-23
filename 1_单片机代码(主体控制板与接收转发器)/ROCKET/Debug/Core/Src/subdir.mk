################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/atk_mw1278d.c \
../Core/Src/atk_mw1278d_uart.c \
../Core/Src/gps_uart2.c \
../Core/Src/gy91_spi.c \
../Core/Src/i2c.c \
../Core/Src/main.c \
../Core/Src/oled.c \
../Core/Src/stm32f1xx_hal_msp.c \
../Core/Src/stm32f1xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c \
../Core/Src/system_stm32f1xx.c 

OBJS += \
./Core/Src/atk_mw1278d.o \
./Core/Src/atk_mw1278d_uart.o \
./Core/Src/gps_uart2.o \
./Core/Src/gy91_spi.o \
./Core/Src/i2c.o \
./Core/Src/main.o \
./Core/Src/oled.o \
./Core/Src/stm32f1xx_hal_msp.o \
./Core/Src/stm32f1xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o \
./Core/Src/system_stm32f1xx.o 

C_DEPS += \
./Core/Src/atk_mw1278d.d \
./Core/Src/atk_mw1278d_uart.d \
./Core/Src/gps_uart2.d \
./Core/Src/gy91_spi.d \
./Core/Src/i2c.d \
./Core/Src/main.d \
./Core/Src/oled.d \
./Core/Src/stm32f1xx_hal_msp.d \
./Core/Src/stm32f1xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d \
./Core/Src/system_stm32f1xx.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xB -c -I../Core/Inc -I../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -I../Drivers/STM32F1xx_HAL_Driver/Inc -I../Drivers/CMSIS/Device/ST/STM32F1xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/atk_mw1278d.cyclo ./Core/Src/atk_mw1278d.d ./Core/Src/atk_mw1278d.o ./Core/Src/atk_mw1278d.su ./Core/Src/atk_mw1278d_uart.cyclo ./Core/Src/atk_mw1278d_uart.d ./Core/Src/atk_mw1278d_uart.o ./Core/Src/atk_mw1278d_uart.su ./Core/Src/gps_uart2.cyclo ./Core/Src/gps_uart2.d ./Core/Src/gps_uart2.o ./Core/Src/gps_uart2.su ./Core/Src/gy91_spi.cyclo ./Core/Src/gy91_spi.d ./Core/Src/gy91_spi.o ./Core/Src/gy91_spi.su ./Core/Src/i2c.cyclo ./Core/Src/i2c.d ./Core/Src/i2c.o ./Core/Src/i2c.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/oled.cyclo ./Core/Src/oled.d ./Core/Src/oled.o ./Core/Src/oled.su ./Core/Src/stm32f1xx_hal_msp.cyclo ./Core/Src/stm32f1xx_hal_msp.d ./Core/Src/stm32f1xx_hal_msp.o ./Core/Src/stm32f1xx_hal_msp.su ./Core/Src/stm32f1xx_it.cyclo ./Core/Src/stm32f1xx_it.d ./Core/Src/stm32f1xx_it.o ./Core/Src/stm32f1xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su ./Core/Src/system_stm32f1xx.cyclo ./Core/Src/system_stm32f1xx.d ./Core/Src/system_stm32f1xx.o ./Core/Src/system_stm32f1xx.su

.PHONY: clean-Core-2f-Src

