##############################################################################
# GCC check build for the omnicar base controller firmware.
#
#   The Keil project in MDK-ARM/ remains the primary build (it is what gets
#   flashed). This Makefile exists so that the whole firmware - including the
#   USB device stack - can be compiled and linked on Linux without Keil.
#
#   make                     compile + link into build/omnicar_f4.elf
#   make TOOLS=/path/to/dir  use a toolchain located in <dir>/bin
#
# Default toolchain: Ubuntu's gcc-arm-none-eabi unpacked into the user cache
# (apt-get download gcc-arm-none-eabi binutils-arm-none-eabi \
#                 libnewlib-arm-none-eabi libnewlib-dev ; dpkg -x ...).
#
# All paths below are relative to the project root; `make -C gcc` re-enters
# from the parent directory automatically.
##############################################################################

ifeq ($(notdir $(CURDIR)),gcc)
# Invoked from inside gcc/: re-enter from the project root with the same goal(s).
.PHONY: reenter
reenter:
	@$(MAKE) -C .. -f gcc/Makefile $(if $(MAKECMDGOALS),$(MAKECMDGOALS),all)
%:
	@$(MAKE) -C .. -f gcc/Makefile $*
else

TOOLS     ?= $(HOME)/.cache/arm-none-eabi-ubuntu/usr
BIN       := $(TOOLS)/bin
CC        := $(BIN)/arm-none-eabi-gcc
AS        := $(BIN)/arm-none-eabi-gcc -x assembler-with-cpp
CP        := $(BIN)/arm-none-eabi-objcopy
SZ        := $(BIN)/arm-none-eabi-size

BUILD     := gcc/build
MAKEFILE  := $(firstword $(MAKEFILE_LIST))
TARGET    := $(BUILD)/omnicar_f4

C_SOURCES := $(wildcard Core/Src/*.c) \
             USB_DEVICE/App/usb_device.c USB_DEVICE/App/usbd_conf.c \
             USB_DEVICE/App/usbd_desc.c USB_DEVICE/App/usbd_cdc_if.c \
             Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c \
             Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c \
             Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c \
             Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd_ex.c \
             Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c

ASM_SOURCES := Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/gcc/startup_stm32f407xx.s

C_DEFS := -DUSE_HAL_DRIVER -DSTM32F407xx -DUSE_USBD_FS
C_INC  := -ICore/Inc \
          -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
          -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include \
          -IUSB_DEVICE/App -IUSB_DEVICE/Target \
          -IMiddlewares/ST/STM32_USB_Device_Library/Core/Inc \
          -IMiddlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc

# Ubuntu's cross toolchain looks for newlib under /usr when it is installed
# system-wide; when it is unpacked elsewhere the paths below make it relocatable.
NEWLIB_INC := $(TOOLS)/include/newlib
NEWLIB_LIB := $(TOOLS)/lib/arm-none-eabi/newlib/thumb/v7e-m+fp/hard

MCU := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
OPT := -O2 -g3

# The new, project-specific code is held to the stricter warning level.
STRICT := Core/Src/protocol.c Core/Src/host_link.c Core/Src/bmi088.c \
          Core/Src/battery.c Core/Src/rc_monitor.c Core/Src/main.c Core/Src/pid.c \
          Core/Src/can.c USB_DEVICE/App/usb_device.c USB_DEVICE/App/usbd_conf.c \
          USB_DEVICE/App/usbd_desc.c USB_DEVICE/App/usbd_cdc_if.c
STRICT_OBJS := $(addprefix $(BUILD)/,$(STRICT:.c=.o))

CFLAGS  := $(MCU) $(OPT) -Wall -Wextra -Wno-unused-parameter -ffunction-sections -fdata-sections \
           -fno-common -isystem $(NEWLIB_INC) $(C_DEFS) $(C_INC) -MMD -MP
# Legacy files (rc.c/can.h/motor.h are GBK encoded) : invalid UTF-8 in comments is harmless.
LEGACY_UTF8 := Core/Src/rc.c Core/Src/motor.c Core/Src/can.c Core/Src/pid.c Core/Src/main.c
LEGACY_OBJS := $(addprefix $(BUILD)/,$(LEGACY_UTF8:.c=.o))
$(LEGACY_OBJS): CFLAGS += -Wno-invalid-utf8
$(STRICT_OBJS): CFLAGS += -Werror

ASFLAGS := $(MCU) $(OPT) -Wall -fdata-sections -ffunction-sections
LDSCRIPT := gcc/STM32F407IGTx_FLASH.ld
LDFLAGS := $(MCU) -T$(LDSCRIPT) -isystem $(NEWLIB_INC) -B$(NEWLIB_LIB)/ \
           --specs=nano.specs --specs=nosys.specs \
           -Wl,-Map=$(TARGET).map,--cref -Wl,--gc-sections -Wl,--print-memory-usage

OBJS := $(addprefix $(BUILD)/,$(C_SOURCES:.c=.o))
OBJS += $(addprefix $(BUILD)/,$(ASM_SOURCES:.s=.o))
DEPS := $(OBJS:.o=.d)

.PHONY: all clean size

all: $(BUILD)/omnicar_f4.elf $(BUILD)/omnicar_f4.bin size

$(BUILD)/%.o: %.c $(MAKEFILE)
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD)/%.o: %.s $(MAKEFILE)
	@mkdir -p $(dir $@)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD)/omnicar_f4.elf: $(OBJS) $(LDSCRIPT)
	$(CC) $(OBJS) $(LDFLAGS) -o $@

$(BUILD)/omnicar_f4.bin: $(BUILD)/omnicar_f4.elf
	$(CP) -O binary -S $< $@

size: $(BUILD)/omnicar_f4.elf
	$(SZ) $(BUILD)/omnicar_f4.elf

clean:
	rm -rf $(BUILD)

-include $(DEPS)

endif # CURDIR != gcc
