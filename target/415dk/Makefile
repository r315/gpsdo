######################################
# target
######################################
TARGET ?=gpsdo
BOARD  ?=BOARD_DK415
#######################################
# Features
#######################################
FEATURE_ENABLE +=ENABLE_SERIAL2
FEATURE_ENABLE +=ENABLE_SERIAL3
FEATURE_ENABLE +=ENABLE_I2C
FEATURE_ENABLE +=ENABLE_DAC
FEATURE_ENABLE +=ENABLE_CFD
#FEATURE_ENABLE +=ENABLE_SPI
FEATURE_ENABLE +=ENABLE_ADC
FEATURE_ENABLE +=ENABLE_CLI ENABLE_CLI_COLOR
FEATURE_ENABLE +=ENABLE_GPS
FEATURE_ENABLE +=ENABLE_PPS
FEATURE_ENABLE +=ENABLE_IOEXPANDER
FEATURE_ENABLE +=ENABLE_COUNT
FEATURE_ENABLE +=ENABLE_CLOCK_GEN
#FEATURE_ENABLE +=ENABLE_BUZZER
#FEATURE_ENABLE +=ENABLE_EEPROM
FEATURE_ENABLE +=ENABLE_DEBUG
FEATURE_ENABLE +=ENABLE_DEBUG_BOARD
#FEATURE_ENABLE +=ENABLE_DEBUG_APP
FEATURE_ENABLE +=ENABLE_VCP ENABLE_VCP_DUAL
#######################################
# paths
#######################################

PROJECT_DIR 	?=.
TARGET_DIR 		:=$(CURDIR)
BUILD_DIR   	:=$(PROJECT_DIR)/build/dk415
APP_PATH    	?=$(PROJECT_DIR)/app
MIDDLEWARE_PATH =$(PROJECT_DIR)/Middlewares
LIBEMB_PATH 	=$(MIDDLEWARE_PATH)/libemb
DRIVER_PATH 	=$(LIBEMB_PATH)/drv
DRIVER_COMPONENT_PATH =$(LIBEMB_PATH)/component
CMSIS_PATH 		=$(LIBEMB_PATH)/CMSIS
FREERTOS_PATH 	=$(MIDDLEWARE_PATH)/FreeRTOS
USBSTACK_PATH 	=$(MIDDLEWARE_PATH)/USB

#######################################
# Includes
#######################################
C_INCLUDES = \
$(LIBEMB_PATH)/lib/inc \
$(LIBEMB_PATH)/drv/inc \
$(LIBEMB_PATH)/CMSIS/Core/Include \
$(LIBEMB_PATH)/CMSIS/Device/ARTERY/AT32F4xx/inc \
$(LIBEMB_PATH)/component/display \
$(TARGET_DIR)/inc \
$(DRIVER_SOC_PATH)/inc \
$(DRIVER_COMPONENT_PATH) \
$(LIB_MULTIPROTOCOL_PATH) \
$(APP_PATH) \
$(MIDDLEWARE_PATH)/cli-simple \
$(FREERTOS_PATH)/include \
$(FREERTOS_PATH)/portable/GCC/ARM_CM3 \
$(USBSTACK_PATH)/usb_drivers/inc \
$(USBSTACK_PATH)/usbd_class/cdc \
$(DRIVER_COMPONENT_PATH)/clock_gen/si5351 \

AS_INCLUDES =\

######################################
# Sources
######################################
TARGET_SOURCES = \
$(CMSIS_PATH)/Device/ARTERY/AT32F4xx/src/startup_at32f415cbt7.c\
$(CMSIS_PATH)/Device/ARTERY/AT32F4xx/src/system_at32f4xx.c\
$(TARGET_DIR)/src/board_dk415.c \

DRV_SOURCES = \
$(DRIVER_PATH)/clock/clock_at32f4xx.c \
$(DRIVER_PATH)/uart/uart_at32f4xx.c \
$(DRIVER_PATH)/gpio/gpio_at32f4xx.c \
$(DRIVER_PATH)/wdt/wdt_at32f4xx.c \
$(DRIVER_PATH)/dma/dma_at32f4xx.c \

FREERTOS = \
$(FREERTOS_PATH)/tasks.c \
$(FREERTOS_PATH)/queue.c \
$(FREERTOS_PATH)/list.c \
$(FREERTOS_PATH)/timers.c \
$(FREERTOS_PATH)/portable/GCC/ARM_CM3/port.c \
$(FREERTOS_PATH)/portable/MemMang/heap_4.c \

USBSTACK =\
$(USBSTACK_PATH)/usb_drivers/src/usb_core.c \
$(USBSTACK_PATH)/usb_drivers/src/usbd_core.c \
$(USBSTACK_PATH)/usb_drivers/src/usbd_int.c \
$(USBSTACK_PATH)/usb_drivers/src/usbd_sdr.c \

LIB_SOURCES = \

APP_SOURCES = \
$(APP_PATH)/app.c \

ifneq ($(filter ENABLE_VCP_DUAL, $(FEATURE_ENABLE)),)
USBSTACK +=$(USBSTACK_PATH)/usbd_class/cdc/cdc_dual_class.c
USBSTACK +=$(USBSTACK_PATH)/usbd_class/cdc/cdc_dual_desc.c
else
USBSTACK +=$(USBSTACK_PATH)/usbd_class/cdc/cdc_class.c
USBSTACK +=$(USBSTACK_PATH)/usbd_class/cdc/cdc_desc.c
endif

ifneq ($(filter ENABLE_VCP, $(FEATURE_ENABLE)),)
USBSTACK +=$(DRIVER_PATH)/usb/usb_at32f4xx.c
LIBS +=-lusbcdcdual
endif

ifneq ($(filter ENABLE_DEBUG, $(FEATURE_ENABLE)),)
LIB_SOURCES +=$(LIBEMB_PATH)/lib/src/debug.c
LIB_SOURCES +=$(LIBEMB_PATH)/lib/src/strfunc.c
endif

ifneq ($(filter ENABLE_I2C, $(FEATURE_ENABLE)),)
DRV_SOURCES +=$(DRIVER_PATH)/i2c/i2c_at32f4xx.c
endif

ifneq ($(filter ENABLE_SPI, $(FEATURE_ENABLE)),)
DRV_SOURCES +=$(DRIVER_PATH)/spi/spi_at32f4xx.c
endif

ifneq ($(filter ENABLE_CLI, $(FEATURE_ENABLE)),)
LIB_SOURCES +=$(MIDDLEWARE_PATH)/cli-simple/cli_simple.c
endif

ifneq ($(filter ENABLE_GPS, $(FEATURE_ENABLE)),)
APP_SOURCES +=$(APP_PATH)/gps.c
endif

ifneq ($(filter ENABLE_IOEXPANDER, $(FEATURE_ENABLE)),)
DRV_SOURCES +=$(DRIVER_COMPONENT_PATH)/io_expander/pca9538.c
endif

ifneq ($(filter ENABLE_FLS_EEPROM, $(FEATURE_ENABLE)),)
LIB_SOURCES +=$(LIBEMB_PATH)/lib/src/nvdata.c
endif

ifneq ($(filter ENABLE_CLOCK_GEN, $(FEATURE_ENABLE)),)
LIB_SOURCES +=$(APP_PATH)/clock_gen.c
DRV_SOURCES +=$(DRIVER_COMPONENT_PATH)/clock_gen/si5351/si5351.c
endif

C_SOURCES = \
$(TARGET_SOURCES) \
$(DRV_SOURCES) \
$(LIB_SOURCES) \
$(APP_SOURCES) \

CPP_SOURCES = \

LDSCRIPT :=AT32F415x8.ld

#######################################
# Objects
#######################################

OBJECTS = $(addprefix $(BUILD_DIR)/, $(notdir $(C_SOURCES:.c=.o)))
OBJECTS += $(addprefix $(BUILD_DIR)/, $(notdir $(CPP_SOURCES:.cpp=.obj)))

LIBUSB_OBJ += $(addprefix $(BUILD_DIR)/, $(notdir $(USBSTACK:.c=.o)))
LIBFREERTOS_OBJ += $(addprefix $(BUILD_DIR)/, $(notdir $(FREERTOS:.c=.o)))

vpath %.c $(sort $(dir $(USBSTACK))) %.c $(sort $(dir $(FREERTOS)))
vpath %.c $(sort $(dir $(C_SOURCES))) %.cpp $(sort $(dir $(CPP_SOURCES)))

#######################################
# Misc
#######################################

C_DEFS +=\
$(BOARD) \
$(DEVICE) \
$(FEATURE_ENABLE) \
HSE_VALUE=10000000UL \
$(VERSION) \
"UNUSED(__X)=(void)__X" \
UART_RX_MODE=UART_MODE_INT \
SI5351_XTAL_FREQ=24000000 \

#######################################
# CFLAGS
#######################################

DEVICE =AT32F415CBT7
CORE =cortex-m4
MCU =-mcpu=$(CORE) -mthumb

ifdef RELEASE
GIT_TAG :=$(shell git describe --abbrev=0 --tags 2>/dev/null || true)
VERSION :=VERSION_STRING=\"$(GIT_TAG)\"
OPT   =-Os -Wall -Wextra
else
OPT   =-O0 -g -gdwarf-2 -Wall -Wextra
endif

ifndef V
VERBOSE =@
endif

ASFLAGS  =$(MCU) $(AS_DEFS) $(AS_INCLUDES) $(OPT) -fdata-sections -ffunction-sections
CFLAGS   =$(MCU) $(OPT) $(addprefix -D, $(C_DEFS)) $(addprefix -I, $(C_INCLUDES)) -fdata-sections -ffunction-sections -fno-builtin -std=gnu11
CPPFLAGS =$(MCU) $(OPT) $(addprefix -D, $(C_DEFS)) $(addprefix -I, $(C_INCLUDES)) -fdata-sections -ffunction-sections -fno-unwind-tables -fno-exceptions -fno-rtti -fno-builtin
LDFLAGS  =$(MCU) $(SPECS) -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,-gc-sections,-cref

CFLAGS +=-MMD -MP
#CFLAGS += -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@:%.o=%.d)" -Wa,-a,-ad,-alms=$(BUILD_DIR)/$(notdir $(<:.c=.lst))
#######################################
# Libraries
#######################################

LIBDIR =-L$(BUILD_DIR)
ifdef SEMIHOSTING
SPECS =--specs=rdimon.specs
LDLIBS =-nostartfiles -lc -lrdimon
else
SPECS +=--specs=nano.specs
LIBS +=-lfreertos -lm
endif

#######################################
# Tool binaries
#######################################
PREFIX = arm-none-eabi-
CC  =$(PREFIX)gcc
CPP =$(PREFIX)g++
AS  =$(PREFIX)gcc -x assembler-with-cpp
LD  =$(PREFIX)gcc
AR  =$(PREFIX)ar
SZ  =$(PREFIX)size
OBJCOPY =$(PREFIX)objcopy
OBJDUMP =$(PREFIX)objdump
HEX = $(OBJCOPY) -O ihex
BIN = $(OBJCOPY) -O binary -S

ifeq ($(shell uname -s), Linux)
JLK =JLinkExe
else
JLK =JLink
endif

#######################################
# Rules
#######################################
all: \
$(BUILD_DIR) \
$(BUILD_DIR)/libusbcdcdual.a \
$(BUILD_DIR)/libfreertos.a \
$(BUILD_DIR)/$(TARGET).elf \
size \
Makefile

bin: $(BUILD_DIR)/$(TARGET).bin

program-jlink: $(BUILD_DIR)/$(TARGET).jlink
	$(VERBOSE)$(JLK) -device $(DEVICE) -if SWD -speed auto -CommanderScript $<

$(BUILD_DIR)/$(TARGET).jlink: $(BUILD_DIR)/$(TARGET).bin
	@echo "Creating Jlink configuration file"
	@echo "loadfile $< 0x08000000" > $@
	@echo "r" >> $@
	@echo "q" >> $@

program-stlink: $(BUILD_DIR)/$(TARGET).elf
	$(VERBOSE)openocd -f interface/stlink.cfg -f target/artery/at32f4x.cfg -c "program $(BUILD_DIR)/$(TARGET).elf verify reset exit"

size: $(BUILD_DIR)/$(TARGET).elf
	@echo "--- Size ---"
	$(VERBOSE)$(SZ) -A -x $<
	$(VERBOSE)$(SZ) -B $<

$(BUILD_DIR)/%.a: OPT=-Os
$(BUILD_DIR)/libusbcdcdual.a: $(LIBUSB_OBJ)
	@echo "[AR]  $@"
	@$(AR) rcs $@ $^

$(BUILD_DIR)/libfreertos.a: $(LIBFREERTOS_OBJ)
	@echo "[AR]  $@"
	@$(AR) rcs $@ $^

test:
#@echo $(VERSION)
#@echo ""; $(foreach d, $(OBJECTS), echo $(d);)
#@echo ""; $(foreach d, $(FEATURE_ENABLE), echo $(d);)
#@echo $(sort $(C_INCLUDES))
#@echo $(FEATURE_ENABLE)

#######################################
# build rules
#######################################
$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	@echo "[CC]  $<"
	$(VERBOSE)$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.obj: %.cpp Makefile | $(BUILD_DIR)
	@echo "[CP]  $<"
	$(VERBOSE)$(CPP) -c $(CPPFLAGS)  $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	@echo "[AS]  $<"
	$(VERBOSE)$(AS) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) | Makefile
	@echo "[LD]  $@"
	$(VERBOSE)$(LD) $(LIBDIR) -T$(LDSCRIPT) $(LDFLAGS) $^ $(LIBS) -o $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(VERBOSE)$(HEX) $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(VERBOSE)$(BIN) $< $@

$(BUILD_DIR):
	mkdir -p $@



#######################################
# clean up
#######################################
clean:
	$(VERBOSE)-rm -fR $(BUILD_DIR)

#######################################
# dependencies
#######################################
#-include $(shell mkdir .dep 2>/dev/null) $(wildcard .dep/*)
ifeq ($(GCC_COLORS), )
export GCC_COLORS='error=01;31:warning=01;35:note=01;36:caret=01;32:locus=01:quote=01'
#unexport GCC_COLORS
endif

-include $(wildcard $(BUILD_DIR)/*.d)
# *** EOF ***
