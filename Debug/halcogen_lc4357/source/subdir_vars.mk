################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Add inputs and outputs from these tool invocations to the build variables 
CMD_SRCS += \
../halcogen_lc4357/source/HL_sys_link.cmd 

ASM_SRCS += \
../halcogen_lc4357/source/HL_sys_core.asm \
../halcogen_lc4357/source/HL_sys_intvecs.asm \
../halcogen_lc4357/source/HL_sys_mpu.asm \
../halcogen_lc4357/source/HL_sys_pmu.asm 

C_SRCS += \
../halcogen_lc4357/source/HL_can.c \
../halcogen_lc4357/source/HL_crc.c \
../halcogen_lc4357/source/HL_dcc.c \
../halcogen_lc4357/source/HL_emif.c \
../halcogen_lc4357/source/HL_epc.c \
../halcogen_lc4357/source/HL_eqep.c \
../halcogen_lc4357/source/HL_errata.c \
../halcogen_lc4357/source/HL_errata_SSWF021_45.c \
../halcogen_lc4357/source/HL_esm.c \
../halcogen_lc4357/source/HL_etpwm.c \
../halcogen_lc4357/source/HL_gio.c \
../halcogen_lc4357/source/HL_het.c \
../halcogen_lc4357/source/HL_i2c.c \
../halcogen_lc4357/source/HL_nmpu.c \
../halcogen_lc4357/source/HL_notification.c \
../halcogen_lc4357/source/HL_pinmux.c \
../halcogen_lc4357/source/HL_pom.c \
../halcogen_lc4357/source/HL_rti.c \
../halcogen_lc4357/source/HL_sci.c \
../halcogen_lc4357/source/HL_spi.c \
../halcogen_lc4357/source/HL_sys_dma.c \
../halcogen_lc4357/source/HL_sys_pcr.c \
../halcogen_lc4357/source/HL_sys_phantom.c \
../halcogen_lc4357/source/HL_sys_pmm.c \
../halcogen_lc4357/source/HL_sys_startup.c \
../halcogen_lc4357/source/HL_sys_vim.c \
../halcogen_lc4357/source/HL_system.c 

C_DEPS += \
./halcogen_lc4357/source/HL_can.d \
./halcogen_lc4357/source/HL_crc.d \
./halcogen_lc4357/source/HL_dcc.d \
./halcogen_lc4357/source/HL_emif.d \
./halcogen_lc4357/source/HL_epc.d \
./halcogen_lc4357/source/HL_eqep.d \
./halcogen_lc4357/source/HL_errata.d \
./halcogen_lc4357/source/HL_errata_SSWF021_45.d \
./halcogen_lc4357/source/HL_esm.d \
./halcogen_lc4357/source/HL_etpwm.d \
./halcogen_lc4357/source/HL_gio.d \
./halcogen_lc4357/source/HL_het.d \
./halcogen_lc4357/source/HL_i2c.d \
./halcogen_lc4357/source/HL_nmpu.d \
./halcogen_lc4357/source/HL_notification.d \
./halcogen_lc4357/source/HL_pinmux.d \
./halcogen_lc4357/source/HL_pom.d \
./halcogen_lc4357/source/HL_rti.d \
./halcogen_lc4357/source/HL_sci.d \
./halcogen_lc4357/source/HL_spi.d \
./halcogen_lc4357/source/HL_sys_dma.d \
./halcogen_lc4357/source/HL_sys_pcr.d \
./halcogen_lc4357/source/HL_sys_phantom.d \
./halcogen_lc4357/source/HL_sys_pmm.d \
./halcogen_lc4357/source/HL_sys_startup.d \
./halcogen_lc4357/source/HL_sys_vim.d \
./halcogen_lc4357/source/HL_system.d 

OBJS += \
./halcogen_lc4357/source/HL_can.obj \
./halcogen_lc4357/source/HL_crc.obj \
./halcogen_lc4357/source/HL_dcc.obj \
./halcogen_lc4357/source/HL_emif.obj \
./halcogen_lc4357/source/HL_epc.obj \
./halcogen_lc4357/source/HL_eqep.obj \
./halcogen_lc4357/source/HL_errata.obj \
./halcogen_lc4357/source/HL_errata_SSWF021_45.obj \
./halcogen_lc4357/source/HL_esm.obj \
./halcogen_lc4357/source/HL_etpwm.obj \
./halcogen_lc4357/source/HL_gio.obj \
./halcogen_lc4357/source/HL_het.obj \
./halcogen_lc4357/source/HL_i2c.obj \
./halcogen_lc4357/source/HL_nmpu.obj \
./halcogen_lc4357/source/HL_notification.obj \
./halcogen_lc4357/source/HL_pinmux.obj \
./halcogen_lc4357/source/HL_pom.obj \
./halcogen_lc4357/source/HL_rti.obj \
./halcogen_lc4357/source/HL_sci.obj \
./halcogen_lc4357/source/HL_spi.obj \
./halcogen_lc4357/source/HL_sys_core.obj \
./halcogen_lc4357/source/HL_sys_dma.obj \
./halcogen_lc4357/source/HL_sys_intvecs.obj \
./halcogen_lc4357/source/HL_sys_mpu.obj \
./halcogen_lc4357/source/HL_sys_pcr.obj \
./halcogen_lc4357/source/HL_sys_phantom.obj \
./halcogen_lc4357/source/HL_sys_pmm.obj \
./halcogen_lc4357/source/HL_sys_pmu.obj \
./halcogen_lc4357/source/HL_sys_startup.obj \
./halcogen_lc4357/source/HL_sys_vim.obj \
./halcogen_lc4357/source/HL_system.obj 

ASM_DEPS += \
./halcogen_lc4357/source/HL_sys_core.d \
./halcogen_lc4357/source/HL_sys_intvecs.d \
./halcogen_lc4357/source/HL_sys_mpu.d \
./halcogen_lc4357/source/HL_sys_pmu.d 

OBJS__QUOTED += \
"halcogen_lc4357\source\HL_can.obj" \
"halcogen_lc4357\source\HL_crc.obj" \
"halcogen_lc4357\source\HL_dcc.obj" \
"halcogen_lc4357\source\HL_emif.obj" \
"halcogen_lc4357\source\HL_epc.obj" \
"halcogen_lc4357\source\HL_eqep.obj" \
"halcogen_lc4357\source\HL_errata.obj" \
"halcogen_lc4357\source\HL_errata_SSWF021_45.obj" \
"halcogen_lc4357\source\HL_esm.obj" \
"halcogen_lc4357\source\HL_etpwm.obj" \
"halcogen_lc4357\source\HL_gio.obj" \
"halcogen_lc4357\source\HL_het.obj" \
"halcogen_lc4357\source\HL_i2c.obj" \
"halcogen_lc4357\source\HL_nmpu.obj" \
"halcogen_lc4357\source\HL_notification.obj" \
"halcogen_lc4357\source\HL_pinmux.obj" \
"halcogen_lc4357\source\HL_pom.obj" \
"halcogen_lc4357\source\HL_rti.obj" \
"halcogen_lc4357\source\HL_sci.obj" \
"halcogen_lc4357\source\HL_spi.obj" \
"halcogen_lc4357\source\HL_sys_core.obj" \
"halcogen_lc4357\source\HL_sys_dma.obj" \
"halcogen_lc4357\source\HL_sys_intvecs.obj" \
"halcogen_lc4357\source\HL_sys_mpu.obj" \
"halcogen_lc4357\source\HL_sys_pcr.obj" \
"halcogen_lc4357\source\HL_sys_phantom.obj" \
"halcogen_lc4357\source\HL_sys_pmm.obj" \
"halcogen_lc4357\source\HL_sys_pmu.obj" \
"halcogen_lc4357\source\HL_sys_startup.obj" \
"halcogen_lc4357\source\HL_sys_vim.obj" \
"halcogen_lc4357\source\HL_system.obj" 

C_DEPS__QUOTED += \
"halcogen_lc4357\source\HL_can.d" \
"halcogen_lc4357\source\HL_crc.d" \
"halcogen_lc4357\source\HL_dcc.d" \
"halcogen_lc4357\source\HL_emif.d" \
"halcogen_lc4357\source\HL_epc.d" \
"halcogen_lc4357\source\HL_eqep.d" \
"halcogen_lc4357\source\HL_errata.d" \
"halcogen_lc4357\source\HL_errata_SSWF021_45.d" \
"halcogen_lc4357\source\HL_esm.d" \
"halcogen_lc4357\source\HL_etpwm.d" \
"halcogen_lc4357\source\HL_gio.d" \
"halcogen_lc4357\source\HL_het.d" \
"halcogen_lc4357\source\HL_i2c.d" \
"halcogen_lc4357\source\HL_nmpu.d" \
"halcogen_lc4357\source\HL_notification.d" \
"halcogen_lc4357\source\HL_pinmux.d" \
"halcogen_lc4357\source\HL_pom.d" \
"halcogen_lc4357\source\HL_rti.d" \
"halcogen_lc4357\source\HL_sci.d" \
"halcogen_lc4357\source\HL_spi.d" \
"halcogen_lc4357\source\HL_sys_dma.d" \
"halcogen_lc4357\source\HL_sys_pcr.d" \
"halcogen_lc4357\source\HL_sys_phantom.d" \
"halcogen_lc4357\source\HL_sys_pmm.d" \
"halcogen_lc4357\source\HL_sys_startup.d" \
"halcogen_lc4357\source\HL_sys_vim.d" \
"halcogen_lc4357\source\HL_system.d" 

ASM_DEPS__QUOTED += \
"halcogen_lc4357\source\HL_sys_core.d" \
"halcogen_lc4357\source\HL_sys_intvecs.d" \
"halcogen_lc4357\source\HL_sys_mpu.d" \
"halcogen_lc4357\source\HL_sys_pmu.d" 

C_SRCS__QUOTED += \
"../halcogen_lc4357/source/HL_can.c" \
"../halcogen_lc4357/source/HL_crc.c" \
"../halcogen_lc4357/source/HL_dcc.c" \
"../halcogen_lc4357/source/HL_emif.c" \
"../halcogen_lc4357/source/HL_epc.c" \
"../halcogen_lc4357/source/HL_eqep.c" \
"../halcogen_lc4357/source/HL_errata.c" \
"../halcogen_lc4357/source/HL_errata_SSWF021_45.c" \
"../halcogen_lc4357/source/HL_esm.c" \
"../halcogen_lc4357/source/HL_etpwm.c" \
"../halcogen_lc4357/source/HL_gio.c" \
"../halcogen_lc4357/source/HL_het.c" \
"../halcogen_lc4357/source/HL_i2c.c" \
"../halcogen_lc4357/source/HL_nmpu.c" \
"../halcogen_lc4357/source/HL_notification.c" \
"../halcogen_lc4357/source/HL_pinmux.c" \
"../halcogen_lc4357/source/HL_pom.c" \
"../halcogen_lc4357/source/HL_rti.c" \
"../halcogen_lc4357/source/HL_sci.c" \
"../halcogen_lc4357/source/HL_spi.c" \
"../halcogen_lc4357/source/HL_sys_dma.c" \
"../halcogen_lc4357/source/HL_sys_pcr.c" \
"../halcogen_lc4357/source/HL_sys_phantom.c" \
"../halcogen_lc4357/source/HL_sys_pmm.c" \
"../halcogen_lc4357/source/HL_sys_startup.c" \
"../halcogen_lc4357/source/HL_sys_vim.c" \
"../halcogen_lc4357/source/HL_system.c" 

ASM_SRCS__QUOTED += \
"../halcogen_lc4357/source/HL_sys_core.asm" \
"../halcogen_lc4357/source/HL_sys_intvecs.asm" \
"../halcogen_lc4357/source/HL_sys_mpu.asm" \
"../halcogen_lc4357/source/HL_sys_pmu.asm" 


