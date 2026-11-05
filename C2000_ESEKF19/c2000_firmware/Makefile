# ==============================================================================
# Makefile - TI C2000 TMS320F28379D Dual-Core HIL Firmware Build System
# 
# Architecture:
#   CPU1: Master Executive (SCIA UART 921600 bps, VCU-II CRC16, CLA1, IPC Master)
#   CPU2: Dedicated ES-EKF Math Engine (FPU32 + TMU0, 19-state ES-EKF Filter)
#
# Targets:
#   all        : Compile and link both CPU1 and CPU2 binaries into build/bin/
#   cpu1       : Compile and link only CPU1 master
#   cpu2       : Compile and link only CPU2 dedicated ES-EKF
#   flash      : Flash CPU1 and CPU2 to TMS320F28379D via JTAG XDS100v2 (DSLite)
#   flash-cpu1 : Flash only CPU1
#   flash-cpu2 : Flash only CPU2
#   clean      : Remove all object files and binaries in build/
#   help       : Show usage and available targets
# ==============================================================================

# Toolchain configuration
TI_CGT_DIR    ?= C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS
CC            := "$(TI_CGT_DIR)/bin/cl2000.exe"
DSLITE        := "C:/ti/ccs2101/ccs/ccs_base/DebugServer/bin/DSLite.exe"
RTS_LIB       := "$(TI_CGT_DIR)/lib/rts2800_fpu32_eabi.lib"
CGT_INC       := $(TI_CGT_DIR)/include

# Project Directories
FW_ROOT       := $(CURDIR)
BUILD_DIR     := $(FW_ROOT)/build
BUILD_BIN     := $(BUILD_DIR)/bin
BUILD_CPU1    := $(BUILD_DIR)/cpu1
BUILD_CPU2    := $(BUILD_DIR)/cpu2
COMMON_DIR    := $(FW_ROOT)/common
CPU1_DIR      := $(FW_ROOT)/cpu1_master
CPU2_DIR      := $(FW_ROOT)/cpu2_esekf
TARGET_DIR    := $(FW_ROOT)/target_config
CODEGEN_DIR   := $(FW_ROOT)/../codegen_src
CCXML         := $(TARGET_DIR)/TMS320F28379D_XDS100v2.ccxml

# Outputs
CPU1_OUT      := $(BUILD_BIN)/cpu1_master.out
CPU1_MAP      := $(BUILD_BIN)/cpu1_master.map
CPU2_OUT      := $(BUILD_BIN)/cpu2_esekf.out
CPU2_MAP      := $(BUILD_BIN)/cpu2_esekf.map

# Backward-compatibility aliases for MATLAB HIL
HIL_CPU1_OUT  := $(BUILD_BIN)/esekf19_c2000_hil.out
HIL_CPU1_MAP  := $(BUILD_BIN)/esekf19_c2000_hil.map
HIL_CPU2_OUT  := $(BUILD_BIN)/esekf19_c2000_cpu2.out
HIL_CPU2_MAP  := $(BUILD_BIN)/esekf19_c2000_cpu2.map

# Sources
CPU1_SRCS := \
	"$(COMMON_DIR)/src/c2000_codestart.asm" \
	"$(CPU1_DIR)/app/c2000_cpu1_main.c" \
	"$(COMMON_DIR)/src/c2000_bsp_sys.c" \
	"$(COMMON_DIR)/src/c2000_shared_ipc.c" \
	"$(CPU1_DIR)/drivers/c2000_scia_driver.c" \
	"$(CPU1_DIR)/drivers/c2000_vcu2_crc.c" \
	"$(CPU1_DIR)/drivers/c2000_cla_preproc.c"

CPU2_SRCS := \
	"$(COMMON_DIR)/src/c2000_codestart.asm" \
	"$(CPU2_DIR)/app/c2000_cpu2_main.c" \
	"$(COMMON_DIR)/src/c2000_bsp_sys.c" \
	"$(COMMON_DIR)/src/c2000_shared_ipc.c" \
	"$(CPU2_DIR)/esekf_engine/c2000_esekf_core.c" \
	"$(CODEGEN_DIR)/diag.c" \
	"$(CODEGEN_DIR)/esekf19_align.c" \
	"$(CODEGEN_DIR)/esekf19_align_data.c" \
	"$(CODEGEN_DIR)/esekf19_align_initialize.c" \
	"$(CODEGEN_DIR)/esekf19_align_terminate.c" \
	"$(CODEGEN_DIR)/esekf19_dvl_model.c" \
	"$(CODEGEN_DIR)/esekf19_init.c" \
	"$(CODEGEN_DIR)/esekf19_inject_error.c" \
	"$(CODEGEN_DIR)/esekf19_step.c" \
	"$(CODEGEN_DIR)/eye.c" \
	"$(CODEGEN_DIR)/gravity_fossen.c" \
	"$(CODEGEN_DIR)/mldivide.c" \
	"$(CODEGEN_DIR)/mrdivide_helper.c" \
	"$(CODEGEN_DIR)/norm.c" \
	"$(CODEGEN_DIR)/xgetrf.c"

# Flags
CPU1_FLAGS := -v28 -ml -mt --float_support=fpu32 --tmu_support=tmu0 --vcu_support=vcu2 --cla_support=cla1 \
	--fp_mode=relaxed --abi=eabi -O3 --opt_for_speed=5 --diag_suppress=1558,2614 --advice:performance=none \
	-DBUILD_CPU1 --include_path="$(CGT_INC)" --include_path="$(COMMON_DIR)/include" \
	--include_path="$(CPU1_DIR)/drivers" --include_path="$(CPU1_DIR)/app" \
	--obj_directory="$(BUILD_CPU1)"

CPU2_FLAGS := -v28 -ml -mt --float_support=fpu32 --tmu_support=tmu0 --fp_mode=relaxed --abi=coffabi \
	-O3 --opt_for_speed=5 --diag_suppress=1558,2614,10063,10068 --advice:performance=none \
	-DBUILD_CPU2 --include_path="$(CGT_INC)" --include_path="$(COMMON_DIR)/include" \
	--include_path="$(CPU2_DIR)/esekf_engine" --include_path="$(CPU2_DIR)/app" \
	--include_path="$(CODEGEN_DIR)" --obj_directory="$(BUILD_CPU2)"

# CPU2 dùng COFF ABI (double = 32-bit FPU32 phần cứng) -> thư viện RTS COFF
RTS_LIB_CPU2  := "$(TI_CGT_DIR)/lib/rts2800_fpu32.lib"

# Nguồn CPU2 "khởi động" (chạy từ Flash): codestart, main, BSP (chứa hàm copy RAM)
CPU2_BOOT_SRCS := \
	"$(COMMON_DIR)/src/c2000_codestart.asm" \
	"$(CPU2_DIR)/app/c2000_cpu2_main.c" \
	"$(COMMON_DIR)/src/c2000_bsp_sys.c"

# Nguồn CPU2 "nóng" (ES-EKF): biên dịch --ramfunc=on -> chạy từ RAM GS 0 wait-state
CPU2_HOT_SRCS := $(filter-out $(CPU2_BOOT_SRCS),$(CPU2_SRCS))
CPU2_OBJS := $(foreach s,$(CPU2_SRCS),"$(BUILD_CPU2)/$(basename $(notdir $(subst ",,$(s)))).obj")

.PHONY: all cpu1 cpu2 flash flash-cpu1 flash-cpu2 clean help directories

all: directories cpu1 cpu2
	@echo =========================================================================
	@echo [ALL] HOAN TAT! Ca 2 binary da duoc bien dich thanh cong vao build/bin/!
	@echo   CPU1: build/bin/cpu1_master.out
	@echo   CPU2: build/bin/cpu2_esekf.out
	@echo =========================================================================

directories:
	@if not exist "$(subst /,\,$(BUILD_DIR))" mkdir "$(subst /,\,$(BUILD_DIR))"
	@if not exist "$(subst /,\,$(BUILD_CPU1))" mkdir "$(subst /,\,$(BUILD_CPU1))"
	@if not exist "$(subst /,\,$(BUILD_CPU2))" mkdir "$(subst /,\,$(BUILD_CPU2))"
	@if not exist "$(subst /,\,$(BUILD_BIN))" mkdir "$(subst /,\,$(BUILD_BIN))"

cpu1: directories
	@echo [CPU1] Dang bien dich CPU1 Master Subsystem cho ON-CHIP FLASH (SCIA 921600 + VCU2 + CLA1 + IPC)...
	@$(CC) $(CPU1_FLAGS) $(CPU1_SRCS) --run_linker --rom_model --retain=code_start --heap_size=0x400 --stack_size=0x800 --output_file="$(CPU1_OUT)" --map_file="$(CPU1_MAP)" $(RTS_LIB) "$(CPU1_DIR)/linker/2837xD_FLASH_cpu1.cmd"
	@copy /Y "$(subst /,\,$(CPU1_OUT))" "$(subst /,\,$(HIL_CPU1_OUT))" >nul
	@copy /Y "$(subst /,\,$(CPU1_MAP))" "$(subst /,\,$(HIL_CPU1_MAP))" >nul
	@echo [CPU1] Thanh cong FLASH: $(CPU1_OUT)

cpu2: directories
	@echo [CPU2] Dang bien dich CPU2 ES-EKF: COFF ABI (double=FPU32), ES-EKF chay tu RAM GS...
	@$(CC) $(CPU2_FLAGS) --ramfunc=on --compile_only $(CPU2_HOT_SRCS)
	@$(CC) $(CPU2_FLAGS) --compile_only $(CPU2_BOOT_SRCS)
	@$(CC) $(CPU2_FLAGS) --run_linker --rom_model -u _code_start --heap_size=0x400 --stack_size=0x2000 --output_file="$(CPU2_OUT)" --map_file="$(CPU2_MAP)" $(CPU2_OBJS) $(RTS_LIB_CPU2) "$(CPU2_DIR)/linker/2837xD_FLASH_cpu2.cmd"
	@copy /Y "$(subst /,\,$(CPU2_OUT))" "$(subst /,\,$(HIL_CPU2_OUT))" >nul
	@copy /Y "$(subst /,\,$(CPU2_MAP))" "$(subst /,\,$(HIL_CPU2_MAP))" >nul
	@echo [CPU2] Thanh cong FLASH: $(CPU2_OUT)

flash: all
	@call "$(subst /,\,$(CURDIR))\flash_c2000.bat"

flash-cpu1: cpu1
	@echo [FLASH] Dang nap CPU1 Master vao Flash Bank 0...
	@"$(subst /,\,$(DSLITE))" flash -c "$(subst /,\,$(CCXML))" -n 0 -e -r 1 -u "$(subst /,\,$(CPU1_OUT))"

flash-cpu2: cpu2
	@echo [FLASH] Dang nap CPU2 ES-EKF vao Flash Bank 1...
	@"$(subst /,\,$(DSLITE))" flash -c "$(subst /,\,$(CCXML))" -n 2 -e "$(subst /,\,$(CPU2_OUT))"

clean:
	@echo =========================================================================
	@echo [CLEAN] Dang don dep tat ca file rac va trung gian trong build/...
	@echo =========================================================================
	@if exist "$(subst /,\,$(BUILD_CPU1))\*.obj" del /Q /F "$(subst /,\,$(BUILD_CPU1))\*.obj"
	@if exist "$(subst /,\,$(BUILD_CPU1))\*.pp"  del /Q /F "$(subst /,\,$(BUILD_CPU1))\*.pp"
	@if exist "$(subst /,\,$(BUILD_CPU2))\*.obj" del /Q /F "$(subst /,\,$(BUILD_CPU2))\*.obj"
	@if exist "$(subst /,\,$(BUILD_CPU2))\*.pp"  del /Q /F "$(subst /,\,$(BUILD_CPU2))\*.pp"
	@if exist "$(subst /,\,$(BUILD_BIN))\*.*"    del /Q /F "$(subst /,\,$(BUILD_BIN))\*.*"
	@echo [CLEAN] Da xoa sach toan bo file .obj, .pp, .out, .map trong thu muc build/!

help:
	@echo =========================================================================
	@echo  TI C2000 TMS320F28379D DUAL-CORE MAKEFILE USAGE:
	@echo =========================================================================
	@echo   make [all]      : Bien dich ca 2 nhan CPU1 va CPU2 vao build/bin/
	@echo   make cpu1       : Bien dich chi CPU1 Master Subsystem
	@echo   make cpu2       : Bien dich chi CPU2 ES-EKF Subsystem
	@echo   make flash      : Nap ca 2 firmware CPU1 va CPU2 qua JTAG (DSLite)
	@echo   make flash-cpu1 : Nap chi CPU1 qua JTAG
	@echo   make flash-cpu2 : Nap chi CPU2 qua JTAG
	@echo   make clean      : Don dep toan bo file .obj va binary trong build/
	@echo   make help       : Hien thi huong dan nay
	@echo =========================================================================
