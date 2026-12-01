################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

CG_TOOL_ROOT := C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS

GEN_OPTS__FLAG := 
GEN_CMDS__FLAG := 

ORDERED_OBJS += \
"./app/c2000_cpu2_main.obj" \
"./codegen_src/diag.obj" \
"./codegen_src/esekf19_align.obj" \
"./codegen_src/esekf19_align_data.obj" \
"./codegen_src/esekf19_align_initialize.obj" \
"./codegen_src/esekf19_align_terminate.obj" \
"./codegen_src/esekf19_dvl_model.obj" \
"./codegen_src/esekf19_init.obj" \
"./codegen_src/esekf19_inject_error.obj" \
"./codegen_src/esekf19_step.obj" \
"./codegen_src/eye.obj" \
"./codegen_src/gravity_fossen.obj" \
"./codegen_src/mldivide.obj" \
"./codegen_src/mrdivide_helper.obj" \
"./codegen_src/norm.obj" \
"./codegen_src/xgetrf.obj" \
"./common/src/F2837xD_CodeStartBranch.obj" \
"./common/src/c2000_bsp_sys.obj" \
"./common/src/c2000_shared_ipc.obj" \
"./common/src/device.obj" \
"./esekf_engine/c2000_esekf_core.obj" \
"../2837xD_FLASH_cpu2.cmd" \
"../driverlib.lib" \
"../driverlib_eabi.lib" \
$(GEN_CMDS__FLAG) \
-llibc.a \

-include ../makefile.init

RM := DEL /F
RMDIR := RMDIR /S/Q

# All of the sources participating in the build are defined here
-include sources.mk
-include subdir_vars.mk
-include app/subdir_vars.mk
-include codegen_src/subdir_vars.mk
-include common/src/subdir_vars.mk
-include esekf_engine/subdir_vars.mk
-include subdir_rules.mk
-include app/subdir_rules.mk
-include codegen_src/subdir_rules.mk
-include common/src/subdir_rules.mk
-include esekf_engine/subdir_rules.mk
-include objects.mk

ifneq ($(MAKECMDGOALS),clean)
ifneq ($(strip $(C55_DEPS)),)
-include $(C55_DEPS)
endif
ifneq ($(strip $(C_UPPER_DEPS)),)
-include $(C_UPPER_DEPS)
endif
ifneq ($(strip $(S67_DEPS)),)
-include $(S67_DEPS)
endif
ifneq ($(strip $(S62_DEPS)),)
-include $(S62_DEPS)
endif
ifneq ($(strip $(S_DEPS)),)
-include $(S_DEPS)
endif
ifneq ($(strip $(OPT_DEPS)),)
-include $(OPT_DEPS)
endif
ifneq ($(strip $(C??_DEPS)),)
-include $(C??_DEPS)
endif
ifneq ($(strip $(ASM_UPPER_DEPS)),)
-include $(ASM_UPPER_DEPS)
endif
ifneq ($(strip $(S??_DEPS)),)
-include $(S??_DEPS)
endif
ifneq ($(strip $(C64_DEPS)),)
-include $(C64_DEPS)
endif
ifneq ($(strip $(CXX_DEPS)),)
-include $(CXX_DEPS)
endif
ifneq ($(strip $(S64_DEPS)),)
-include $(S64_DEPS)
endif
ifneq ($(strip $(CLA_DEPS)),)
-include $(CLA_DEPS)
endif
ifneq ($(strip $(S55_DEPS)),)
-include $(S55_DEPS)
endif
ifneq ($(strip $(SV7A_DEPS)),)
-include $(SV7A_DEPS)
endif
ifneq ($(strip $(C62_DEPS)),)
-include $(C62_DEPS)
endif
ifneq ($(strip $(C67_DEPS)),)
-include $(C67_DEPS)
endif
ifneq ($(strip $(K_DEPS)),)
-include $(K_DEPS)
endif
ifneq ($(strip $(C_DEPS)),)
-include $(C_DEPS)
endif
ifneq ($(strip $(CC_DEPS)),)
-include $(CC_DEPS)
endif
ifneq ($(strip $(C++_DEPS)),)
-include $(C++_DEPS)
endif
ifneq ($(strip $(C43_DEPS)),)
-include $(C43_DEPS)
endif
ifneq ($(strip $(S43_DEPS)),)
-include $(S43_DEPS)
endif
ifneq ($(strip $(ASM_DEPS)),)
-include $(ASM_DEPS)
endif
ifneq ($(strip $(S_UPPER_DEPS)),)
-include $(S_UPPER_DEPS)
endif
ifneq ($(strip $(CPP_DEPS)),)
-include $(CPP_DEPS)
endif
ifneq ($(strip $(SA_DEPS)),)
-include $(SA_DEPS)
endif
endif

-include ../makefile.defs

# Add inputs and outputs from these tool invocations to the build variables 
EXE_OUTPUTS += \
cpu2_esekf.out 

EXE_OUTPUTS__QUOTED += \
"cpu2_esekf.out" 


# All Target
all: $(OBJS) $(CMD_SRCS) $(LIB_SRCS) $(GEN_CMDS)
	@$(MAKE) --no-print-directory -Onone "cpu2_esekf.out"

# Tool invocations
cpu2_esekf.out: $(OBJS) $(CMD_SRCS) $(LIB_SRCS) $(GEN_CMDS)
	@echo 'C2000 Linker - building target: "$@"'
	"C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS/bin/cl2000" -v28 -ml -mt --cla_support=cla1 --float_support=fpu32 --tmu_support=tmu0 --vcu_support=vcu2 -O3 --opt_for_speed=5 --fp_mode=strict --fp_reassoc=on --define=CPU2 --define=_LAUNCHXL_F28379D -g --diag_warning=225 --diag_wrap=off --display_error_number --abi=eabi -z -m"cpu2_esekf.map" --stack_size=0x1800 --warn_sections -i"C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS/lib" -i"C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS/include" --reread_libs --diag_wrap=off --display_error_number --xml_link_info="cpu2_esekf_linkInfo.xml" --rom_model -o "cpu2_esekf.out" $(ORDERED_OBJS)
	@echo 'Finished building target: "$@"'
	@echo ' '

# Other Targets
clean:
	-$(RM) $(EXE_OUTPUTS__QUOTED)
	-$(RM) "app\c2000_cpu2_main.obj" "codegen_src\diag.obj" "codegen_src\esekf19_align.obj" "codegen_src\esekf19_align_data.obj" "codegen_src\esekf19_align_initialize.obj" "codegen_src\esekf19_align_terminate.obj" "codegen_src\esekf19_dvl_model.obj" "codegen_src\esekf19_init.obj" "codegen_src\esekf19_inject_error.obj" "codegen_src\esekf19_step.obj" "codegen_src\eye.obj" "codegen_src\gravity_fossen.obj" "codegen_src\mldivide.obj" "codegen_src\mrdivide_helper.obj" "codegen_src\norm.obj" "codegen_src\xgetrf.obj" "common\src\F2837xD_CodeStartBranch.obj" "common\src\c2000_bsp_sys.obj" "common\src\c2000_shared_ipc.obj" "common\src\device.obj" "esekf_engine\c2000_esekf_core.obj" 
	-$(RM) "app\c2000_cpu2_main.d" "codegen_src\diag.d" "codegen_src\esekf19_align.d" "codegen_src\esekf19_align_data.d" "codegen_src\esekf19_align_initialize.d" "codegen_src\esekf19_align_terminate.d" "codegen_src\esekf19_dvl_model.d" "codegen_src\esekf19_init.d" "codegen_src\esekf19_inject_error.d" "codegen_src\esekf19_step.d" "codegen_src\eye.d" "codegen_src\gravity_fossen.d" "codegen_src\mldivide.d" "codegen_src\mrdivide_helper.d" "codegen_src\norm.d" "codegen_src\xgetrf.d" "common\src\c2000_bsp_sys.d" "common\src\c2000_shared_ipc.d" "common\src\device.d" "esekf_engine\c2000_esekf_core.d" 
	-$(RM) "common\src\F2837xD_CodeStartBranch.d" 
	-@echo ' '

.PHONY: all clean dependents
.SECONDARY:

-include ../makefile.targets

