################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
common/src/%.obj: ../common/src/%.asm $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler - building file: "$<"'
	"C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS/bin/cl2000" -v28 -ml -mt --cla_support=cla1 --float_support=fpu32 --tmu_support=tmu0 --vcu_support=vcu2 -O3 --opt_for_speed=5 --fp_mode=strict --fp_reassoc=on --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf" --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf/common/include" --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf/esekf_engine" --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf/codegen_src" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f2837xd/driverlib" --include_path="C:/ti/C2000Ware_26_01_00_00/device_support/f2837xd/common/include" --include_path="C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS/include" --define=CPU2 --define=_LAUNCHXL_F28379D -g --diag_warning=225 --diag_wrap=off --display_error_number --abi=eabi --preproc_with_compile --preproc_dependency="common/src/$(basename $(<F)).d_raw" --obj_directory="common/src" $(GEN_OPTS__FLAG) "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

common/src/%.obj: ../common/src/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'C2000 Compiler - building file: "$<"'
	"C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS/bin/cl2000" -v28 -ml -mt --cla_support=cla1 --float_support=fpu32 --tmu_support=tmu0 --vcu_support=vcu2 -O3 --opt_for_speed=5 --fp_mode=strict --fp_reassoc=on --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf" --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf/common/include" --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf/esekf_engine" --include_path="C:/Users/Thinkpad/Desktop/BORESIGHT_ES_EKF/c2000/cpu2_esekf/codegen_src" --include_path="C:/ti/C2000Ware_26_01_00_00/driverlib/f2837xd/driverlib" --include_path="C:/ti/C2000Ware_26_01_00_00/device_support/f2837xd/common/include" --include_path="C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS/include" --define=CPU2 --define=_LAUNCHXL_F28379D -g --diag_warning=225 --diag_wrap=off --display_error_number --abi=eabi --preproc_with_compile --preproc_dependency="common/src/$(basename $(<F)).d_raw" --obj_directory="common/src" $(GEN_OPTS__FLAG) "$<"
	@echo 'Finished building: "$<"'
	@echo ' '


