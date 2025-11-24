################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Each subdirectory must supply rules for building sources it contributes
halcogen_lc4357/source/%.obj: ../halcogen_lc4357/source/%.c $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: Arm Compiler'
	"C:/ti/ccs1240/ccs/tools/compiler/ti-cgt-arm_20.2.7.LTS/bin/armcl" -mv7R5 --code_state=32 --float_support=VFPv3D16 --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912" --include_path="C:/ti/ccs1240/ccs/tools/compiler/ti-cgt-arm_20.2.7.LTS/include" --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912/halcogen_lc4357/include" --include_path="C:/ti/Hercules/F021 Flash API/02.01.01/include" --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912/galaxy/inc" --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912/mrdr" -g --diag_warning=225 --diag_wrap=off --display_error_number --enum_type=packed --abi=eabi --preproc_with_compile --preproc_dependency="halcogen_lc4357/source/$(basename $(<F)).d_raw" --obj_directory="halcogen_lc4357/source" $(GEN_OPTS__FLAG) "$<"
	@echo 'Finished building: "$<"'
	@echo ' '

halcogen_lc4357/source/%.obj: ../halcogen_lc4357/source/%.asm $(GEN_OPTS) | $(GEN_FILES) $(GEN_MISC_FILES)
	@echo 'Building file: "$<"'
	@echo 'Invoking: Arm Compiler'
	"C:/ti/ccs1240/ccs/tools/compiler/ti-cgt-arm_20.2.7.LTS/bin/armcl" -mv7R5 --code_state=32 --float_support=VFPv3D16 --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912" --include_path="C:/ti/ccs1240/ccs/tools/compiler/ti-cgt-arm_20.2.7.LTS/include" --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912/halcogen_lc4357/include" --include_path="C:/ti/Hercules/F021 Flash API/02.01.01/include" --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912/galaxy/inc" --include_path="D:/TMS570_Project_NEW_20250624/TMS570LC4357/ChenGeng/0912/TMS570LC4357_App_20250912/mrdr" -g --diag_warning=225 --diag_wrap=off --display_error_number --enum_type=packed --abi=eabi --preproc_with_compile --preproc_dependency="halcogen_lc4357/source/$(basename $(<F)).d_raw" --obj_directory="halcogen_lc4357/source" $(GEN_OPTS__FLAG) "$<"
	@echo 'Finished building: "$<"'
	@echo ' '


