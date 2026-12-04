#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 2 ]]; then
    echo "usage: $0 PROJECT_DIR OUTPUT_DIR" >&2
    exit 2
fi

project_dir=$(realpath "$1")
output_dir=$(realpath -m "$2")
mkdir -p "$output_dir/obj"

includes=(
    -I"$project_dir/Core/Inc"
    -I"$project_dir/Drivers/STM32L0xx_HAL_Driver/Inc"
    -I"$project_dir/Drivers/STM32L0xx_HAL_Driver/Inc/Legacy"
    -I"$project_dir/Drivers/CMSIS/Device/ST/STM32L0xx/Include"
    -I"$project_dir/Drivers/CMSIS/Include"
)
flags=(
    -mcpu=cortex-m0plus -mthumb -std=gnu11 -Os -g3 -DDEBUG
    -DUSE_HAL_DRIVER -DSTM32L031xx
    -ffunction-sections -fdata-sections -Wall
    "${includes[@]}"
)

objects=()
for source in "$project_dir"/Core/Src/*.c \
              "$project_dir"/Drivers/STM32L0xx_HAL_Driver/Src/*.c; do
    object="$output_dir/obj/$(basename "${source%.c}").o"
    arm-none-eabi-gcc "${flags[@]}" -c "$source" -o "$object"
    objects+=("$object")
done

startup="$output_dir/obj/startup.o"
arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -c \
    "$project_dir/Core/Startup/startup_stm32l031k6tx.s" -o "$startup"
objects+=("$startup")

arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb \
    -T "$project_dir/STM32L031K6TX_FLASH.ld" \
    -Wl,--gc-sections --specs=nano.specs --specs=nosys.specs \
    -Wl,-Map="$output_dir/firmware.map" \
    "${objects[@]}" -o "$output_dir/firmware.elf"
arm-none-eabi-objcopy -O binary "$output_dir/firmware.elf" \
    "$output_dir/firmware.bin"
arm-none-eabi-size "$output_dir/firmware.elf"
