$ErrorActionPreference = "Stop"
$GCC = "C:\arm-gnu-toolchain\arm-gnu-toolchain-13.3.rel1-mingw-w64-i686-arm-none-eabi\bin\arm-none-eabi-gcc.exe"
$OBJCOPY = "C:\arm-gnu-toolchain\arm-gnu-toolchain-13.3.rel1-mingw-w64-i686-arm-none-eabi\bin\arm-none-eabi-objcopy.exe"

$SRC = (Resolve-Path "$PSScriptRoot\A130*").Path
$OBJDIR = "$SRC\OBJ"

Push-Location $SRC

$INC_FLAGS = "-I MiniBalance/CONTROL -I MiniBalance/show -I MiniBalance_COER -I MiniBalance_HARDWARE/ADC -I MiniBalance_HARDWARE/CAN -I MiniBalance_HARDWARE/DataScope_DP -I MiniBalance_HARDWARE/IIC -I MiniBalance_HARDWARE/KEY -I MiniBalance_HARDWARE/LED -I MiniBalance_HARDWARE/MOTOR -I MiniBalance_HARDWARE/OLED -I MiniBalance_HARDWARE/PS2 -I MiniBalance_HARDWARE/STMFLASH -I MiniBalance_HARDWARE/TIMER -I MiniBalance_HARDWARE/USART_X -I STM32F10x_FWLib/inc -I STM32F10x_FWLib/src -I SYSTEM/delay -I SYSTEM/sys -I SYSTEM/usart -I USER"

$CFLAGS = "-mcpu=cortex-m3 -mthumb -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -O2 -g -Wall -ffunction-sections -fdata-sections -std=gnu99"

Write-Host "=== Compiling ==="
$OBJS = @()

$SRC_FILES = @(
  "MiniBalance/CONTROL/control.c",
  "MiniBalance/show/show.c",
  "MiniBalance_HARDWARE/ADC/adc.c",
  "MiniBalance_HARDWARE/CAN/can.c",
  "MiniBalance_HARDWARE/DataScope_DP/DataScope_DP.C",
  "MiniBalance_HARDWARE/IIC/IOI2C.c",
  "MiniBalance_HARDWARE/KEY/key.c",
  "MiniBalance_HARDWARE/LED/LED.C",
  "MiniBalance_HARDWARE/MOTOR/motor.c",
  "MiniBalance_HARDWARE/OLED/oled.c",
  "MiniBalance_HARDWARE/PS2/pstwo.c",
  "MiniBalance_HARDWARE/STMFLASH/stmflash.c",
  "MiniBalance_HARDWARE/TIMER/timer.c",
  "MiniBalance_HARDWARE/USART_X/usart_x.c",
  "SYSTEM/delay/delay.c",
  "SYSTEM/sys/sys.c",
  "SYSTEM/usart/usart.c",
  "USER/MiniBalance.c",
  "USER/stm32f10x_it.c",
  "USER/system_stm32f10x.c",
  "STM32F10x_FWLib/src/misc.c",
  "STM32F10x_FWLib/src/stm32f10x_adc.c",
  "STM32F10x_FWLib/src/stm32f10x_bkp.c",
  "STM32F10x_FWLib/src/stm32f10x_can.c",
  "STM32F10x_FWLib/src/stm32f10x_cec.c",
  "STM32F10x_FWLib/src/stm32f10x_crc.c",
  "STM32F10x_FWLib/src/stm32f10x_dac.c",
  "STM32F10x_FWLib/src/stm32f10x_dbgmcu.c",
  "STM32F10x_FWLib/src/stm32f10x_dma.c",
  "STM32F10x_FWLib/src/stm32f10x_exti.c",
  "STM32F10x_FWLib/src/stm32f10x_flash.c",
  "STM32F10x_FWLib/src/stm32f10x_fsmc.c",
  "STM32F10x_FWLib/src/stm32f10x_gpio.c",
  "STM32F10x_FWLib/src/stm32f10x_i2c.c",
  "STM32F10x_FWLib/src/stm32f10x_iwdg.c",
  "STM32F10x_FWLib/src/stm32f10x_pwr.c",
  "STM32F10x_FWLib/src/stm32f10x_rcc.c",
  "STM32F10x_FWLib/src/stm32f10x_rtc.c",
  "STM32F10x_FWLib/src/stm32f10x_sdio.c",
  "STM32F10x_FWLib/src/stm32f10x_spi.c",
  "STM32F10x_FWLib/src/stm32f10x_tim.c",
  "STM32F10x_FWLib/src/stm32f10x_usart.c",
  "STM32F10x_FWLib/src/stm32f10x_wwdg.c"
)

foreach ($f in $SRC_FILES) {
  $base = [System.IO.Path]::GetFileNameWithoutExtension($f)
  $o = "OBJ/$base.o"
  Write-Host "  $base"
  $extra = if ($f -like "*.C") { "-x c" } else { "" }
  $cmd = "& `"$GCC`" $CFLAGS $extra $INC_FLAGS -c `"$f`" -o `"$o`""
  Invoke-Expression $cmd
  if ($LASTEXITCODE -ne 0) { throw "FAIL: $f" }
  $OBJS += $o
}

# Assemble startup
Write-Host "  startup"
Invoke-Expression "& `"$GCC`" -mcpu=cortex-m3 -mthumb -DSTM32F10X_MD -c MiniBalance_COER/startup_stm32f10x_md_gcc.s -o OBJ/startup.o"
$OBJS += "OBJ/startup.o"

# Linker script
@"
MEMORY
{
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 64K
  RAM  (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
ENTRY(Reset_Handler)
SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) . = ALIGN(4); } > FLASH
  .text : {
    *(.text .text.*)
    *(.rodata .rodata.*)
    . = ALIGN(4);
  } > FLASH
  _sidata = LOADADDR(.data);
  .data : {
    _sdata = .;
    *(.data .data.*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH
  .bss : {
    _sbss = .;
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > RAM
}
"@ | Out-File -FilePath OBJ\stm32.ld -Encoding ASCII

# Link
Write-Host "=== Linking ==="
$responseFile = "OBJ/link.rsp"
($OBJS -join "`n") | Out-File -FilePath $responseFile -Encoding ASCII
$linkArgs = "-mcpu=cortex-m3", "-mthumb", "-T", "OBJ/stm32.ld", "-nostartfiles", "-specs=nosys.specs", "-Wl,--gc-sections", "@$responseFile", "-o", "OBJ/MiniBalance.elf", "-lm"
& $GCC $linkArgs
if ($LASTEXITCODE -ne 0) { throw "Link failed" }

# Hex
Write-Host "=== HEX ==="
& $OBJCOPY -O ihex OBJ/MiniBalance.elf OBJ/MiniBalance.hex
Write-Host "OK: OBJ/MiniBalance.hex"

Pop-Location
