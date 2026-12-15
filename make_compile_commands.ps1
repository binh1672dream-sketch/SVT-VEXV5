# Tao compile_commands.json cho clangd (de VS Code het bao loi gia kieu "chassis undeclared").
# Chay 1 lan tren moi may, SAU KHI da Build project 1 lan bang VEX extension (de co SDK):
#   powershell -ExecutionPolicy Bypass -File .\make_compile_commands.ps1
# Xong: Ctrl+Shift+P -> "clangd: Restart language server".

$ErrorActionPreference = "Stop"
$proj = $PSScriptRoot
$vex  = Join-Path $env:APPDATA "Code\User\globalStorage\vexrobotics.vexcode"

$sdkDir = Join-Path $vex "sdk\cpp\V5"
if (-not (Test-Path $sdkDir)) { throw "Chua co SDK V5. Mo project trong VS Code va bam Build 1 lan truoc." }
$sdkRoot = Get-ChildItem $sdkDir -Directory | Sort-Object Name -Descending | Select-Object -First 1
$sdk   = (Join-Path $sdkRoot.FullName "vexv5") -replace '\\', '/'
$clang = (Join-Path $vex "tools\cpp\toolchain_win32\clang\bin\clang.exe") -replace '\\', '/'
$clangVer = (Get-ChildItem "$sdk/clang" -Directory | Sort-Object Name -Descending | Select-Object -First 1).Name
$gccVer   = (Get-ChildItem "$sdk/gcc/include/c++" -Directory | Sort-Object Name -Descending | Select-Object -First 1).Name

$flags = @(
  "-target", "thumbv7-none-eabi", "-fshort-enums", "-Wno-unknown-attributes",
  "-U__INT32_TYPE__", "-U__UINT32_TYPE__", "-D__INT32_TYPE__=long", "-D__UINT32_TYPE__=unsigned long",
  "-march=armv7-a", "-mfpu=neon", "-mfloat-abi=softfp", "-Os", "-Wall", "-Werror=return-type",
  "-fno-rtti", "-fno-threadsafe-statics", "-fno-exceptions", "-std=gnu++11",
  "-ffunction-sections", "-fdata-sections", "-DVexV5",
  "-Iinclude",
  "-I$sdk/include",
  "-I$sdk/clang/$clangVer/include",
  "-I$sdk/gcc/include/c++/$gccVer",
  "-I$sdk/gcc/include/c++/$gccVer/arm-none-eabi/armv7-ar/thumb",
  "-I$sdk/gcc/include"
)

$dir = $proj -replace '\\', '/'
$entries = @()
foreach ($f in Get-ChildItem (Join-Path $proj "src") -Recurse -Filter *.cpp) {
  $rel = $f.FullName.Substring($proj.Length + 1) -replace '\\', '/'
  $obj = "build/" + ($rel -replace '\.cpp$', '.o')
  $entries += [ordered]@{
    directory = $dir
    file      = $rel
    arguments = @($clang) + $flags + @("-c", $rel, "-o", $obj)
  }
}

$json = ConvertTo-Json -InputObject $entries -Depth 5
$out  = Join-Path $proj "compile_commands.json"
[IO.File]::WriteAllText($out, $json, (New-Object Text.UTF8Encoding $false))
Write-Host "Da tao $out ($($entries.Count) file .cpp)"
