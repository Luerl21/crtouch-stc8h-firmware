<#
  Builds both CR-Touch firmwares (from crtouch\crtouch.c) and the test firmwares
  with SDCC. The two main .hex files end up in .\release\.

  Usage:   .\build.ps1                  # SDCC on PATH or in %LOCALAPPDATA%\sdcc\bin
           .\build.ps1 -SdccBin C:\SDCC\bin
#>
param([string]$SdccBin = "")

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot

if ($SdccBin) {
    $env:PATH = "$SdccBin;$env:PATH"
} elseif (-not (Get-Command sdcc -ErrorAction SilentlyContinue) -and (Test-Path "$env:LOCALAPPDATA\sdcc\bin")) {
    $env:PATH = "$env:LOCALAPPDATA\sdcc\bin;$env:PATH"
}
if (-not (Get-Command sdcc -ErrorAction SilentlyContinue)) { throw "sdcc not found. Install SDCC or pass -SdccBin." }

function Build-Hex([string]$Src, [string]$OutDir, [string]$Name, [string[]]$Defines) {
    New-Item -ItemType Directory -Force $OutDir | Out-Null
    $args = @('-mmcs51', '--model-small') + ($Defines | ForEach-Object { "-D$_" }) + @('-o', "$OutDir\$Name.ihx", $Src)
    & sdcc @args
    if ($LASTEXITCODE -ne 0) { throw "sdcc failed for $Name" }
    & packihx "$OutDir\$Name.ihx" | Set-Content -Encoding ascii "$OutDir\$Name.hex"
    $rom = (Select-String -Path "$OutDir\$Name.mem" -Pattern 'ROM/EPROM/FLASH').Line
    if ($rom) { Write-Host "    $($rom.Trim())" }
    return "$OutDir\$Name.hex"
}

New-Item -ItemType Directory -Force "$root\release" | Out-Null

$main = @(
    @{ Name = 'crtouch_out_T';        Defines = @() },
    @{ Name = 'crtouch_out_original'; Defines = @('OUT_ORIGINAL') }
)
foreach ($v in $main) {
    Write-Host "==> $($v.Name)" -ForegroundColor Cyan
    $hex = Build-Hex "$root\crtouch\crtouch.c" "$root\build\$($v.Name)" $v.Name $v.Defines
    Copy-Item $hex "$root\release\$($v.Name).hex" -Force
    Write-Host "    -> release\$($v.Name).hex" -ForegroundColor Green
}

foreach ($t in 'blink', 'pinscan', 'inscan', 'soltest') {
    Write-Host "==> $t" -ForegroundColor Cyan
    $hex = Build-Hex "$root\$t\$t.c" "$root\build\$t" $t @()
    Copy-Item $hex "$root\$t\$t.hex" -Force
}
