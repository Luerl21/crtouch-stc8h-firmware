<#
  Builds every firmware in this repo with SDCC and copies the two main
  firmwares to .\release\.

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

# folder/source name -> release file name ('' = not released)
$targets = [ordered]@{
    'crtouch'         = 'crtouch_out_T.hex'
    'crtouch_origout' = 'crtouch_out_original.hex'
    'blink'           = ''
    'pinscan'         = ''
    'inscan'          = ''
    'soltest'         = ''
}

New-Item -ItemType Directory -Force "$root\release" | Out-Null

foreach ($name in $targets.Keys) {
    $dir = Join-Path $root $name
    Push-Location $dir
    try {
        Write-Host "==> $name" -ForegroundColor Cyan
        & sdcc -mmcs51 --model-small "$name.c"
        if ($LASTEXITCODE -ne 0) { throw "sdcc failed for $name" }
        & packihx "$name.ihx" | Set-Content -Encoding ascii "$name.hex"
        $rom = (Select-String -Path "$name.mem" -Pattern 'ROM/EPROM/FLASH').Line
        if ($rom) { Write-Host "    $($rom.Trim())" }
        if ($targets[$name]) {
            Copy-Item "$name.hex" (Join-Path "$root\release" $targets[$name]) -Force
            Write-Host "    -> release\$($targets[$name])" -ForegroundColor Green
        }
    } finally { Pop-Location }
}
