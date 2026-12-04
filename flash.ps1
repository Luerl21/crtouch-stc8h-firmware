<#
  Flashes a .hex into the CR-Touch STC8H1K17 with stcgal.

  STC chips enter the bootloader only on a COLD power-on, so: start this script,
  then switch the sensor power off and on. The script keeps retrying until the
  write succeeds or the timeout runs out.

  Usage:   .\flash.ps1 release\crtouch_out_T.hex
           .\flash.ps1 release\crtouch_out_original.hex -Port COM5 -Minutes 5
#>
param(
    [Parameter(Mandatory = $true)][string]$Hex,
    [string]$Port = 'COM4',
    [int]$Minutes = 10
)

if (-not (Test-Path $Hex)) { throw "File not found: $Hex" }
$deadline = (Get-Date).AddMinutes($Minutes)
$try = 0
while ((Get-Date) -lt $deadline) {
    if (-not ([System.IO.Ports.SerialPort]::GetPortNames() -contains $Port)) {
        Start-Sleep -Milliseconds 500
        continue
    }
    $try++
    Write-Host ("[{0:HH:mm:ss}] attempt {1}: waiting for the chip - power-cycle the sensor now" -f (Get-Date), $try)
    # -t 24000: firmware timing assumes the 24 MHz IRC
    # reset_pin_enabled=false: P5.4 (shared with RST) must stay a GPIO, it drives the solenoid
    $out = & python -m stcgal -P stc8g -p $Port -t 24000 -b 115200 -o reset_pin_enabled=false $Hex 2>&1 | Out-String
    Write-Host $out
    if ($out -match 'Finishing write: done') {
        Write-Host "FLASH OK" -ForegroundColor Green
        exit 0
    }
    Start-Sleep -Seconds 1
}
Write-Host "TIMEOUT" -ForegroundColor Red
exit 1
