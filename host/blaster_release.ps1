# Switch the USB-Blaster's AS-header outputs off so the FPGA can boot from the EPCS.
#
# The user's CH552G-based clone keeps driving the header (nCONFIG included) after Quartus finishes.
# One bit-bang byte with OE clear releases it:
#   bit 0 DCLK=0, 1 nCONFIG=1, 2 nCE=0, 3 nCS=1, 4 ASDI=0, 5 OE=0  ->  0x0A
# usbblstr64.dll is FTDI's D2XX library renamed, so FT_Open/FT_Write reach the device directly.
# jtagserver holds the device open, so it is stopped first.
#
# Run in the VM:  powershell -NoProfile -ExecutionPolicy Bypass -File Z:\onechip8088\host\blaster_release.ps1
param([switch]$LeaveServerStopped)
$ErrorActionPreference = 'Stop'

Add-Type -Namespace Blaster -Name Ft -MemberDefinition @'
[DllImport("usbblstr64.dll")] public static extern uint FT_Open(int index, out IntPtr handle);
[DllImport("usbblstr64.dll")] public static extern uint FT_Write(IntPtr handle, byte[] buf, uint len, out uint written);
[DllImport("usbblstr64.dll")] public static extern uint FT_Close(IntPtr handle);
'@

Stop-Service jtagserver -Force

$h = [IntPtr]::Zero
$st = [Blaster.Ft]::FT_Open(0, [ref]$h)
if ($st -ne 0) { Write-Output "FT_Open failed (status $st)"; exit 1 }
$written = [uint32]0
$st = [Blaster.Ft]::FT_Write($h, [byte[]](0x0A), 1, [ref]$written)
[void][Blaster.Ft]::FT_Close($h)
if ($st -ne 0 -or $written -ne 1) { Write-Output "FT_Write failed (status $st)"; exit 1 }
Write-Output "released"

if (-not $LeaveServerStopped) { Start-Service jtagserver }
