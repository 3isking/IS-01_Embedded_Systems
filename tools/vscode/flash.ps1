# Copy the built .uf2 onto the Pico's RPI-RP2 drive (BOOTSEL mode).
param([string]$Pattern = "mtk3pico_smp1_usb_cdc_wifi_lwip_mqtt.uf2")

$root = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$uf2 = Get-ChildItem -Path (Join-Path $root "build_make") -Filter $Pattern -ErrorAction SilentlyContinue |
	Sort-Object LastWriteTime | Select-Object -Last 1
if (-not $uf2) {
	Write-Host "No $Pattern in build_make - run the build task first."
	exit 1
}
Write-Host "Image: $($uf2.Name)  (built $($uf2.LastWriteTime))"

$vol = $null
for ($i = 0; $i -lt 30 -and -not $vol; $i++) {
	$vol = Get-Volume -ErrorAction SilentlyContinue | Where-Object { $_.FileSystemLabel -eq "RPI-RP2" -and $_.DriveLetter }
	if (-not $vol) {
		if ($i -eq 0) { Write-Host "Waiting for RPI-RP2: hold BOOTSEL and plug in the Pico (30 s)..." }
		Start-Sleep -Seconds 1
	}
}
if (-not $vol) {
	Write-Host "RPI-RP2 drive not found."
	exit 1
}

$dest = "$($vol.DriveLetter):\"
Copy-Item -Path $uf2.FullName -Destination $dest
Write-Host "Flashed to $dest - the Pico reboots by itself. Open the Serial Monitor on its COM port at 115200."
