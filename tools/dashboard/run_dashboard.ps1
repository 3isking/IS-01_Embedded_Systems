<#
Start Mosquitto (reachable from the robot) and the robot dashboard together.

  .\tools\dashboard\run_dashboard.ps1              real robot
  .\tools\dashboard\run_dashboard.ps1 -Demo        fake data, no broker
  .\tools\dashboard\run_dashboard.ps1 -NoBrowser   don't open the page
  .\tools\dashboard\run_dashboard.ps1 -HttpPort 8081

Any other arguments go straight to dashboard.py, e.g. --http-host 0.0.0.0

The Mosquitto Windows service starts without a config file, so it only
listens on localhost and the robot cannot reach it. This script stops that
service (one UAC prompt) and runs Mosquitto with C:\Mosquitto\mosquitto-local.conf
in its own window with -v logging, so you can see the robot connect.
Ctrl+C here stops the dashboard and that Mosquitto. The service comes back
on the next reboot (or: Start-Service mosquitto, as admin).
#>
param(
    [switch]$Demo,
    [switch]$NoBrowser,
    [int]$HttpPort = 8080,
    [string]$Config = 'C:\Mosquitto\mosquitto-local.conf',
    [Parameter(ValueFromRemainingArguments = $true)][string[]]$DashboardArgs
)
$ErrorActionPreference = 'Stop'
$root = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$dashboard = Join-Path $PSScriptRoot 'dashboard.py'

function Get-BrokerListeners {
    @(Get-NetTCPConnection -LocalPort 1883 -State Listen -ErrorAction SilentlyContinue)
}

function Test-NetworkListener {
    [bool](@(Get-BrokerListeners) | Where-Object { $_.LocalAddress -eq '0.0.0.0' })
}

# Warn when the firmware's broker address is not one of this laptop's IPs
# (it changes whenever the laptop joins a different network).
function Test-BrokerIp {
    $secrets = Join-Path $root 'config\wifi_secrets.h'
    if (-not (Test-Path $secrets)) { return }
    $m = Select-String -Path $secrets -Pattern 'MQTT_BROKER_IP\s+"([^"]+)"' | Select-Object -First 1
    if (-not $m) { return }
    $want = $m.Matches[0].Groups[1].Value
    $mine = @(Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue |
        Where-Object { $_.IPAddress -notlike '127.*' -and $_.IPAddress -notlike '169.254.*' } |
        ForEach-Object { $_.IPAddress })
    if ($mine -contains $want) {
        Write-Host "Firmware broker IP $want matches this laptop." -ForegroundColor Green
    } else {
        Write-Warning ("config\wifi_secrets.h has MQTT_BROKER_IP = $want, but this laptop is " +
            ($mine -join ', ') + ". Update it, rebuild and reflash, or the robot can't connect.")
    }
}

function Stop-MosquittoService {
    $svc = Get-Service mosquitto -ErrorAction SilentlyContinue
    if ($svc -and $svc.Status -eq 'Running') {
        Write-Host 'Stopping the localhost-only Mosquitto service (accept the admin prompt)...'
        $admin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
            [Security.Principal.WindowsBuiltInRole]::Administrator)
        if ($admin) {
            Stop-Service mosquitto -Force
        } else {
            try {
                Start-Process powershell -Verb RunAs -Wait -WindowStyle Hidden `
                    -ArgumentList '-NoProfile -Command Stop-Service mosquitto -Force'
            } catch {
                throw 'Admin permission was declined, so the Mosquitto service still holds port 1883.'
            }
        }
    }
    for ($i = 0; $i -lt 20 -and @(Get-BrokerListeners).Count; $i++) { Start-Sleep -Milliseconds 250 }
    $left = @(Get-BrokerListeners)
    if ($left.Count) {
        $owner = Get-Process -Id $left[0].OwningProcess -ErrorAction SilentlyContinue
        throw "Port 1883 is still in use by $($owner.ProcessName) (PID $($left[0].OwningProcess)). Close it and try again."
    }
}

$broker = $null
$browserJob = $null
try {
    if (-not $Demo) {
        Test-BrokerIp
        if (Test-NetworkListener) {
            Write-Host 'Mosquitto is already listening on the network; using it.' -ForegroundColor Green
        } else {
            if (-not (Test-Path $Config)) { throw "Mosquitto config not found: $Config" }
            $exe = 'C:\Program Files\mosquitto\mosquitto.exe'
            if (-not (Test-Path $exe)) {
                $cmd = Get-Command mosquitto -ErrorAction SilentlyContinue
                if (-not $cmd) { throw 'mosquitto.exe not found. Install Mosquitto first.' }
                $exe = $cmd.Source
            }
            if (@(Get-BrokerListeners).Count) { Stop-MosquittoService }

            Write-Host "Starting Mosquitto with $Config (log in its own window)..."
            $broker = Start-Process -FilePath $exe -ArgumentList "-c `"$Config`" -v" -PassThru
            for ($i = 0; $i -lt 20 -and -not (Test-NetworkListener); $i++) {
                if ($broker.HasExited) {
                    throw "Mosquitto exited straight away (code $($broker.ExitCode)). Run it by hand to see why:`n  & `"$exe`" -c `"$Config`" -v"
                }
                Start-Sleep -Milliseconds 250
            }
            if (Test-NetworkListener) {
                Write-Host 'Mosquitto is listening on 0.0.0.0:1883 (reachable from the robot).' -ForegroundColor Green
            } else {
                Write-Warning 'Mosquitto started but is not listening on 0.0.0.0:1883 yet. Check its window.'
            }
        }
    }

    $python = if (Get-Command python -ErrorAction SilentlyContinue) { 'python' }
              elseif (Get-Command py -ErrorAction SilentlyContinue) { 'py' }
              else { throw 'Python not found on PATH.' }

    $url = "http://localhost:$HttpPort"
    if (-not $NoBrowser) {
        # Open the page once the dashboard's web server accepts connections.
        $browserJob = Start-Job -ArgumentList $HttpPort, $url -ScriptBlock {
            param($port, $url)
            for ($i = 0; $i -lt 60; $i++) {
                $c = New-Object Net.Sockets.TcpClient
                try { $c.Connect('127.0.0.1', $port); Start-Process $url; return }
                catch { Start-Sleep -Milliseconds 250 }
                finally { $c.Close() }
            }
        }
    }

    $pyArgs = @($dashboard, '--http-port', $HttpPort)
    if ($Demo) { $pyArgs += '--demo' }
    if ($DashboardArgs) { $pyArgs += $DashboardArgs }

    Write-Host "Dashboard: $url   (Ctrl+C to stop)" -ForegroundColor Cyan
    & $python @pyArgs
} finally {
    if ($browserJob) { Remove-Job $browserJob -Force -ErrorAction SilentlyContinue }
    if ($broker -and -not $broker.HasExited) {
        Write-Host 'Stopping Mosquitto...'
        Stop-Process -Id $broker.Id -Force -ErrorAction SilentlyContinue
    }
}
