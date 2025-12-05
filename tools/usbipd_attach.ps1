# Requires: Windows PowerShell (Run as Administrator)
# Purpose: List USB devices and attach selected devices to WSL using usbipd-win.
# Usage:
#   Right-click PowerShell → Run as Administrator
#   cd <repo>\tools
#   .\usbipd_attach.ps1            # interactive prompt
#   .\usbipd_attach.ps1 -BusIds "1-7 1-8 1-9"  # attach specific bus ids

param(
  [string]$BusIds = ""
)

function Require-Admin {
  $isAdmin = ([Security.Principal.WindowsPrincipal] [Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
  if (-not $isAdmin) {
    Write-Error "Please run this script in an elevated PowerShell (Run as Administrator)."
    exit 1
  }
}

function Ensure-Usbipd {
  if (-not (Get-Command usbipd -ErrorAction SilentlyContinue)) {
    Write-Warning "usbipd is not installed. Installing via winget..."
    winget install --source winget usbipd | Out-Null
  }
}

Require-Admin
Ensure-Usbipd

Write-Host "Listing USB devices (note BusId for your cameras):" -ForegroundColor Cyan
usbipd list

if (-not $BusIds) {
  $BusIds = Read-Host "Enter one or more BusIds to attach (separated by spaces)"
}

$ids = $BusIds -split "\s+" | Where-Object { $_ -ne "" }
if ($ids.Count -eq 0) {
  Write-Error "No BusIds provided. Exiting."
  exit 1
}

foreach ($id in $ids) {
  Write-Host "Attaching BusId $id to WSL..." -ForegroundColor Yellow
  try {
    # Detach if already attached, ignore failures
    usbipd wsl detach --busid $id 2>$null | Out-Null
  } catch {}
  usbipd wsl attach --busid $id
}

Write-Host "Done. In your WSL shell, verify with: ls /dev/video*" -ForegroundColor Green

