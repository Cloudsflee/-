[CmdletBinding()]
param(
  [string]$SerialPort = "COM5",
  [int]$SerialBaud = 9600,
  [int]$WsPort = 8787,
  [switch]$NoStart
)

$ErrorActionPreference = "Stop"

$repoRoot = $PSScriptRoot
$gatewayDir = Join-Path $repoRoot "front\gateway"
$serviceName = "gateway"

function Stop-ProcessByPort {
  param([int]$LocalPort)

  $pids = @()
  try {
    $pids = Get-NetTCPConnection -State Listen -LocalPort $LocalPort -ErrorAction Stop |
      Select-Object -ExpandProperty OwningProcess -Unique
  } catch {
    $netstat = netstat -ano | Select-String -Pattern "LISTENING" | Select-String -Pattern "[:.]$LocalPort\s"
    if ($netstat) {
      $pids = $netstat | ForEach-Object {
        ($_ -split "\s+")[-1]
      } | Where-Object { $_ -match "^\d+$" } | ForEach-Object { [int]$_ } | Select-Object -Unique
    }
  }

  foreach ($pid in $pids) {
    if ($pid -gt 0 -and $pid -ne $PID) {
      Write-Host "[$serviceName] stop process on port $LocalPort -> PID $pid"
      Stop-Process -Id $pid -Force -ErrorAction SilentlyContinue
    }
  }
}

function Stop-GatewayNodeProcess {
  param([string]$GatewayPath)

  $normPath = $GatewayPath.ToLower()
  try {
    $procs = Get-CimInstance Win32_Process -Filter "Name='node.exe'"
  } catch {
    return
  }

  foreach ($proc in $procs) {
    $cmd = [string]$proc.CommandLine
    if (-not $cmd) {
      continue
    }
    $low = $cmd.ToLower()
    if (
      $low.Contains("front\\gateway\\src\\index.js") -or
      $low.Contains("front/gateway/src/index.js") -or
      $low.Contains($normPath.ToLower()) -or
      $low.Contains($normPath.Replace("\", "/").ToLower())
    ) {
      if ($proc.ProcessId -and $proc.ProcessId -ne $PID) {
        Write-Host "[$serviceName] stop old gateway node -> PID $($proc.ProcessId)"
        Stop-Process -Id $proc.ProcessId -Force -ErrorAction SilentlyContinue
      }
    }
  }
}

Write-Host "[$serviceName] clearing old process..."
Stop-ProcessByPort -LocalPort $WsPort
Stop-GatewayNodeProcess -GatewayPath $gatewayDir

if ($NoStart) {
  Write-Host "[$serviceName] NoStart=true, skip launch."
  exit 0
}

Write-Host "[$serviceName] starting new process..."
$cmd = "set SERIAL_PORT=$SerialPort&& set SERIAL_BAUD=$SerialBaud&& set WS_PORT=$WsPort&& npm start"
$proc = Start-Process `
  -FilePath "cmd.exe" `
  -ArgumentList @("/c", $cmd) `
  -WorkingDirectory $gatewayDir `
  -PassThru

Write-Host "[$serviceName] started. PID=$($proc.Id) WS=ws://127.0.0.1:$WsPort SERIAL=$SerialPort@$SerialBaud"
