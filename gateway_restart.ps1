[CmdletBinding()]
param(
  [string]$SerialPort = "COM5",
  [int]$SerialBaud = 9600,
  [int]$WsPort = 8787,
  [switch]$NoStart
)

$ErrorActionPreference = "Stop"
$repoRoot = $PSScriptRoot
$serviceName = "gateway"
$gatewayDir = Join-Path $repoRoot "front\gateway"

function Stop-ProcessByPort {
  param([int]$LocalPort, [string]$Name)

  $pids = @()
  try {
    $pids = Get-NetTCPConnection -State Listen -LocalPort $LocalPort -ErrorAction Stop |
      Select-Object -ExpandProperty OwningProcess -Unique
  } catch {
    $rows = netstat -ano | Select-String -Pattern "LISTENING" | Select-String -Pattern "[:.]$LocalPort\s"
    if ($rows) {
      $pids = $rows | ForEach-Object { ($_ -split "\s+")[-1] } |
        Where-Object { $_ -match "^\d+$" } |
        ForEach-Object { [int]$_ } |
        Select-Object -Unique
    }
  }

  foreach ($pid in $pids) {
    if ($pid -gt 0 -and $pid -ne $PID) {
      Write-Host "[$Name] stop old process on port $LocalPort -> PID $pid"
      Stop-Process -Id $pid -Force -ErrorAction SilentlyContinue
    }
  }
}

function Stop-GatewayNode {
  param([string]$Name)

  try {
    $procs = Get-CimInstance Win32_Process -Filter "Name='node.exe'"
  } catch {
    return
  }

  foreach ($proc in $procs) {
    $cmdLine = [string]$proc.CommandLine
    if (-not $cmdLine) {
      continue
    }
    $cmdLow = $cmdLine.ToLower()
    if ($cmdLow.Contains("front\\gateway\\src\\index.js") -or $cmdLow.Contains("front/gateway/src/index.js")) {
      if ($proc.ProcessId -gt 0 -and $proc.ProcessId -ne $PID) {
        Write-Host "[$Name] stop old gateway node -> PID $($proc.ProcessId)"
        Stop-Process -Id $proc.ProcessId -Force -ErrorAction SilentlyContinue
      }
    }
  }
}

Write-Host "[$serviceName] clearing old process..."
Stop-ProcessByPort -LocalPort $WsPort -Name $serviceName
Stop-GatewayNode -Name $serviceName

if ($NoStart) {
  Write-Host "[$serviceName] NoStart=true, skip launch."
  exit 0
}

if (-not (Test-Path (Join-Path $gatewayDir "src\index.js"))) {
  Write-Error "[$serviceName] missing entry: $gatewayDir\src\index.js"
  exit 1
}

Write-Host "[$serviceName] starting new process..."
$cmd = "set SERIAL_PORT=$SerialPort&& set SERIAL_BAUD=$SerialBaud&& set WS_PORT=$WsPort&& npm start"
$proc = Start-Process `
  -FilePath "cmd.exe" `
  -ArgumentList @("/c", $cmd) `
  -WorkingDirectory $gatewayDir `
  -PassThru

Write-Host "[$serviceName] started. PID=$($proc.Id) WS=ws://127.0.0.1:$WsPort SERIAL=$SerialPort@$SerialBaud"
