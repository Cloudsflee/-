[CmdletBinding()]
param(
  [switch]$NoStart
)

$ErrorActionPreference = "Stop"

$repoRoot = $PSScriptRoot
$serviceName = "teach_front"
$port = 8091
$serveDir = Join-Path $repoRoot "teach_front"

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
      Write-Host "[$serviceName] stop old process on port $LocalPort -> PID $pid"
      Stop-Process -Id $pid -Force -ErrorAction SilentlyContinue
    }
  }
}

Write-Host "[$serviceName] clearing old process..."
Stop-ProcessByPort -LocalPort $port

if ($NoStart) {
  Write-Host "[$serviceName] NoStart=true, skip launch."
  exit 0
}

Write-Host "[$serviceName] starting new process..."
$proc = Start-Process `
  -FilePath "python" `
  -ArgumentList @("-m", "http.server", "$port", "--bind", "0.0.0.0", "--directory", "$serveDir") `
  -WorkingDirectory $repoRoot `
  -PassThru

Write-Host "[$serviceName] started. PID=$($proc.Id) URL=http://127.0.0.1:$port/web/index.html"
