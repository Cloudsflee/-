[CmdletBinding()]
param(
  [int]$Port = 8092,
  [switch]$NoStart
)

$ErrorActionPreference = "Stop"
$repoRoot = $PSScriptRoot
$serviceName = "temp_front"
$serveDir = Join-Path $repoRoot "temp_front"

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

Write-Host "[$serviceName] clearing old process..."
Stop-ProcessByPort -LocalPort $Port -Name $serviceName

if ($NoStart) {
  Write-Host "[$serviceName] NoStart=true, skip launch."
  exit 0
}

if (-not (Test-Path (Join-Path $serveDir "web\index.html"))) {
  Write-Error "[$serviceName] missing web entry: $serveDir\web\index.html (current branch has no temp_front)"
  exit 1
}

Write-Host "[$serviceName] starting new process..."
$proc = Start-Process `
  -FilePath "python" `
  -ArgumentList @("-m", "http.server", "$Port", "--bind", "0.0.0.0", "--directory", "$serveDir") `
  -WorkingDirectory $repoRoot `
  -PassThru

Write-Host "[$serviceName] started. PID=$($proc.Id) URL=http://127.0.0.1:$Port/web/index.html"
