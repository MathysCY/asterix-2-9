<#
.SYNOPSIS
    Launches the Astérix 2-9 Software-in-the-Loop (SIL) stack:
    1) C++20 Flight Software + Python 6-DoF Orbital Digital Twin (FastAPI + WebSocket on :8000)
    2) React + Three.js Mission Control 3D Ground Station (Vite on :5173)
#>

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
$FswBin = Join-Path $RepoRoot "fsw\build\asterix_fsw.exe"

if (-not (Test-Path $FswBin)) {
    Write-Host "Building C++20 Flight Software..." -ForegroundColor Cyan
    cmake -S "$RepoRoot\fsw" -B "$RepoRoot\fsw\build" -G Ninja -DCMAKE_BUILD_TYPE=Release
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    cmake --build "$RepoRoot\fsw\build"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

Write-Host "Starting Astérix 2-9 SIL Bridge & Orbital Twin (http://127.0.0.1:8000)..." -ForegroundColor Cyan
$SimProc = Start-Process -FilePath "uv" `
    -ArgumentList "run", "uvicorn", "asterix_sim.server:app", "--host", "127.0.0.1", "--port", "8000" `
    -WorkingDirectory "$RepoRoot\sim" `
    -PassThru

Start-Sleep -Seconds 2

Write-Host "Starting Mission Control 3D Ground Station (http://localhost:5173)..." -ForegroundColor Green
Write-Host "Press Ctrl+C to stop Mission Control and terminate the SIL backend." -ForegroundColor Yellow

try {
    Push-Location "$RepoRoot\ground-station"
    npm run dev
} finally {
    Pop-Location -ErrorAction SilentlyContinue
    if ($SimProc -and -not $SimProc.HasExited) {
        Write-Host "Stopping SIL Bridge & FSW..." -ForegroundColor DarkGray
        Stop-Process -Id $SimProc.Id -Force -ErrorAction SilentlyContinue
    }
}
