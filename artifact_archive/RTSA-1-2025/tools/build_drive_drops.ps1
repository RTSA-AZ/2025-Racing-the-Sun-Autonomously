Param(
  [string]$PythonPath = "python"
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

function Invoke-Step($msg, [ScriptBlock]$block) {
  Write-Host "[STEP] $msg" -ForegroundColor Cyan
  & $block
}

# Repo root
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

# venv
$venvDir = Join-Path $root ".venv"
$pyExe = if ($IsWindows) { Join-Path $venvDir "Scripts\python.exe" } else { Join-Path $venvDir "bin/python" }

if (-not (Test-Path $pyExe)) {
  Invoke-Step "Create venv" { & $PythonPath -m venv .venv }
}

Invoke-Step "Upgrade pip + install deps" {
  & $pyExe -m pip install --upgrade pip
  & $pyExe -m pip install opencv-python numpy pandas matplotlib scipy shapely tqdm jsonschema
}

# 1) ROI pipeline on synthetic video
$roiDir = Join-Path $root "rtsa/Software/vision/roi_centerline"
Set-Location $roiDir
Invoke-Step "Generate synthetic lane video" { & $pyExe gen_synth.py }
Invoke-Step "Run roi_centerline" {
  & $pyExe roi_centerline.py --video synth_lane.mp4 --out ./sample_outputs --roi "0.05w,0.55h; 0.95w,0.55h; 1.0w,1.0h; 0.0w,1.0h" --track_width_ft 36 --sample_every 10 --limit_frames 180
}

# 2) Path metrics from centerline
$metricsDir = Join-Path $root "rtsa/Analysis/path_metrics"
Set-Location $metricsDir
Invoke-Step "Generate expected/actual paths" { & $pyExe gen_paths_from_centerline.py }
Invoke-Step "Compute path metrics" { & $pyExe path_metrics.py --expected_csv expected.csv --actual_csv actual.csv --out_dir ./out --threshold_ft 3 }

# 3) GPS path generation demo
$gpsDir = Join-Path $root "rtsa/Software/gps_path_gen"
Set-Location $gpsDir
Invoke-Step "Generate GPS demo" { & $pyExe gen_gps_demo.py }
Invoke-Step "Run gps_path_gen" { & $pyExe gps_path_gen.py --gps_csv gps_demo.csv --out_dir ./out }

# Summary
Set-Location $root
Write-Host "`n[SUMMARY] Artifacts ready to upload:" -ForegroundColor Green
Write-Host "- rtsa/Software/vision/roi_centerline/roi_centerline.py"
Write-Host "- rtsa/Software/vision/roi_centerline/sample_outputs/ (images, centerline.csv)"
Write-Host "- rtsa/Analysis/path_metrics/path_metrics.py"
Write-Host "- rtsa/Analysis/path_metrics/expected.csv, actual.csv, out/metrics.txt, out/overlay.png"
Write-Host "- rtsa/Software/gps_path_gen/gps_path_gen.py"
Write-Host "- rtsa/Software/gps_path_gen/out/centerline_ft.csv, out/centerline_local.geojson"
Write-Host "- rtsa/Reports/optical_resolution.md"
Write-Host "- rtsa/Logs/schema_v1/schema.json, example.jsonl"

