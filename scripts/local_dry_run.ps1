param(
    [ValidateSet("smoke", "serial-test", "motion-test")]
    [string]$Mode = "smoke",
    [string]$RuntimeLog = "tmp\local_smoke.jsonl"
)

$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ProjectRoot = Resolve-Path (Join-Path $ScriptDir "..")
Set-Location $ProjectRoot

$Python = Join-Path $ProjectRoot ".venv\Scripts\python.exe"
if (-not (Test-Path -LiteralPath $Python)) {
    python -m venv .venv
    & $Python -m pip install -r requirements-local.txt
}

switch ($Mode) {
    "serial-test" {
        & $Python src\main.py --comm dry-run --serial-test
    }
    "motion-test" {
        & $Python src\main.py --comm dry-run --motion-test
    }
    default {
        & $Python src\main.py --source none --comm dry-run --max-frames 1 --no-detector-ok --runtime-log $RuntimeLog
    }
}
