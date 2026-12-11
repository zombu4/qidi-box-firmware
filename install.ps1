# One-line installer for the QIDI Box updater (Windows PowerShell).
#
#   irm https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.ps1 | iex
#
# It finds Python 3.8 or newer, builds a private environment with paramiko,
# downloads update_boxes.py from the newest release and checks it against
# that release's SHA256SUMS, installs a `qidi-box-update` command, and runs
# it once.  With options, e.g. everything without asking:
#
#   & ([scriptblock]::Create((irm https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.ps1))) --yes --ip 192.168.1.50
#
# Native programs (python, pip) are checked through $LASTEXITCODE, not
# through $ErrorActionPreference: in Windows PowerShell 5.1 a native
# program's stderr output can otherwise become a terminating error, which
# would end the script on paths that should only warn.  PowerShell's own
# cmdlets get -ErrorAction Stop where a failure must end the install.

$Repo = 'zombu4/qidi-box-firmware'
$App = 'qidi-box-update'

function Stop-Install($msg) {
    Write-Host "STOP: $msg" -ForegroundColor Red
    throw $msg
}

function Test-Python($cand) {
    $exe = $cand[0]
    $pre = @($cand | Select-Object -Skip 1)
    if (-not (Get-Command $exe -ErrorAction SilentlyContinue)) { return $false }
    $old = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        & $exe @pre -c 'import sys; sys.exit(0 if sys.version_info >= (3, 8) else 1)' 2>&1 | Out-Null
        return ($LASTEXITCODE -eq 0)
    } catch {
        return $false
    } finally {
        $ErrorActionPreference = $old
    }
}

function Invoke-Native($exe, [string[]]$argv) {
    $old = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        & $exe @argv 2>&1 | ForEach-Object { "$_" } | Out-Host
        return $LASTEXITCODE
    } finally {
        $ErrorActionPreference = $old
    }
}

$py = $null
foreach ($cand in @(@('py', '-3'), @('python'), @('python3'))) {
    if (Test-Python $cand) { $py = $cand; break }
}
if (-not $py) {
    Stop-Install 'Python 3.8 or newer is needed. Install it with: winget install Python.Python.3.12'
}

$cache = Join-Path $env:LOCALAPPDATA $App
$venv = Join-Path $cache 'venv'
$vpy = Join-Path $venv 'Scripts\python.exe'
New-Item -ItemType Directory -Force -Path $cache -ErrorAction Stop | Out-Null

if (-not (Test-Path $vpy)) {
    Write-Host "Setting up a private Python environment in $venv"
    $exe = $py[0]
    $pre = @($py | Select-Object -Skip 1)
    $rc = Invoke-Native $exe ($pre + @('-m', 'venv', $venv))
    if ($rc -ne 0 -or -not (Test-Path $vpy)) { Stop-Install 'could not create a Python venv' }
}
$rc = Invoke-Native $vpy @('-m', 'pip', 'install', '--quiet', '--disable-pip-version-check', 'paramiko')
if ($rc -ne 0) { Stop-Install "pip could not install paramiko into $venv" }
$rc = Invoke-Native $vpy @('-m', 'pip', 'install', '--quiet', '--disable-pip-version-check', 'keyring')
if ($rc -ne 0) {
    Write-Host 'keyring not available; the password will be kept in a file readable only by you'
}

Write-Host "Fetching the updater from the newest release of $Repo"
$headers = @{ 'User-Agent' = $App; 'Accept' = 'application/vnd.github+json' }
$rel = Invoke-RestMethod -Uri "https://api.github.com/repos/$Repo/releases/latest" -Headers $headers -ErrorAction Stop
$assets = @{}
foreach ($a in $rel.assets) { $assets[$a.name] = $a.browser_download_url }
foreach ($need in @('update_boxes.py', 'SHA256SUMS')) {
    if (-not $assets.ContainsKey($need)) { Stop-Install "release $($rel.tag_name) has no $need" }
}
$sumsFile = Join-Path $cache 'SHA256SUMS'
Invoke-WebRequest -UseBasicParsing -Uri $assets['SHA256SUMS'] -Headers @{ 'User-Agent' = $App } -OutFile $sumsFile -ErrorAction Stop
$want = $null
foreach ($line in (Get-Content -Path $sumsFile -ErrorAction Stop)) {
    if ($line.Trim() -match '^([0-9a-f]{64})\s+\*?update_boxes\.py$') { $want = $Matches[1] }
}
if (-not $want) { Stop-Install 'SHA256SUMS does not list update_boxes.py' }
$dest = Join-Path $cache 'update_boxes.py'
Invoke-WebRequest -UseBasicParsing -Uri $assets['update_boxes.py'] -Headers @{ 'User-Agent' = $App } -OutFile $dest -ErrorAction Stop
$got = (Get-FileHash -Algorithm SHA256 -Path $dest -ErrorAction Stop).Hash.ToLower()
if ($got -ne $want) {
    Remove-Item $dest
    Stop-Install "update_boxes.py has sha256 $got, SHA256SUMS says $want"
}
Write-Host "update_boxes.py from $($rel.tag_name), sha256 $got matches SHA256SUMS"

$bin = Join-Path $cache 'bin'
New-Item -ItemType Directory -Force -Path $bin -ErrorAction Stop | Out-Null
$launcher = Join-Path $bin "$App.cmd"
Set-Content -Path $launcher -Encoding ASCII -ErrorAction Stop -Value "@echo off`r`n`"$vpy`" `"$dest`" %*"
$userPath = [Environment]::GetEnvironmentVariable('Path', 'User')
if (-not $userPath) { $userPath = '' }
if (-not ($userPath -split ';' | Where-Object { $_ -eq $bin })) {
    $newPath = if ($userPath) { $userPath.TrimEnd(';') + ';' + $bin } else { $bin }
    [Environment]::SetEnvironmentVariable('Path', $newPath, 'User')
    Write-Host "Added $bin to your PATH (new windows will see it)"
}
$env:Path = "$env:Path;$bin"
Write-Host "Installed $launcher"

# Options given to the script are passed on to the updater (run through a
# script block, see the top); under plain "irm | iex" there are none.
& $vpy $dest @args
