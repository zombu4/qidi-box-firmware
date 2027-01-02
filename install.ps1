# One-line installer for the QIDI Box updater (Windows PowerShell).
#
#   irm https://raw.githubusercontent.com/zombu4/qidi-box-firmware/main/install.ps1 | iex
#
# It finds Python 3.8 or newer (on PATH, through the py launcher or in the
# registry) or, when there is none, installs python.org's Python 3.13.17 for
# this user only, then builds a private environment with paramiko,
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

# Every python.exe registered by a python.org install (PEP 514), on PATH or not.
function Get-RegisteredPython {
    $roots = @('HKCU:\Software\Python\PythonCore',
               'HKLM:\SOFTWARE\Python\PythonCore',
               'HKLM:\SOFTWARE\WOW6432Node\Python\PythonCore')
    foreach ($root in $roots) {
        if (-not (Test-Path $root)) { continue }
        foreach ($tag in (Get-ChildItem -Path $root -ErrorAction SilentlyContinue)) {
            $ip = Join-Path $tag.PSPath 'InstallPath'
            if (-not (Test-Path $ip)) { continue }
            $key = Get-ItemProperty -Path $ip -ErrorAction SilentlyContinue
            if (-not $key) { continue }
            if ($key.ExecutablePath) {
                $key.ExecutablePath
            } elseif ($key.'(default)') {
                Join-Path $key.'(default)' 'python.exe'
            }
        }
    }
}

# Python is not on this machine: install python.org's Python 3.13.17 for this
# user only (no administrator rights, no PATH change) into the updater's own
# folder.  The installer is pinned by sha256.  Its options go in unattend.xml
# next to it, so no path passes through the installer's command line except
# the log's.  python.org makes this kind of installer up to Python 3.15.
function Install-Python($cache) {
    $arch = $env:PROCESSOR_ARCHITEW6432
    if (-not $arch) { $arch = $env:PROCESSOR_ARCHITECTURE }
    $pinned = @{
        'AMD64' = @('amd64', '5da012101ba2e17113a9a1cd901e9ce1441086f2b7ecb5de06ec94163899a190')
        'ARM64' = @('arm64', '3089a1977c32b26f5078e5a7d0285b7a861b8c96250c5dac3b6af59fbe9e9a75')
    }
    if (-not $pinned.ContainsKey("$arch")) {
        Stop-Install "Python 3.8 or newer is needed and there is no automatic install for a $arch processor. Install it with: winget install Python.Python.3.13"
    }
    $tag, $want = $pinned["$arch"]
    $name = "python-3.13.17-$tag.exe"
    # The folder is this process's own, so two installers never share it.
    $work = Join-Path $cache "python-setup.$PID"
    $target = Join-Path $cache 'python'
    $log = Join-Path $cache 'python-install.log'
    New-Item -ItemType Directory -Force -Path $work -ErrorAction Stop | Out-Null
    $exe = Join-Path $work $name

    Write-Host "Python 3.8 or newer was not found; installing Python 3.13.17 for this user into $target"
    try {
        $oldProgress = $ProgressPreference
        $ProgressPreference = 'SilentlyContinue'   # Windows PowerShell 5.1 downloads very slowly with the progress bar
        try {
            Invoke-WebRequest -UseBasicParsing -Uri "https://www.python.org/ftp/python/3.13.17/$name" `
                -Headers @{ 'User-Agent' = $App } -OutFile $exe -ErrorAction Stop
        } finally {
            $ProgressPreference = $oldProgress
        }
        $got = (Get-FileHash -Algorithm SHA256 -Path $exe -ErrorAction Stop).Hash.ToLower()
        if ($got -ne $want) {
            Remove-Item $exe
            Stop-Install "$name has sha256 $got, expected $want"
        }

        $opts = [ordered]@{
            'InstallAllUsers' = '0'; 'TargetDir' = $target; 'PrependPath' = '0'
            'Include_launcher' = '0'; 'InstallLauncherAllUsers' = '0'; 'Include_pip' = '1'
            'Include_test' = '0'; 'Include_doc' = '0'; 'Include_tcltk' = '0'
            'Shortcuts' = '0'; 'AssociateFiles' = '0'
        }
        $xml = "<Options>`r`n"
        foreach ($k in $opts.Keys) {
            $v = [System.Security.SecurityElement]::Escape($opts[$k])
            $xml += "    <Option Name=`"$k`" Value=`"$v`" />`r`n"
        }
        $xml += "</Options>`r`n"
        Set-Content -Path (Join-Path $work 'unattend.xml') -Encoding UTF8 -Value $xml -ErrorAction Stop

        $p = Start-Process -FilePath $exe -ArgumentList "/quiet /log `"$log`"" -Wait -PassThru -ErrorAction Stop
    } finally {
        # Removed after a failed download or install too.
        Remove-Item -Recurse -Force $work -ErrorAction SilentlyContinue
    }
    if ($p.ExitCode -ne 0 -and $p.ExitCode -ne 3010) {
        Stop-Install "the Python installer ended with code $($p.ExitCode); its log is $log"
    }

    $found = @()
    $ip = 'HKCU:\Software\Python\PythonCore\3.13\InstallPath'
    if (Test-Path $ip) {
        $key = Get-ItemProperty -Path $ip -ErrorAction SilentlyContinue
        if ($key -and $key.ExecutablePath) { $found += $key.ExecutablePath }
    }
    $found += (Join-Path $target 'python.exe')
    foreach ($f in $found) {
        if (Test-Python @($f)) { return , @($f) }
    }
    Stop-Install "Python was installed but no working python.exe was found; the installer's log is $log"
}

# TLS 1.2 for the downloads below on older .NET; -bor keeps what is already on.
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12

$cache = Join-Path $env:LOCALAPPDATA $App
$venv = Join-Path $cache 'venv'
$vpy = Join-Path $venv 'Scripts\python.exe'
New-Item -ItemType Directory -Force -Path $cache -ErrorAction Stop | Out-Null

$py = $null
foreach ($cand in @(@('py', '-3'), @('python'), @('python3'))) {
    if (Test-Python $cand) { $py = $cand; break }
}
if (-not $py) {
    foreach ($exe in (Get-RegisteredPython)) {
        if ($exe -and (Test-Python @($exe))) { $py = @($exe); break }
    }
}
if (-not $py) { $py = Install-Python $cache }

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
# The temporary names below carry this process's id, so two installers never
# write one file.
$sumsFile = Join-Path $cache "SHA256SUMS.$PID.new"
$want = $null
try {
    Invoke-WebRequest -UseBasicParsing -Uri $assets['SHA256SUMS'] -Headers @{ 'User-Agent' = $App } -OutFile $sumsFile -ErrorAction Stop
    foreach ($line in (Get-Content -LiteralPath $sumsFile -ErrorAction Stop)) {
        if ($line.Trim() -match '^([0-9a-f]{64})\s+\*?update_boxes\.py$') { $want = $Matches[1] }
    }
} finally {
    if (Test-Path -LiteralPath $sumsFile) {
        Remove-Item -Force -LiteralPath $sumsFile -ErrorAction SilentlyContinue
    }
}
if (-not $want) { Stop-Install 'SHA256SUMS does not list update_boxes.py' }
$dest = Join-Path $cache 'update_boxes.py'
# Downloaded beside the installed updater and moved over it only once its
# sha256 matches, so a failed or wrong download leaves the old updater as it
# was.
$tmp = "$dest.$PID.new"
try {
    Invoke-WebRequest -UseBasicParsing -Uri $assets['update_boxes.py'] -Headers @{ 'User-Agent' = $App } -OutFile $tmp -ErrorAction Stop
    $got = (Get-FileHash -Algorithm SHA256 -LiteralPath $tmp -ErrorAction Stop).Hash.ToLower()
    if ($got -ne $want) {
        Stop-Install "update_boxes.py has sha256 $got, SHA256SUMS says $want"
    }
    Move-Item -Force -LiteralPath $tmp -Destination $dest -ErrorAction Stop
} finally {
    if (Test-Path -LiteralPath $tmp) {
        Remove-Item -Force -LiteralPath $tmp -ErrorAction SilentlyContinue
    }
}
Write-Host "update_boxes.py from $($rel.tag_name), sha256 $got matches SHA256SUMS"

$bin = Join-Path $cache 'bin'
New-Item -ItemType Directory -Force -Path $bin -ErrorAction Stop | Out-Null
$launcher = Join-Path $bin "$App.cmd"
# The launcher names the files through %LOCALAPPDATA%, which cmd.exe expands
# when it runs: writing the expanded paths as ASCII turns every non-ASCII
# letter of a user name into "?".  Same
# folder as $cache above; single quotes keep PowerShell from expanding it.
$cmd = '@echo off' + "`r`n" + '"%LOCALAPPDATA%\qidi-box-update\venv\Scripts\python.exe" "%LOCALAPPDATA%\qidi-box-update\update_boxes.py" %*'
# Written beside the launcher and moved over it, so a full disk leaves the old
# launcher as it was.
$launcherTmp = "$launcher.$PID.new"
try {
    Set-Content -LiteralPath $launcherTmp -Encoding ASCII -ErrorAction Stop -Value $cmd
    Move-Item -Force -LiteralPath $launcherTmp -Destination $launcher -ErrorAction Stop
} finally {
    if (Test-Path -LiteralPath $launcherTmp) {
        Remove-Item -Force -LiteralPath $launcherTmp -ErrorAction SilentlyContinue
    }
}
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
# The updater's exit code is passed on.
# "exit" is used only when this runs from a script file: under "irm | iex"
# or a script block it would close the user's window, so a failure is thrown
# there instead (the code stays in $LASTEXITCODE).
$rc = $LASTEXITCODE
if ($PSCommandPath) { exit $rc }
elseif ($rc -ne 0) { throw "qidi-box-update ended with exit code $rc" }
