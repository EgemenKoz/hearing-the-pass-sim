<#
.SYNOPSIS
    Copy the Hearing the Pass runtime files from this laptop to the robot (Jetson Orin).

.DESCRIPTION
    Packs src/, scripts/, launch/, config/, stimuli/ plus package.xml, CMakeLists.txt and
    setup.bash (needed so roslaunch finds the package moborobo_hri) into one tar.gz, copies it
    with scp to the Orin at ~/moborobo_orin_nav/src/hearing_the_pass and unpacks it there. The
    moborobo_nav container sees that folder as /root/catkin_ws/src/hearing_the_pass.

    On the Orin the old runtime folders are replaced (stale files removed); data/ and logs/
    are never touched. Line endings of text files are forced to LF and scripts are made
    executable. When the container is running, unpacking happens inside it (as root, because
    Python run in the container leaves root-owned __pycache__ folders), every .py file is
    compiled with the robot's Python 3.8 and the config is validated; the files are then
    handed back to the host user.

    Nothing is started and the robot does not move.

.PARAMETER OrinHost
    user@host of the Orin (default: $env:MOBOROBOT_HOST or moborobot@192.168.137.251).
.PARAMETER RemoteDir
    Target folder relative to the remote home (default moborobo_orin_nav/src/hearing_the_pass).
.PARAMETER ContainerDir
    The same folder as seen inside the container (default /root/catkin_ws/src/hearing_the_pass).
.PARAMETER Container
    Docker container name (default moborobo_nav).
.PARAMETER DryRun
    Build the package locally and print what would be done; no ssh / scp.
.PARAMETER PullData
    Instead of deploying, copy the robot's data/ folder to data_from_robot\<timestamp>\ in this
    repo (never overwrites local files). Participant data: keep it out of git.

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File scripts\deploy_to_orin.ps1
    powershell -ExecutionPolicy Bypass -File scripts\deploy_to_orin.ps1 -DryRun
    powershell -ExecutionPolicy Bypass -File scripts\deploy_to_orin.ps1 -PullData
#>
param(
    [string]$OrinHost = $(if ($env:MOBOROBOT_HOST) { $env:MOBOROBOT_HOST } else { "moborobot@192.168.137.251" }),
    [string]$RemoteDir = "moborobo_orin_nav/src/hearing_the_pass",
    [string]$ContainerDir = "/root/catkin_ws/src/hearing_the_pass",
    [string]$Container = "moborobo_nav",
    [switch]$DryRun,
    [switch]$PullData
)

$ErrorActionPreference = "Stop"
$Repo = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$SshOpts = @("-o", "ConnectTimeout=5")
$Dirs = @("src", "scripts", "launch", "config", "stimuli")
$Files = @("package.xml", "CMakeLists.txt", "setup.bash")
$TextExt = @(".py", ".sh", ".launch", ".yaml", ".yml", ".bash", ".xml", ".txt", ".md", ".world", ".xacro")

function Invoke-Native([string]$Exe, [string[]]$ArgList) {
    Write-Host ("> " + $Exe + " " + ($ArgList -join " ")) -ForegroundColor DarkGray
    if ($DryRun) { return }
    & $Exe @ArgList
    if ($LASTEXITCODE -ne 0) { throw "$Exe failed (exit code $LASTEXITCODE)" }
}

foreach ($tool in @("ssh.exe", "scp.exe")) {
    if (-not $DryRun -and -not (Get-Command $tool -ErrorAction SilentlyContinue)) {
        throw "$tool not found (Settings > Apps > Optional features > OpenSSH Client)."
    }
}

# ------------------------------------------------------------------ pull data
if ($PullData) {
    $stamp = Get-Date -Format "yyyyMMdd_HHmmss"
    $dest = Join-Path $Repo (Join-Path "data_from_robot" $stamp)
    if (-not $DryRun) { New-Item -ItemType Directory -Path $dest | Out-Null }
    Invoke-Native "scp.exe" (@($SshOpts) + @("-r", "${OrinHost}:~/$RemoteDir/data", $dest))
    Write-Host "Robot data copied to $dest (participant data: do not commit it)." -ForegroundColor Green
    return
}

# ------------------------------------------------------------------ pack
$items = @()
foreach ($d in $Dirs + $Files) {
    if (Test-Path (Join-Path $Repo $d)) { $items += $d } else { Write-Warning "missing in repo, skipped: $d" }
}
if (-not ($items -contains "src") -or -not ($items -contains "scripts")) { throw "src/ and scripts/ are required" }

# CRLF check (the Orin fixes line endings anyway, but tell the user)
$crlf = @()
foreach ($d in $items) {
    $p = Join-Path $Repo $d
    $list = if (Test-Path $p -PathType Container) { Get-ChildItem $p -Recurse -File } else { Get-Item $p }
    foreach ($f in $list) {
        if ($TextExt -notcontains $f.Extension.ToLower()) { continue }
        if ($f.FullName -match "__pycache__") { continue }
        $bytes = [System.IO.File]::ReadAllBytes($f.FullName)
        if ([Array]::IndexOf($bytes, [byte]13) -ge 0) { $crlf += $f.FullName.Substring($Repo.Length + 1) }
    }
}
if ($crlf.Count -gt 0) {
    Write-Warning ("CRLF line endings in: " + ($crlf -join ", ") + " (converted to LF on the Orin)")
}

$tar = Join-Path $env:SystemRoot "System32\tar.exe"
if (-not (Test-Path $tar)) { $tar = (Get-Command tar.exe).Source }
$tmp = Join-Path $env:TEMP ("hearing_the_pass_deploy_" + [guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $tmp | Out-Null
$tgz = Join-Path $tmp "deploy.tgz"
$tarArgs = @("-czf", $tgz, "--exclude=__pycache__", "--exclude=*.pyc", "--exclude=.pytest_cache",
             "-C", $Repo) + $items
& $tar @tarArgs
if ($LASTEXITCODE -ne 0) { throw "tar failed (exit code $LASTEXITCODE)" }
$commit = ""
try { $commit = (& git -C $Repo rev-parse --short HEAD 2>$null) } catch { $commit = "" }
$dirty = ""
try { if ((& git -C $Repo status --porcelain 2>$null)) { $dirty = " (+ uncommitted changes)" } } catch { }
$sizeKb = [math]::Round((Get-Item $tgz).Length / 1024)
Write-Host "Packed $($items -join ', ') -> $sizeKb KiB, git $commit$dirty" -ForegroundColor Cyan

# ------------------------------------------------------------------ remote script (LF)
$remote = @'
#!/usr/bin/env bash
set -e
D="$HOME/__REMOTE_DIR__"
C="__CONTAINER__"
CD="__CONTAINER_DIR__"
UNPACK='set -e; cd "$1"; rm -rf src scripts launch config stimuli; tar --no-same-owner --warning=no-unknown-keyword -xzf .deploy.tgz;
find src scripts launch config stimuli package.xml CMakeLists.txt setup.bash -type f \( -name "*.py" -o -name "*.sh" -o -name "*.launch" -o -name "*.yaml" -o -name "*.yml" -o -name "*.bash" -o -name "*.xml" -o -name "*.txt" -o -name "*.md" \) -exec sed -i "s/\r\$//" {} + 2>/dev/null || true;
chmod +x scripts/*.py scripts/*.sh 2>/dev/null || true;
printf "%s\n" "__DEPLOY_INFO__" > DEPLOYED.txt'
CHECK='import sys, glob, py_compile
repo = sys.argv[1]
sys.path.insert(0, repo + "/src")
bad = 0
for f in sorted(glob.glob(repo + "/src/hearing_pass/*.py") + glob.glob(repo + "/scripts/*.py")):
    try:
        py_compile.compile(f, doraise=True)
    except py_compile.PyCompileError as e:
        bad += 1
        print("COMPILE ERROR:", e)
import numpy
print("python %s, numpy %s: %s" % (sys.version.split()[0], numpy.__version__,
      "all files compile" if not bad else "%d file(s) do NOT compile" % bad))
from hearing_pass.config import load_config, validate
cfg = load_config()
for w in validate(cfg):
    print("config WARNING:", w)
print("config OK: robot.v_robot %.2f m/s, corridor.width %.2f m, audio %s %s" % (
    cfg.get_path("robot.v_robot"), cfg.get_path("corridor.width"),
    cfg.get_path("audio.mode"), cfg.get_path("audio.aplay_device")))
sys.exit(1 if bad else 0)'
if docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "$C"; then
    echo "unpacking inside container $C at $CD"
    docker exec "$C" bash -c "$UNPACK" _ "$CD"
    docker exec "$C" python3 -c "$CHECK" "$CD" || echo "CHECK FAILED (see above)"
    docker exec "$C" bash -c "cd '$CD' && chown -R $(id -u):$(id -g) src scripts launch config stimuli package.xml CMakeLists.txt setup.bash DEPLOYED.txt 2>/dev/null" || true
else
    echo "container $C is not running: unpacking on the host as $(whoami) (no Python 3.8 check)"
    bash -c "$UNPACK" _ "$D"
fi
rm -f "$D/.deploy.tgz" "$D/.deploy.sh"
echo "deployed to $D  (container: $CD)"
cat "$D/DEPLOYED.txt"
'@
$info = "deployed $(Get-Date -Format s) from $env:COMPUTERNAME git $commit$dirty"
$remote = $remote.Replace("__REMOTE_DIR__", $RemoteDir).Replace("__CONTAINER_DIR__", $ContainerDir)
$remote = $remote.Replace("__CONTAINER__", $Container).Replace("__DEPLOY_INFO__", $info)
$remoteSh = Join-Path $tmp "deploy.sh"
[System.IO.File]::WriteAllText($remoteSh, $remote.Replace("`r`n", "`n"), (New-Object System.Text.UTF8Encoding $false))

# ------------------------------------------------------------------ copy + unpack
try {
    if (-not $DryRun) {
        $ip = ($OrinHost -split "@")[-1]
        if (-not (Test-Connection -ComputerName $ip -Count 1 -Quiet)) {
            throw "$ip does not answer. Is the laptop hotspot 'moborobot' on and the Orin connected?"
        }
    }
    Invoke-Native "ssh.exe" (@($SshOpts) + @($OrinHost, "mkdir -p ~/$RemoteDir"))
    Invoke-Native "scp.exe" (@($SshOpts) + @($tgz, "${OrinHost}:~/$RemoteDir/.deploy.tgz"))
    Invoke-Native "scp.exe" (@($SshOpts) + @($remoteSh, "${OrinHost}:~/$RemoteDir/.deploy.sh"))
    Invoke-Native "ssh.exe" (@($SshOpts) + @($OrinHost, "bash ~/$RemoteDir/.deploy.sh"))
} finally {
    Remove-Item -Recurse -Force $tmp -ErrorAction SilentlyContinue
}

if ($DryRun) { Write-Host "Dry run: nothing was copied." -ForegroundColor Yellow }
Write-Host ""
Write-Host "Next steps (docs/reference/ROBOT.md):" -ForegroundColor Green
Write-Host "  1. roscore + motor: .\moborobo.ps1 joystick   (NOT [2] autonomous: move_base also drives /cmd_vel)"
Write-Host "     LiDAR:          ssh -t $OrinHost ~/mrun.sh lidar"
Write-Host "  2. check:   ssh -t $OrinHost docker exec -it $Container bash $ContainerDir/scripts/robot_session.sh check"
Write-Host "  3. study:   ssh -t $OrinHost docker exec -it $Container bash $ContainerDir/scripts/robot_session.sh launch"
Write-Host "  4. session: ssh -t $OrinHost docker exec -it $Container bash $ContainerDir/scripts/robot_session.sh session <participant>"
Write-Host "  data back:  powershell -ExecutionPolicy Bypass -File scripts\deploy_to_orin.ps1 -PullData"
