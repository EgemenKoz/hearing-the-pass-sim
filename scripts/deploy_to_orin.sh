#!/usr/bin/env bash
# deploy_to_orin.sh - copy the Hearing the Pass runtime files from this laptop to the robot
# (Jetson Orin). Linux port of scripts/deploy_to_orin.ps1; keep the two files in step.
#
# Packs src/, scripts/, launch/, config/, stimuli/ plus package.xml, CMakeLists.txt and
# setup.bash (needed so roslaunch finds the package moborobo_hri) into one tar.gz, copies it
# with scp to the Orin at ~/moborobo_orin_nav/src/hearing_the_pass and unpacks it there. The
# moborobo_nav container sees that folder as /root/catkin_ws/src/hearing_the_pass.
#
# On the Orin the old runtime folders are replaced (stale files removed); data/ and logs/
# are never touched. Line endings of text files are forced to LF and scripts are made
# executable. When the container is running, unpacking happens inside it (as root, because
# Python run in the container leaves root-owned __pycache__ folders), every .py file is
# compiled with the robot's Python 3.8 and the config is validated; the files are then
# handed back to the host user.
#
# Nothing is started and the robot does not move.
#
# Options (PowerShell name in deploy_to_orin.ps1 -> name here):
#   -OrinHost <user@host>   -> --orin-host <user@host>   user@host of the Orin (default:
#                                                        $MOBOROBOT_HOST or moborobot@192.168.137.251)
#   -RemoteDir <dir>        -> --remote-dir <dir>        target folder relative to the remote home
#                                                        (default moborobo_orin_nav/src/hearing_the_pass)
#   -ContainerDir <dir>     -> --container-dir <dir>     the same folder as seen inside the container
#                                                        (default /root/catkin_ws/src/hearing_the_pass)
#   -Container <name>       -> --container <name>        Docker container name (default moborobo_nav)
#   -DryRun                 -> --dry-run                 build the package locally and print what would
#                                                        be done; no ssh / scp
#   -PullData               -> --pull-data               instead of deploying, copy the robot's data/
#                                                        folder to data_from_robot/<timestamp>/ in this
#                                                        repo (never overwrites local files).
#                                                        Participant data: keep it out of git.
#   (Get-Help)              -> -h, --help                print this header
# "--option value" and "--option=value" are both accepted; a value may not be empty or
# start with "-".
#
# Extra checks that deploy_to_orin.ps1 does NOT have (the values are spliced unquoted into
# the remote script that runs "rm -rf src scripts ..." in that folder): --remote-dir must be
# a relative path below the remote home (not empty, "/", "~", no leading "/" or "-", no "."
# or ".." components); --container-dir (absolute is fine) and --container must not be empty
# or start with "-"; none of the three may contain whitespace or any of $ ` " ' \ ; & | < >
# ( ) * ? [ ].
#
# Examples:
#   scripts/deploy_to_orin.sh
#   scripts/deploy_to_orin.sh --dry-run
#   scripts/deploy_to_orin.sh --pull-data

set -u

OrinHost="${MOBOROBOT_HOST:-moborobot@192.168.137.251}"
RemoteDir="moborobo_orin_nav/src/hearing_the_pass"
ContainerDir="/root/catkin_ws/src/hearing_the_pass"
Container="moborobo_nav"
DryRun=0
PullData=0

die() { echo "ERROR: $*" >&2; exit 1; }
warn() { echo "WARNING: $*" >&2; }

while [ $# -gt 0 ]; do
    case "$1" in
        --orin-host|--remote-dir|--container-dir|--container)
            [ $# -ge 2 ] || { echo "ERROR: $1 needs a value" >&2; exit 2; }
            opt="$1"; val="$2"; shift 2 ;;
        --orin-host=*|--remote-dir=*|--container-dir=*|--container=*)
            opt="${1%%=*}"; val="${1#*=}"; shift ;;
        --dry-run)   DryRun=1; shift; continue ;;
        --pull-data) PullData=1; shift; continue ;;
        -h|--help)   sed -n '2,48p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "ERROR: unknown argument: $1 (see --help)" >&2; exit 2 ;;
    esac
    case "$val" in
        ""|-*) echo "ERROR: $opt needs a value (got '$val'; see --help)" >&2; exit 2 ;;
    esac
    case "$opt" in
        --orin-host)     OrinHost="$val" ;;
        --remote-dir)    RemoteDir="$val" ;;
        --container-dir) ContainerDir="$val" ;;
        --container)     Container="$val" ;;
    esac
done

# (not in deploy_to_orin.ps1) refuse values that are unsafe in the generated remote script
Meta='$`"'"'"'\;&|<>()*?[]'
unsafe_chars() {   # true when $1 holds whitespace or one of the characters in $Meta
    local i
    [[ "$1" == *[[:space:]]* ]] && return 0
    for (( i = 0; i < ${#Meta}; i++ )); do [[ "$1" == *"${Meta:i:1}"* ]] && return 0; done
    return 1
}
case "$RemoteDir" in
    ""|"~"|/*|-*) die "--remote-dir '$RemoteDir' is not allowed (must be a folder below the remote home)" ;;
esac
case "/$RemoteDir/" in
    */./*|*/../*) die "--remote-dir '$RemoteDir' must not contain '.' or '..' components" ;;
esac
case "$ContainerDir" in
    ""|/|-*) die "--container-dir '$ContainerDir' is not allowed" ;;
esac
case "/$ContainerDir/" in
    */./*|*/../*) die "--container-dir '$ContainerDir' must not contain '.' or '..' components" ;;
esac
case "$Container" in
    ""|-*) die "--container '$Container' is not allowed" ;;
esac
unsafe_chars "$RemoteDir"    && die "--remote-dir contains whitespace or a shell metacharacter"
unsafe_chars "$ContainerDir" && die "--container-dir contains whitespace or a shell metacharacter"
unsafe_chars "$Container"    && die "--container contains whitespace or a shell metacharacter"

# real location of this script (follows symlinks; CDPATH must not change where cd goes)
Self="$(readlink -f -- "${BASH_SOURCE[0]}")" || die "cannot resolve the script path"
Repo="$(unset CDPATH; cd -P -- "$(dirname -- "$Self")/.." && pwd -P)" || die "cannot resolve the repo folder"
SshOpts=(-o ConnectTimeout=5)
Dirs=(src scripts launch config stimuli)
Files=(package.xml CMakeLists.txt setup.bash)
TextExt=(.py .sh .launch .yaml .yml .bash .xml .txt .md .world .xacro)

# print the command; run it unless --dry-run; stop the script when it fails
invoke_native() {
    echo "> $*"
    [ "$DryRun" = 1 ] && return 0
    "$@"
    local rc=$?
    [ "$rc" -eq 0 ] || die "$1 failed (exit code $rc)"
}

for tool in ssh scp; do
    if [ "$DryRun" != 1 ] && ! command -v "$tool" >/dev/null 2>&1; then
        die "$tool not found (sudo apt install openssh-client)."
    fi
done
# ping is only used before a real deploy (not for --pull-data, not for --dry-run)
if [ "$DryRun" != 1 ] && [ "$PullData" != 1 ] && ! command -v ping >/dev/null 2>&1; then
    die "ping not found (sudo apt install iputils-ping)."
fi

# ------------------------------------------------------------------ pull data
if [ "$PullData" = 1 ]; then
    stamp="$(date +%Y%m%d_%H%M%S)"
    dest="$Repo/data_from_robot/$stamp"
    if [ "$DryRun" != 1 ]; then
        # plain mkdir for the last level: fails when the folder already exists
        mkdir -p "$Repo/data_from_robot" || die "cannot create $Repo/data_from_robot"
        mkdir "$dest" || die "cannot create $dest"
    fi
    invoke_native scp "${SshOpts[@]}" -r "${OrinHost}:~/$RemoteDir/data" "$dest"
    if [ "$DryRun" = 1 ]; then
        echo "Dry run: nothing was copied (robot data would go to $dest)."
    else
        echo "Robot data copied to $dest (participant data: do not commit it)."
    fi
    exit 0
fi

# ------------------------------------------------------------------ pack
items=()
for d in "${Dirs[@]}" "${Files[@]}"; do
    if [ -e "$Repo/$d" ]; then items+=("$d"); else warn "missing in repo, skipped: $d"; fi
done
has_src=0; has_scripts=0
for d in ${items[@]+"${items[@]}"}; do
    [ "$d" = src ] && has_src=1
    [ "$d" = scripts ] && has_scripts=1
done
if [ "$has_src" != 1 ] || [ "$has_scripts" != 1 ]; then die "src/ and scripts/ are required"; fi

# CRLF check (the Orin fixes line endings anyway, but tell the user)
name_expr=()
for e in "${TextExt[@]}"; do name_expr+=(-o -iname "*$e"); done
crlf=()
paths=()   # "$Repo/<item>"; a loop, not ${items[@]/#/...}: bash 5.2 turns "&" in the repo path into the match
for d in "${items[@]}"; do paths+=("$Repo/$d"); done
while IFS= read -r -d '' f; do
    if LC_ALL=C grep -q $'\r' "$f"; then crlf+=("${f#"$Repo"/}"); fi
done < <(cd "$Repo" && find "${paths[@]}" -type f \( "${name_expr[@]:1}" \) \
             -not -path '*__pycache__*' -print0 | LC_ALL=C sort -z)
if [ "${#crlf[@]}" -gt 0 ]; then
    list="$(printf '%s, ' "${crlf[@]}")"
    warn "CRLF line endings in: ${list%, } (converted to LF on the Orin)"
fi

command -v tar >/dev/null 2>&1 || die "tar not found"
tmp="$(mktemp -d "${TMPDIR:-/tmp}/hearing_the_pass_deploy_XXXXXXXXXX")" || die "cannot create a temp folder"
trap 'rm -rf "$tmp"' EXIT
tgz="$tmp/deploy.tgz"
tar -czf "$tgz" --exclude=__pycache__ '--exclude=*.pyc' --exclude=.pytest_cache -C "$Repo" "${items[@]}"
rc=$?
[ "$rc" -eq 0 ] || die "tar failed (exit code $rc)"
commit="$(git -C "$Repo" rev-parse --short HEAD 2>/dev/null)" || commit=""
dirty=""
if [ -n "$(git -C "$Repo" status --porcelain 2>/dev/null)" ]; then dirty=" (+ uncommitted changes)"; fi
sizeKb=$(( ($(stat -c %s "$tgz") + 512) / 1024 ))
list="$(printf '%s, ' "${items[@]}")"
echo "Packed ${list%, } -> $sizeKb KiB, git $commit$dirty"

# ------------------------------------------------------------------ remote script (LF)
# Same text as the here-string in deploy_to_orin.ps1 (no newline after the last line).
remote="$(cat <<'REMOTE_SCRIPT_EOF'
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
REMOTE_SCRIPT_EOF
)"
info="deployed $(date +%Y-%m-%dT%H:%M:%S) from $(hostname) git $commit$dirty"
# the replacement is quoted so that "&" and "\" in a value are taken literally
remote="${remote//__REMOTE_DIR__/"$RemoteDir"}"
remote="${remote//__CONTAINER_DIR__/"$ContainerDir"}"
remote="${remote//__CONTAINER__/"$Container"}"
remote="${remote//__DEPLOY_INFO__/"$info"}"
remoteSh="$tmp/deploy.sh"
printf '%s' "$remote" > "$remoteSh" || die "cannot write $remoteSh"

# ------------------------------------------------------------------ copy + unpack
# ($tmp is removed by the EXIT trap, also when a step below fails)
if [ "$DryRun" != 1 ]; then
    ip="${OrinHost##*@}"
    if ! ping -c 1 -W 4 "$ip" >/dev/null 2>&1; then
        die "$ip does not answer. Is the laptop hotspot 'moborobot' on and the Orin connected?"
    fi
fi
invoke_native ssh "${SshOpts[@]}" "$OrinHost" "mkdir -p ~/$RemoteDir"
invoke_native scp "${SshOpts[@]}" "$tgz" "${OrinHost}:~/$RemoteDir/.deploy.tgz"
invoke_native scp "${SshOpts[@]}" "$remoteSh" "${OrinHost}:~/$RemoteDir/.deploy.sh"
invoke_native ssh "${SshOpts[@]}" "$OrinHost" "bash ~/$RemoteDir/.deploy.sh"

if [ "$DryRun" = 1 ]; then echo "Dry run: nothing was copied."; fi
echo ""
echo "Next steps (docs/ROBOT_SETUP.md):"
echo "  1. roscore + motor: .\\moborobo.ps1 joystick   (NOT [2] autonomous: move_base also drives /cmd_vel)"
echo "     LiDAR:          ssh -t $OrinHost ~/mrun.sh lidar"
echo "  2. check:   ssh -t $OrinHost docker exec -it $Container bash $ContainerDir/scripts/robot_session.sh check"
echo "  3. study:   ssh -t $OrinHost docker exec -it $Container bash $ContainerDir/scripts/robot_session.sh launch"
echo "  4. session: ssh -t $OrinHost docker exec -it $Container bash $ContainerDir/scripts/robot_session.sh session <participant>"
echo "  data back:  scripts/deploy_to_orin.sh --pull-data"
