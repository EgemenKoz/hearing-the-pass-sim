#!/bin/bash
# Watch the SYNTHETIC Gazebo rehearsal: opens the Gazebo GUI on this desktop (X11), runs a few
# walks of the SIM-ONLY demo configuration (robot 1.2 m/s, walker 0.5 m/s, chime at 2.5 m gap),
# then leaves the window open until you close it or press Ctrl+C.  Run on the HOST:
#
#   docker/gui.sh                 # 4 walks
#   docker/gui.sh 2               # 2 walks
#   docker/gui.sh 4 --record      # also record the Gazebo window -> results/SYNTHETIC_show/*.mp4 + PNG frames
#
# Options:
#   N                     number of walks (default 4; continues the P905 session where it stopped)
#   --record [FILE.mp4]   record the Gazebo window (host ffmpeg x11grab) while the walks run
#                         (default results/SYNTHETIC_show/SYNTHETIC_gazebo_<time>.mp4), plus 3-4
#                         PNG frames (approach / message+shift / alongside / after the pass).
#                         The window is grabbed by its X id (ffmpeg >= 5: -window_id), so other windows
#                         never end up in the video; keep it un-minimised while recording.
#   --gl MODE             auto (default: hardware Mesa via /dev/dri, else software) | dri | software |
#                         nvidia (PRIME offload through the NVIDIA container runtime; untested path)
#   --fresh               start the P905 session from walk 1 (the old folder is moved to logs/)
#   --close-after         shut down right after the walks instead of leaving the GUI open
#   --size WxH            Gazebo window size (default 1280x720)
#
# One container (name moborobo_gui_<pid>, removed on exit) holds gzserver, the ROS nodes and
# gzclient; X11 access is given with a private xauth cookie file (no `xhost +`).
# Everything written is SYNTHETIC (simulated person): data/SYNTHETIC_P905, logs/p905_gui_*.
set -u
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="${SIM_IMAGE:-moborobo-hri:noetic}"
MNT=/ws/moborobo_hri
PART=905
CAM_POSE="${GUI_CAM_POSE:--7.0 0 5.5 0 0.62 0}"     # x y z roll pitch yaw: behind + above, looking down the corridor

WALKS=4; RECORD=0; REC_FILE=""; GL=auto; FRESH=0; CLOSE_AFTER=0; SIZE=1280x720
while [ $# -gt 0 ]; do
    case "$1" in
        --record) RECORD=1
                  if [ $# -gt 1 ] && [ "${2#-}" = "$2" ] && ! [[ "$2" =~ ^[0-9]+$ ]]; then REC_FILE="$2"; shift; fi ;;
        --gl) GL="$2"; shift ;;
        --fresh) FRESH=1 ;;
        --close-after) CLOSE_AFTER=1 ;;
        --size) SIZE="$2"; shift ;;
        -h|--help) sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) if [[ "$1" =~ ^[0-9]+$ ]]; then WALKS="$1"; else echo "gui.sh: unknown argument $1" >&2; exit 2; fi ;;
    esac
    shift
done
case "$GL" in auto|dri|software|nvidia) ;; *) echo "gui.sh: --gl auto|dri|software|nvidia" >&2; exit 2 ;; esac
WIN_W="${SIZE%x*}"; WIN_H="${SIZE#*x}"

say() { echo "[gui] $*"; }
die() { echo "[gui] HATA: $*" >&2; exit 1; }

[ -n "${DISPLAY:-}" ] || die "DISPLAY yok: bu betik masaüstü oturumundaki bir terminalden çalıştırılmalı (X11)."
command -v docker >/dev/null || die "docker bulunamadı."
command -v xwininfo >/dev/null || die "xwininfo bulunamadı (paket x11-utils)."
docker image inspect "$IMAGE" >/dev/null 2>&1 || die "Docker imajı $IMAGE yok (docker/Dockerfile)."
if [ "$RECORD" = 1 ]; then command -v ffmpeg >/dev/null || die "--record için ffmpeg gerekli."; fi

TS="$(date +%Y%m%d_%H%M%S)"
NAME="moborobo_gui_$$"
RUN="logs/p${PART}_gui_${TS}"                    # relative to the repo (same path in the container)
mkdir -p "$REPO/$RUN" "$REPO/results/SYNTHETIC_show"
SDIR="$REPO/data/SYNTHETIC_P${PART}"
[ -n "$REC_FILE" ] || REC_FILE="$REPO/results/SYNTHETIC_show/SYNTHETIC_gazebo_${TS}.mp4"
case "$REC_FILE" in /*) ;; *) REC_FILE="$PWD/$REC_FILE" ;; esac
RAW="$REPO/$RUN/capture_raw.mkv"

REC_HOW=""; XA=""; XHOST_ADDED=0; FFPID=""; MARKPID=""; REC_START=""; REC_DONE=0; CLEANED=0; RTF=""

# docker exec does not go through the image entrypoint, so the ROS environment is sourced here
# ---------------------------------------------------------------- X11 access
setup_x11() {
    XA="$(mktemp /tmp/.moborobo_gui_xauth.XXXXXX)"
    # copy this display's cookie with the "any host" family (ffff) so it matches inside the container
    if command -v xauth >/dev/null && xauth nlist "$DISPLAY" 2>/dev/null | sed -e 's/^..../ffff/' | xauth -f "$XA" nmerge - 2>/dev/null \
            && [ -s "$XA" ]; then
        chmod 600 "$XA"
        say "X11 erişimi: geçici xauth çerezi ($XA)"
    else
        # no cookie available: allow only this local user, revoke on exit
        if ! xhost 2>/dev/null | grep -q "SI:localuser:$(id -un)"; then
            xhost "+SI:localuser:$(id -un)" >/dev/null || die "X11 erişimi verilemedi (xauth ve xhost başarısız)."
            XHOST_ADDED=1
        fi
        say "X11 erişimi: xhost +SI:localuser:$(id -un) (çıkışta geri alınır)"
    fi
}

dx()  { docker exec    -e HOME=/tmp/simhome -e ROS_HOME=/tmp/simhome/.ros "$NAME" bash -c 'source /opt/ros/noetic/setup.bash && source "$0/setup.bash" && exec "$@"' "$MNT" "$@"; }
dxd() { docker exec -d -e HOME=/tmp/simhome -e ROS_HOME=/tmp/simhome/.ros "$NAME" bash -c 'source /opt/ros/noetic/setup.bash && source "$0/setup.bash" && exec "$@"' "$MNT" "$@"; }

start_container() {      # $1 = 1: with the NVIDIA runtime
    local args=(-d --rm --init --name "$NAME" --user "$(id -u):$(id -g)" -v "$REPO:$MNT" -w "$MNT"
                -e HOME=/tmp/simhome -e ROS_HOME=/tmp/simhome/.ros
                -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix)
    [ -s "$XA" ] && args+=(-e XAUTHORITY=/tmp/.docker.xauth -v "$XA:/tmp/.docker.xauth:ro")
    if [ -d /dev/dri ] && [ "$GL" != software ]; then      # hardware Mesa (Intel/AMD) needs the DRM nodes
        args+=(--device /dev/dri)
        for g in $(stat -c %g /dev/dri/card* /dev/dri/renderD* 2>/dev/null | sort -u); do args+=(--group-add "$g"); done
    fi
    [ "${1:-0}" = 1 ] && args+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
    # shellcheck disable=SC2206
    [ -n "${SIM_DOCKER_ARGS:-}" ] && args+=($SIM_DOCKER_ARGS)
    docker run "${args[@]}" "$IMAGE" sleep infinity >/dev/null
}

# ---------------------------------------------------------------- Gazebo window on the host display
gazebo_windows() {       # ids of gzclient's own main window(s) (title "Gazebo", class gazebo; not the
                         # window manager's frame, which is larger than what is drawn), largest first
    xwininfo -root -tree 2>/dev/null | awk '
        /"Gazebo": \("gazebo"/ {
            for (i = 1; i <= NF; i++) if ($i ~ /^[0-9]+x[0-9]+[+-][0-9]+[+-][0-9]+$/) {
                split($i, a, /[x+-]/); if (a[1] >= 200 && a[2] >= 150) print a[1] * a[2], $1; break }
        }' | sort -rn | awk '{print $2}'
}
WIN_BEFORE=""
new_gazebo_window() {
    local id
    for id in $(gazebo_windows); do
        echo "$WIN_BEFORE" | grep -qx "$id" || { echo "$id"; return 0; }
    done
    return 1
}
window_region() {        # -> "X Y W H" of the visible part of window $1, even size; fails if tiny
    local info x y w h sw sh x1 y1
    info="$(xwininfo -id "$1" 2>/dev/null)" || return 1
    x=$(echo "$info" | awk '/Absolute upper-left X/ {print $NF}')
    y=$(echo "$info" | awk '/Absolute upper-left Y/ {print $NF}')
    w=$(echo "$info" | awk '/^ *Width:/ {print $NF}')
    h=$(echo "$info" | awk '/^ *Height:/ {print $NF}')
    read -r sw sh < <(xwininfo -root | awk '/^ *Width:/ {w=$NF} /^ *Height:/ {h=$NF} END {print w, h}')
    [ -n "$x" ] && [ -n "$w" ] && [ -n "$sw" ] || return 1
    x1=$(( x + w )); y1=$(( y + h ))
    [ "$x" -lt 0 ] && x=0; [ "$y" -lt 0 ] && y=0            # clip to the screen (window partly off-screen)
    [ "$x1" -gt "$sw" ] && x1=$sw; [ "$y1" -gt "$sh" ] && y1=$sh
    w=$(( (x1 - x) / 2 * 2 )); h=$(( (y1 - y) / 2 * 2 ))    # H.264 yuv420p needs even dimensions
    [ "$w" -ge 320 ] && [ "$h" -ge 240 ] || return 1
    echo "$x $y $w $h"
}

place_window() {         # move window $1 fully on-screen (no wmctrl/xdotool needed: plain Xlib request,
                         # which the window manager may or may not honour)
    python3 - "$1" "${2:-60}" "${3:-60}" <<'PY' 2>/dev/null || true
import ctypes, ctypes.util, sys
x = ctypes.CDLL(ctypes.util.find_library("X11"))
x.XOpenDisplay.restype = ctypes.c_void_p
d = x.XOpenDisplay(None)
if d:
    x.XMoveWindow(ctypes.c_void_p(d), ctypes.c_ulong(int(sys.argv[1], 16)), int(sys.argv[2]), int(sys.argv[3]))
    x.XSync(ctypes.c_void_p(d), 0)
    x.XCloseDisplay(ctypes.c_void_p(d))
PY
}

start_gzclient() {       # $1 = mode; returns 0 when a Gazebo window exists and gzclient stays alive
    local mode="$1" i
    say "Gazebo penceresi açılıyor (GL: $mode) ..."
    dxd docker/gui_inner.sh gzclient "$mode" "$RUN/gzclient_$mode.log"
    for i in $(seq 1 90); do
        sleep 1
        if ! docker exec "$NAME" pgrep -x gzclient >/dev/null 2>&1; then
            [ "$i" -gt 3 ] && { say "gzclient ($mode) kapandı; günlük: $RUN/gzclient_$mode.log"; return 1; }
            continue
        fi
        if WIN="$(new_gazebo_window)"; then
            place_window "$WIN"
            sleep 4                                           # let the first frames render; still alive?
            docker exec "$NAME" pgrep -x gzclient >/dev/null 2>&1 || { say "gzclient ($mode) pencereyi açıp kapandı"; return 1; }
            WIN="$(new_gazebo_window)" || return 1
            return 0
        fi
    done
    say "gzclient ($mode) 90 s içinde pencere açmadı"
    docker exec "$NAME" pkill -KILL -x gzclient >/dev/null 2>&1
    return 1
}

# ---------------------------------------------------------------- recording (host ffmpeg)
start_record() {
    local reg x y w h disp grab
    place_window "$WIN"; sleep 1.5
    reg="$(window_region "$WIN")" || { say "UYARI: Gazebo penceresi ekranda bulunamadı/çok küçük; kayıt yapılmıyor."; RECORD=0; return; }
    read -r x y w h <<<"$reg"
    disp="$DISPLAY"; case "$disp" in *.*) ;; *) disp="$disp.0" ;; esac
    if ffmpeg -hide_banner -h demuxer=x11grab 2>/dev/null | grep -q -- "-window_id"; then
        # grab the window itself by id: follows it when it is moved, never shows other windows
        grab=(-window_id "$WIN" -i "$disp")
        REC_HOW="pencere kimliği $WIN ile"
    else
        # older ffmpeg: grab the screen region the window covers now (clipped to the screen)
        grab=(-video_size "${w}x${h}" -i "${disp}+${x},${y}")
        REC_HOW="ekran bölgesi +${x},${y} (pencereyi taşımayın / üstünü kapatmayın)"
    fi
    : > "$REPO/$RUN/marks.txt"
    python3 "$REPO/docker/gui_marks.py" watch "$SDIR/SYNTHETIC_events.csv" "$REPO/$RUN/marks.txt" &
    MARKPID=$!
    ffmpeg -hide_banner -loglevel warning -y -f x11grab -draw_mouse 0 -framerate 25 \
           "${grab[@]}" -vf "crop=trunc(iw/2)*2:trunc(ih/2)*2" \
           -c:v libx264 -preset ultrafast -crf 16 -pix_fmt yuv420p "$RAW" \
           </dev/null >"$REPO/$RUN/ffmpeg_capture.log" 2>&1 &
    FFPID=$!
    REC_START="$(date +%s.%N)"
    sleep 1
    kill -0 "$FFPID" 2>/dev/null || { say "UYARI: ffmpeg başlamadı (bkz. $RUN/ffmpeg_capture.log); kayıt yok."; RECORD=0; FFPID=""; return; }
    say "KAYIT: Gazebo penceresi ${w}x${h}, 25 fps, $REC_HOW"
}

finish_record() {        # stop ffmpeg cleanly, then caption (+ speed-up when the sim ran slowly) -> MP4 + PNG frames
    [ "$RECORD" = 1 ] && [ "$REC_DONE" = 0 ] && [ -n "$FFPID" ] || return 0
    REC_DONE=1
    [ -n "$MARKPID" ] && kill "$MARKPID" 2>/dev/null
    kill -INT "$FFPID" 2>/dev/null                           # SIGINT = ffmpeg's clean stop (trailer is written)
    for _ in $(seq 1 40); do kill -0 "$FFPID" 2>/dev/null || break; sleep 0.25; done
    kill -TERM "$FFPID" 2>/dev/null; wait "$FFPID" 2>/dev/null
    [ -s "$RAW" ] || { say "UYARI: ham kayıt boş ($RAW)"; return 0; }

    local scale=1 note="" font vf txt dur stem lab t
    # sim clearly slower than real time: speed the video up so that it plays at sim time
    if [ -n "$RTF" ] && python3 -c "import sys; sys.exit(0 if 0.05 < float('$RTF') < 0.85 else 1)" 2>/dev/null; then
        scale="$RTF"
        note="  |  sped up x$(python3 -c "print('%.2f' % (1/float('$RTF')))") (sim ran at RTF $RTF)"
    fi
    txt="$REPO/$RUN/caption.txt"
    printf '%s' "SYNTHETIC - simulated demo, not study data${note}" > "$txt"
    font="$(fc-match -f '%{file}' 'DejaVu Sans:bold' 2>/dev/null)"
    vf="setpts=${scale}*PTS"
    if [ -n "$font" ] && [ -f "$font" ] && ffmpeg -hide_banner -filters 2>/dev/null | grep -q drawtext; then
        vf="$vf,drawtext=fontfile=${font}:textfile=${txt}:x=14:y=h-th-14:fontsize=20:fontcolor=white:box=1:boxcolor=black@0.65:boxborderw=8"
    else
        say "UYARI: drawtext/font yok, SYNTHETIC yazısı videoya basılamadı."
    fi
    mkdir -p "$(dirname "$REC_FILE")"
    if ! ffmpeg -hide_banner -loglevel warning -y -i "$RAW" -vf "$vf,format=yuv420p" -r 25 \
                -c:v libx264 -preset medium -crf 21 -movflags +faststart -an "$REC_FILE" \
                </dev/null >"$REPO/$RUN/ffmpeg_encode.log" 2>&1; then
        say "UYARI: MP4 kodlanamadı (bkz. $RUN/ffmpeg_encode.log); ham kayıt: $RAW"; return 0
    fi
    dur="$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$REC_FILE" 2>/dev/null)"
    say "VIDEO: $REC_FILE  (${dur:-?} s, H.264 yuv420p${note})"
    stem="${REC_FILE%.mp4}"
    python3 "$REPO/docker/gui_marks.py" times "$REPO/$RUN/marks.txt" "$SDIR" "$REC_START" "$scale" "${dur:-0}" \
        > "$REPO/$RUN/frame_times.txt" 2>/dev/null
    local i=0
    while read -r lab t; do
        case "$lab" in \#*|"") continue ;; esac
        i=$(( i + 1 ))
        ffmpeg -hide_banner -loglevel error -y -ss "$t" -i "$REC_FILE" -frames:v 1 "${stem}_${i}_${lab}.png" </dev/null \
            && say "KARE:  ${stem}_${i}_${lab}.png  (t = ${t} s)"
    done < "$REPO/$RUN/frame_times.txt"
    rm -f "$RAW"
}

# ---------------------------------------------------------------- shutdown
cleanup() {
    [ "$CLEANED" = 0 ] || return 0
    CLEANED=1
    trap '' INT TERM
    echo
    say "Kapatılıyor ..."
    read_rtf
    finish_record
    [ -n "$MARKPID" ] && kill "$MARKPID" 2>/dev/null
    if docker inspect "$NAME" >/dev/null 2>&1; then
        timeout 40 docker exec "$NAME" bash "$MNT/docker/gui_inner.sh" stop >/dev/null 2>&1
        docker stop -t 5 "$NAME" >/dev/null 2>&1
        docker rm -f "$NAME" >/dev/null 2>&1
    fi
    [ -n "$XA" ] && rm -f "$XA"
    [ "$XHOST_ADDED" = 1 ] && xhost "-SI:localuser:$(id -un)" >/dev/null 2>&1
    if docker ps -a --format '{{.Names}}' | grep -qx "$NAME"; then
        say "UYARI: konteyner hâlâ duruyor: docker rm -f $NAME"
    else
        say "Temiz kapandı (konteyner kalmadı). Günlükler: $RUN/"
    fi
}
read_rtf() {             # mean real-time factor from the probe (it prints the mean on SIGINT)
    [ -z "$RTF" ] || return 0
    docker exec "$NAME" pkill -INT -f rtf_probe.py >/dev/null 2>&1 || return 0
    sleep 1
    RTF="$(awk '/^mean RTF/ {print $3}' "$REPO/$RUN/rtf.txt" 2>/dev/null | tail -n 1)"
    [ -n "$RTF" ] && say "Gerçek zaman oranı (GUI açıkken, yürüyüşler boyunca): $RTF  ($(tail -n 1 "$REPO/$RUN/rtf.txt"))"
}
trap 'exit 130' INT TERM
trap cleanup EXIT

# ================================================================ main
setup_x11
WIN_BEFORE="$(gazebo_windows)"
if [ "$GL" = nvidia ]; then
    start_container 1 || die "konteyner NVIDIA çalışma zamanı ile başlatılamadı (--gl auto deneyin)."
else
    start_container 0 || die "konteyner başlatılamadı."
fi
say "konteyner: $NAME"

if [ "$FRESH" = 1 ] && [ -d "$SDIR" ]; then
    mv "$SDIR" "$REPO/$RUN/old_SYNTHETIC_P${PART}"
    say "--fresh: eski oturum $RUN/old_SYNTHETIC_P${PART} altına taşındı"
fi
RESUME=()
if [ -s "$SDIR/SYNTHETIC_events.csv" ] || ls "$SDIR"/SYNTHETIC_trial_*.csv >/dev/null 2>&1; then
    RESUME=(--resume)
    say "data/SYNTHETIC_P${PART} içinde kayıt var: kaldığı yürüyüşten devam (baştan başlamak için --fresh)"
fi

say "Dünya + program hazırlanıyor (SIM-ONLY demo ayarları) ..."
dx docker/gui_inner.sh prepare "$PART" "$CAM_POSE" "$WIN_W" "$WIN_H" >"$REPO/$RUN/prepare.log" 2>&1 \
    || { tail -n 20 "$REPO/$RUN/prepare.log" >&2; die "hazırlık başarısız (bkz. $RUN/prepare.log)"; }
dxd docker/gui_inner.sh launch "$PART" "$RUN/roslaunch.log"
say "Gazebo (gzserver) başlatılıyor, hazır olması bekleniyor ..."
sleep 2
dx docker/gui_inner.sh ready 180 || { tail -n 30 "$REPO/$RUN/roslaunch.log" >&2; die "simülasyon hazır olmadı (bkz. $RUN/roslaunch.log)"; }

case "$GL" in auto) MODES="dri software" ;; *) MODES="$GL" ;; esac
[ -d /dev/dri ] || MODES="${MODES/dri /}"
WIN=""; MODE_USED=""
for m in $MODES; do
    if start_gzclient "$m"; then MODE_USED="$m"; break; fi
    docker exec "$NAME" pkill -KILL -x gzclient >/dev/null 2>&1; sleep 1
done
[ -n "$MODE_USED" ] || die "Gazebo penceresi açılamadı. Günlükler: $RUN/gzclient_*.log"
RENDERER="$(dx docker/gui_inner.sh renderer 2>/dev/null)"
case "$RENDERER" in *llvmpipe*|*softpipe*|*swrast*) RKIND="YAZILIM (CPU, llvmpipe)" ;; "") RKIND="bilinmiyor" ;; *) RKIND="DONANIM (GPU)" ;; esac
say "Pencere açık (id $WIN). Görüntüleme: $RKIND - ${RENDERER:-?}"
echo "mode=$MODE_USED renderer=${RENDERER:-unknown}" > "$REPO/$RUN/renderer.txt"

cat <<EOF

  ┌─ NE GÖRÜYORSUNUZ? (SYNTHETIC - simülasyon provası, çalışma verisi DEĞİL) ─────────────
  │ Koridor (1.75 m) yukarıdan-arkadan görünüyor. Silindir = simüle yürüyen kişi (0.5 m/s),
  │ arkasındaki araç = Moborobo (1.2 m/s, yalnızca simülasyona özel hız).
  │ Her yürüyüşte: kişi başlangıç çizgisinden yürür -> robot arkadan yaklaşır -> aradaki
  │ mesafe 2.5 m olunca zil + sesli mesaj (yalnızca olay olarak kaydedilir, ses çalmaz) ve
  │ robot yana kayıp kişiyi sollar (L = kişinin solundan, R = sağından) -> x = 6.8 m'de durur.
  │ "catch" yürüyüşlerinde robot bilerek hareket etmez. Toplam $WALKS yürüyüş çalışacak.
  │ DURDURMAK: bu terminalde Ctrl+C (ya da yürüyüşler bitince Gazebo penceresini kapatın).
  └──────────────────────────────────────────────────────────────────────────────────────

EOF

dxd bash -c "python3 docker/rtf_probe.py --period 5 > '$RUN/rtf.txt' 2>&1"
[ "$RECORD" = 1 ] && start_record
# in the background + wait, so that a signal to this script is handled at once
dx python3 docker/run_walks.py "$WALKS" "$PART" --sim --human kinematic "${RESUME[@]}" &
wait $!
WALK_RC=$?
[ "$RECORD" = 1 ] && sleep 1.5                               # a short tail after the last walk
read_rtf
finish_record
say "Yürüyüşler bitti (run_walks çıkış kodu $WALK_RC). Kayıtlar: data/SYNTHETIC_P${PART}/"

if [ "$CLOSE_AFTER" = 1 ]; then exit "$WALK_RC"; fi
say "Gazebo penceresi açık kalıyor. Bitirmek için pencereyi kapatın ya da burada Ctrl+C."
while docker exec "$NAME" pgrep -x gzclient >/dev/null 2>&1; do sleep 1; done
say "Gazebo penceresi kapatıldı."
exit "$WALK_RC"
