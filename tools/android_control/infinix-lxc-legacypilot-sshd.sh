#!/system/bin/sh

CLI=/data/local/Droidspaces/bin/droidspaces
BB=/data/adb/ksu/bin/busybox
NAME=infinix-lxc-legacypilot
PORT=2224
MONITOR_PID_FILE=/data/local/tmp/infinix-lxc-legacypilot-sshd-monitor.pid
SSHD_PID_FILE=/data/local/tmp/infinix-lxc-legacypilot-sshd.pid
BRIDGE_PID_FILE=/data/local/tmp/infinix-lxc-legacypilot-bridge.pid
LOG=/data/local/tmp/infinix-lxc-legacypilot-sshd.log
BRIDGE_LOG=/data/local/tmp/infinix-lxc-legacypilot-bridge.log

NS_COMMAND='
/usr/bin/mount --make-rprivate /
/usr/bin/mount -t proc proc /proc
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
/usr/bin/mkdir -p /run/sshd
exec /usr/sbin/sshd -D -e -p 2224 -o PidFile=/run/sshd-legacypilot.pid -o PermitRootLogin=prohibit-password -o SetEnv=OCL_ICD_VENDORS=/opt/mali/icd
'

BRIDGE_NS_COMMAND='
/usr/bin/mount --make-rprivate /
/usr/bin/mount -t proc proc /proc
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export PYTHONPATH=/root/legacypilot
export OCL_ICD_VENDORS=/opt/mali/icd
/usr/bin/mkdir -p /run/legacypilot-ctrl
exec /usr/bin/python3 /root/legacypilot/tools/android_control/manager_bridge.py
'

sync_container_devs() {
    cpid="$1"
    [ -d "/proc/$cpid/root/dev" ] || return 0
    for src in /dev/media* /dev/v4l-subdev*; do
        [ -e "$src" ] || continue
        dst="/proc/$cpid/root$src"
        [ -e "$dst" ] && continue
        hex_maj=$($BB stat -c %t "$src" 2>/dev/null) || continue
        hex_min=$($BB stat -c %T "$src" 2>/dev/null) || continue
        $BB mknod -m 666 "$dst" c $((0x$hex_maj)) $((0x$hex_min)) 2>/dev/null
    done
    # Remove stale USB nodes that disappeared on host (e.g., after Panda reset/reflash)
    for dst in /proc/$cpid/root/dev/bus/usb/*/*; do
        [ -e "$dst" ] || continue
        rel="${dst#/proc/$cpid/root}"
        [ -e "$rel" ] || rm -f "$dst" 2>/dev/null
    done
    for src in /dev/bus/usb/*/*; do
        [ -e "$src" ] || continue
        dst="/proc/$cpid/root$src"
        [ -e "$dst" ] && continue
        $BB mkdir -p "$(dirname "$dst")" 2>/dev/null
        hex_maj=$($BB stat -c %t "$src" 2>/dev/null) || continue
        hex_min=$($BB stat -c %T "$src" 2>/dev/null) || continue
        $BB mknod -m 666 "$dst" c $((0x$hex_maj)) $((0x$hex_min)) 2>/dev/null
    done
}

SF_PRESENTER=/data/local/Droidspaces/bin/sf_presenter
LP_HOSTD=/data/local/Droidspaces/bin/lp_hostd
LP_HOSTD_PID_FILE=/data/local/tmp/lp_hostd.pid
LP_HOSTD_LOG=/data/local/tmp/lp_hostd.log
UI_EXIT_REQ=/data/local/tmp/lp_ui_exit_req
SF_LOG=/data/local/tmp/sf_presenter.log
UI_LOG=/data/local/tmp/container_ui.log

start_native_ui() {
    cpid="$1"
    [ -n "$cpid" ] && [ "$cpid" != "NONE" ] && [ -d "/proc/$cpid/root" ] || return 1
    rm -f "$UI_EXIT_REQ" 2>/dev/null
    killall _ui container_ui sf_presenter 2>/dev/null
    $BB mkdir -p "/proc/$cpid/root/run/legacypilot-ui" 2>/dev/null
    if [ -x "$SF_PRESENTER" ] && [ -x "/proc/$cpid/root/root/legacypilot/selfdrive/ui/_ui" ]; then
        "$SF_PRESENTER" "/proc/$cpid/root/run/legacypilot-ui/display.sock" </dev/null >"$SF_LOG" 2>&1 &
        sleep 0.35
        $BB nsenter -t "$cpid" -m -n -u -i \
            /usr/bin/unshare --mount /bin/sh -c \
            '/usr/bin/mount --make-rprivate /; /usr/bin/mount -t proc proc /proc; export PATH=/usr/local/bin:/usr/bin:/bin; export PYTHONPATH=/root/legacypilot; export QT_QPA_PLATFORM=offscreen; export QT_QUICK_BACKEND=software; export LEGACYPILOT_SF_SOCK=/run/legacypilot-ui/display.sock; cd /root/legacypilot/selfdrive/ui && exec ./_ui' \
            </dev/null >"$UI_LOG" 2>&1 &
    fi
}

handle_hal_cmd() {
    cpid="$1"
    cmd_file="/proc/$cpid/root/run/legacypilot-ctrl/hal_cmd"
    ack_file="/proc/$cpid/root/run/legacypilot-ctrl/hal_ack"
    [ -f "$cmd_file" ] || return 0
    req=$(cat "$cmd_file" 2>/dev/null | tr -d '\r\n')
    rm -f "$cmd_file" 2>/dev/null
    case "$req" in
        stop*)
            stop camerahalserver 2>/dev/null
            ;;
        start*)
            start camerahalserver 2>/dev/null
            ;;
    esac
    printf '%s\n' "$req" > "$ack_file" 2>/dev/null
}

handle_ui_cmd() {
    cpid="$1"
    cmd_file="/proc/$cpid/root/run/legacypilot-ctrl/ui_cmd"
    ack_file="/proc/$cpid/root/run/legacypilot-ctrl/ui_ack"
    [ -f "$cmd_file" ] || return 0
    req=$(cat "$cmd_file" 2>/dev/null | tr -d '\r\n')
    rm -f "$cmd_file" 2>/dev/null
    case "$req" in
        start*)
            start_native_ui "$cpid"
            ;;
        stop*)
            killall _ui container_ui sf_presenter 2>/dev/null
            ;;
    esac
    printf '%s\n' "$req" > "$ack_file" 2>/dev/null
}

cleanup_host_ns_legacypilot() {
    # Stop native UI presenter/client and any host-PID-ns legacypilot processes
    # when the Droidspaces container stops (since Mali processes run in host PID ns).
    killall _ui sf_presenter container_ui 2>/dev/null
    # Send SIGINT to manager.py first for clean shutdown
    for p in $(ps -eo pid,args 2>/dev/null | $BB awk '/\/root\/legacypilot\/selfdrive\/manager\/manager\.py/ && !/awk/ {print $1}'); do
        kill -INT "$p" 2>/dev/null
    done
    sleep 1
    # Clean up any remaining legacypilot C++/Python processes (never touching other containers)
    for name in camerad _modeld clocksd logcatd proclogd locationd boardd; do
        for p in $(pidof "$name" 2>/dev/null); do
            case "$($BB readlink "/proc/$p/exe" 2>/dev/null)" in
                *legacypilot*) kill -9 "$p" 2>/dev/null ;;
            esac
        done
    done
    for p in $(ps -eo pid,args 2>/dev/null | $BB awk '(/\/root\/legacypilot\/selfdrive\// || /^ *[0-9]+ +selfdrive\./) && !/awk/ {print $1}'); do
        case "$($BB readlink "/proc/$p/cwd" 2>/dev/null) $($BB readlink "/proc/$p/exe" 2>/dev/null)" in
            *legacypilot*|*python*) kill -9 "$p" 2>/dev/null ;;
        esac
    done
    echo -1 > /proc/gpufreqv2/fix_target_opp_index 2>/dev/null
    start camerahalserver 2>/dev/null
}

stop_all_and_container() {
    cleanup_host_ns_legacypilot
    if [ -r "$SSHD_PID_FILE" ]; then
        kill "$(cat "$SSHD_PID_FILE" 2>/dev/null)" 2>/dev/null
        rm -f "$SSHD_PID_FILE"
    fi
    if [ -r "$BRIDGE_PID_FILE" ]; then
        kill "$(cat "$BRIDGE_PID_FILE" 2>/dev/null)" 2>/dev/null
        rm -f "$BRIDGE_PID_FILE"
    fi
    "$CLI" -n "$NAME" stop >/dev/null 2>&1
    rm -f "$UI_EXIT_REQ" 2>/dev/null
}

case "$1" in
    --start-ui)
        cpid=$("$CLI" -n "$NAME" pid 2>/dev/null)
        start_native_ui "$cpid"
        exit 0
        ;;
    --stop-all)
        stop_all_and_container
        exit 0
        ;;
esac

if [ -r "$MONITOR_PID_FILE" ]; then
    old_pid=$(cat "$MONITOR_PID_FILE")
    old_cmd=$(tr '\0' ' ' < "/proc/$old_pid/cmdline" 2>/dev/null)
    case "$old_cmd" in
        *infinix-lxc-legacypilot-sshd.sh*) kill "$old_pid" 2>/dev/null ;;
    esac
fi

(
    attached_container_pid=

    while true; do
        # Keep root localhost control daemon (127.0.0.1:8766) running 24/7 even when container is stopped
        if [ -x "$LP_HOSTD" ]; then
            hostd_pid=$(cat "$LP_HOSTD_PID_FILE" 2>/dev/null)
            if [ -z "$hostd_pid" ] || ! kill -0 "$hostd_pid" 2>/dev/null; then
                "$LP_HOSTD" </dev/null >"$LP_HOSTD_LOG" 2>&1 &
                echo $! > "$LP_HOSTD_PID_FILE"
            fi
        fi

        # If user tapped EXIT UI inside Qt5 Sidebar, cleanly stop legacypilot + LXC container
        if [ -f "$UI_EXIT_REQ" ]; then
            stop_all_and_container
            attached_container_pid=
            sleep 1
            continue
        fi

        container_pid=$($CLI -n "$NAME" pid 2>/dev/null)
        sshd_pid=$(cat "$SSHD_PID_FILE" 2>/dev/null)
        bridge_pid=$(cat "$BRIDGE_PID_FILE" 2>/dev/null)

        if [ -z "$container_pid" ] || [ "$container_pid" = "NONE" ] || [ ! -d "/proc/$container_pid/ns" ]; then
            if [ -n "$sshd_pid" ]; then
                kill "$sshd_pid" 2>/dev/null
                rm -f "$SSHD_PID_FILE"
            fi
            if [ -n "$bridge_pid" ]; then
                kill "$bridge_pid" 2>/dev/null
                rm -f "$BRIDGE_PID_FILE"
            fi
            if [ -n "$attached_container_pid" ]; then
                cleanup_host_ns_legacypilot
                attached_container_pid=
            fi
            sleep 2
            continue
        fi

        sync_container_devs "$container_pid"
        handle_hal_cmd "$container_pid"
        handle_ui_cmd "$container_pid"

        # If container restarted, bounce sshd and bridge into the new container namespaces
        if [ "$container_pid" != "$attached_container_pid" ]; then
            if [ -n "$sshd_pid" ]; then
                kill "$sshd_pid" 2>/dev/null
                rm -f "$SSHD_PID_FILE"
                sshd_pid=
            fi
            if [ -n "$bridge_pid" ]; then
                kill "$bridge_pid" 2>/dev/null
                rm -f "$BRIDGE_PID_FILE"
                bridge_pid=
            fi
            attached_container_pid=$container_pid
        fi

        if [ -z "$sshd_pid" ] || ! kill -0 "$sshd_pid" 2>/dev/null; then
            : > "$LOG"
            $BB nsenter -t "$container_pid" -m -n -u -i \
                /usr/bin/unshare --mount /bin/sh -c \
                "$NS_COMMAND" \
                >> "$LOG" 2>&1 &
            echo $! > "$SSHD_PID_FILE"
        fi

        if [ -f "/proc/$container_pid/root/root/legacypilot/tools/android_control/manager_bridge.py" ]; then
            if [ -z "$bridge_pid" ] || ! kill -0 "$bridge_pid" 2>/dev/null; then
                : > "$BRIDGE_LOG"
                $BB nsenter -t "$container_pid" -m -n -u -i \
                    /usr/bin/unshare --mount /bin/sh -c \
                    "$BRIDGE_NS_COMMAND" \
                    >> "$BRIDGE_LOG" 2>&1 &
                echo $! > "$BRIDGE_PID_FILE"
            fi
        fi

        sleep 1
    done
) </dev/null >/dev/null 2>&1 &
echo $! > "$MONITOR_PID_FILE"

exit 0
