#!/bin/sh
# exit 0 = camera ready; exit 255 = timeout (ExecCondition treats 255 as failure, 1..254 as skip)
MOD=/sys/module/camera_qcs9100/initstate
MAIN=/sys/bus/platform/devices/soc@0:qcom,camera-main/driver
COMP=/sys/kernel/debug/device_component/soc@0:qcom,cam-req-mgr
MASTER=soc@0:qcom,cam-req-mgr
TIMEOUT_CS=${TIMEOUT_CS:-500}            # 5.00 s wall-clock deadline

now_cs() { IFS=' .' read -r _s _c _r < /proc/uptime; _c=${_c#0}; NOW=$((_s * 100 + _c)); }

is_ready() {
    [ -r "$MOD" ] || return 1
    IFS= read -r _st < "$MOD" || return 1
    [ "$_st" = live ] || return 1
    [ -e "$MAIN" ] || return 1
    if [ -r "$COMP" ]; then                       # aggregate line: "soc@0:qcom,cam-req-mgr   bound"
        _found=0
        while IFS= read -r _l; do
            case $_l in
                "$MASTER "*) case $_l in *"not bound"*) return 1 ;; *bound*) _found=1 ;; esac ;;
            esac
        done < "$COMP"
        [ "$_found" -eq 1 ] || return 1
    fi
    for _d in /sys/class/video4linux/video*; do   # find the node by name, never by number
        [ -r "$_d/name" ] || continue
        IFS= read -r _n < "$_d/name" || continue
        [ "$_n" = cam-req-mgr ] && [ -c "/dev/${_d##*/}" ] && { NODE=/dev/${_d##*/}; return 0; }
    done
    return 1
}

now_cs; END=$((NOW + TIMEOUT_CS))
while :; do
    is_ready && { echo "wait-cam-ready: camera ready ($NODE)"; exit 0; }
    now_cs; [ "$NOW" -ge "$END" ] && break
    sleep 0.01
done
echo "wait-cam-ready: camera driver not ready after ${TIMEOUT_CS} cs" >&2
exit 255
