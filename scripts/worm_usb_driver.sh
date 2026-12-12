#!/usr/bin/env bash
# Sent to the robot by worm_usb_wifi.py. No network restarts or module unloading.
set -euo pipefail
export LC_ALL=C
fail() { echo "$*" >&2; exit 1; }
rid=$1
mode=$2
[[ $rid =~ ^[1-6]$ && $(hostname -s) == "worm$rid" ]] || fail "机器人编号不匹配"
ip -4 -o addr show dev wlan0 | grep -Fq "inet 192.168.1.14$rid/" || fail "板载 wlan0 地址不匹配"
kernel=$(uname -r)
build=/lib/modules/$kernel/build
pkg=aic8800fdrvpackage
version=$(dpkg-query -W -f='${Status} ${Version}' "$pkg" 2>/dev/null || true)
echo "worm$rid  kernel=$kernel  arch=$(uname -m)  package=${version:-absent}"
loaded() { [[ -d /sys/module/aic_load_fw && -d /sys/module/aic8800_fdrv ]]; }
installed() { modinfo -k "$kernel" aic_load_fw >/dev/null 2>&1 && modinfo -k "$kernel" aic8800_fdrv >/dev/null 2>&1; }
headers() { [[ -f $build/Makefile && -d $build/arch ]]; }
if [[ -d /sys/class/net/wlan1 ]]; then
    echo "wlan1: $(cat /sys/class/net/wlan1/address) $(readlink -f /sys/class/net/wlan1/device/driver || true)"
fi
if loaded; then
    echo 'AIC8800 两个模块已加载，跳过安装。'
    installed || echo '警告：当前内核磁盘模块未找到，重启后需复查。'
    exit 0
fi
if installed; then
    echo '当前内核已安装驱动。'
    if [[ $mode == driver ]]; then
        modprobe cfg80211
        modprobe aic_load_fw
        modprobe aic8800_fdrv
        loaded || fail '模块未成功加载'
        echo '模块加载成功，未重装。'
    fi
    exit 0
fi
for f in /sys/bus/usb/devices/*/idVendor; do
    [[ -f $f ]] || continue
    case "$(cat "$f"):$(cat "${f%/*}/idProduct")" in
        368b:*|a69c:*) fail '请先拔下 AIC USB 网卡，保留板载 Wi-Fi 后重试。' ;;
    esac
done
[[ ! -d /sys/module/aic_load_fw && ! -d /sys/module/aic8800_fdrv ]] || fail '驱动部分加载，请检查后重试，不自动卸载。'
[[ -z $version || $version == *"not-installed"* || $version == *"config-files"* ]] || fail '已有驱动包但当前内核模块不完整，请核对内核和安装状态。'
[[ ! -e /AIC8800 && ! -e /lib/firmware/aic8800DC && ! -e /etc/udev/rules.d/aic.rules ]] || fail '已有 AIC 驱动文件，停止覆盖。'
deps=()
headers || deps+=("linux-headers-$kernel")
dpkg-query -W -f='${Status}' build-essential 2>/dev/null | grep -q 'install ok installed' || deps+=(build-essential)
command -v eject >/dev/null || deps+=(eject)
echo "待安装依赖: ${deps[*]:-无}"
if [[ $mode == driver-check ]]; then
    echo '未安装驱动。只读检查结束，尚未验证编译兼容性。'
    exit 0
fi
[[ $mode == driver && $EUID == 0 ]] || fail '需要通过主机安装命令运行'
work=$(mktemp -d)
trap 'rm -f "$work/driver.deb" "$work/attempt.log"; rmdir "$work"' EXIT
cp "$3" "$work/driver.deb"
echo "$4  $work/driver.deb" | sha256sum -c -
[[ $(dpkg-deb -f "$work/driver.deb" Package) == "$pkg" ]] || fail '安装包名不符'
log=$(mktemp /var/log/worm-usb-driver.XXXXXX)
echo "安装日志: $log"
exec > >(tee -a "$log") 2>&1
export DEBIAN_FRONTEND=noninteractive
# Ubuntu 18.04 dpkg lacks a built-in lock wait. Only retry lock failures.
with_lock_retry() {
    local deadline=$((SECONDS + 300)) rc
    while true; do
        if "$@" 2>&1 | tee "$work/attempt.log"; then
            return 0
        else
            rc=$?
        fi
        grep -Eq '^(dpkg: error: (dpkg (frontend|status database) is locked|unable to lock .*locked)|E: (Could not get lock |Unable to acquire the dpkg frontend lock|Unable to lock directory ))' "$work/attempt.log" || return "$rc"
        if (( SECONDS >= deadline )); then
            echo '等待软件包管理器释放锁超时，请检查系统自动更新状态。'
            return "$rc"
        fi
        echo '系统正在使用软件包管理器，5 秒后重试（最多等待 300 秒）。'
        sleep 5
    done
}
if (( ${#deps[@]} )); then
    with_lock_retry apt-get -o Acquire::Retries=1 update || echo '无法完整更新软件源，尝试已有索引'
    with_lock_retry apt-get --no-remove -y install "${deps[@]}" || fail "依赖安装失败，请检查软件源和 $kernel 对应的开发板内核头文件"
fi
headers || fail "缺少 $build/Makefile 或 arch，请安装开发板对应的内核头文件"
modprobe cfg80211
with_lock_retry dpkg -i "$work/driver.deb"
installed && loaded || fail '驱动编译或加载验证失败'
echo 'AIC8800 安装完成。请插入 USB 网卡，再执行 prepare。'
