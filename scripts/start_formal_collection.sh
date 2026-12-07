#!/bin/bash
# Start or reconnect the USB acquisition stack on the collection Mac.
set -euo pipefail
umask 077

scripts=$(cd "$(dirname "$0")" && pwd)
collection=$(cd "$scripts/../.local/macos/formal-acquisition" && pwd)
export XR_MACOS_RUN_DIR="$collection/runtime"
services=(simulator telemetry teleop)
ports=(50062 50061 50051)
adb_target=(-d)
if [[ -n ${ANDROID_SERIAL:-} ]]; then adb_target=(-s "$ANDROID_SERIAL"); fi

fail() { echo "$*" >&2; exit 1; }
listener() { lsof -nP -t -iTCP:"$1" -sTCP:LISTEN || true; }

adb "${adb_target[@]}" get-state >/dev/null || fail "请连接 USB 头显并允许 USB 调试。"
shlock -p "$$" -f "$collection/.start.lock" || fail "另一个启动脚本正在运行。"
trap 'rm -f "$collection/.start.lock"' EXIT

log_dir=
for i in "${!services[@]}"; do
    service=${services[i]}
    port=${ports[i]}
    pid=$(listener "$port")
    if [[ -n $pid ]]; then
        stdout=$(lsof -a -p "$pid" -d 1 -Fn | sed -n 's/^n//p')
        [[ $stdout == "$collection/logs/"*"/$service.log" ]] ||
            fail "端口 $port 已由其他进程监听（PID $pid），请检查。"
    else
        if [[ -z $log_dir ]]; then log_dir=$(mktemp -d "$collection/logs/start.XXXXXX"); fi
        nohup /bin/bash "$scripts/run_macos_server.sh" "$service" \
            </dev/null >>"$log_dir/$service.log" 2>&1 &
        pid=$!
        for ((attempt=0; attempt<60; attempt++)); do
            [[ $(listener "$port") == "$pid" ]] && break
            kill -0 "$pid" 2>/dev/null || break
            sleep 1
        done
        [[ $(listener "$port") == "$pid" ]] || fail "$service 启动未就绪，请查看 $log_dir/$service.log"
    fi
    echo "$service 正在监听 ${port}（PID ${pid}）"
done

for port in "${ports[@]}"; do
    mapping=$(adb "${adb_target[@]}" reverse --list | awk -v p="tcp:$port" '$2 == p {print $3}')
    if [[ -z $mapping ]]; then
        adb "${adb_target[@]}" reverse --no-rebind "tcp:$port" "tcp:$port" >/dev/null
    elif [[ $mapping != "tcp:$port" ]]; then
        fail "头显端口 $port 已转发到 ${mapping}。"
    fi
    # A read-only HTTP/2 handshake verifies both directions without opening a trial.
    header=$(adb "${adb_target[@]}" shell \
        "{ printf 'PRI * HTTP/2.0\\r\\n\\r\\nSM\\r\\n\\r\\n\\000\\000\\000\\004\\000\\000\\000\\000\\000'; sleep 1; } | toybox timeout 3 toybox nc -w 2 127.0.0.1 $port | toybox od -An -tx1 -N9")
    [[ $header == *" 04 00 00 00 00 00"* ]] || fail "头显到 $port 的 HTTP/2 握手失败。"
    echo "头显 → $port 转发已验证"
done
echo "采集已就绪。数据目录 $collection/records"
