#!/usr/bin/env bash
set -euo pipefail

service_name=catbot-orin.service

usage() {
    cat <<'EOF'
Usage: ./services/dev.sh [status|logs|follow|start|stop|restart]

  status    Show service status (default).
  logs      Show the last 100 journal entries from this boot.
  follow    Stream journal entries from this boot.
  start     Start the service using the remaining attempt budget.
  stop      Stop the service without triggering a retry.
  restart   Stop, reset the attempt budget, and start again.

logs/follow accept additional journalctl options, for example --since '10 min ago'.
EOF
}

as_root() {
    if (( EUID == 0 )); then
        "$@"
    else
        sudo -- "$@"
    fi
}

action=${1:-status}
if (( $# )); then
    shift
fi
case "$action" in
    -h|--help|help)
        usage
        exit 0
        ;;
    status|start|stop|restart)
        if (( $# )); then
            printf 'Unexpected arguments for %s\n' "$action" >&2
            exit 2
        fi
        ;;
    logs|follow) ;;
    *)
        usage >&2
        exit 2
        ;;
esac

case "$action" in
    status) as_root systemctl --no-pager --full status "$service_name" ;;
    logs) as_root journalctl --unit="$service_name" --boot --lines=100 --no-pager "$@" ;;
    follow) as_root journalctl --unit="$service_name" --boot --lines=100 --follow "$@" ;;
    start|stop) as_root systemctl "$action" "$service_name" ;;
    restart)
        # Stop first so a pending automatic restart cannot race the counter reset.
        as_root systemctl stop "$service_name"
        as_root systemctl reset-failed "$service_name"
        as_root systemctl start "$service_name"
        ;;
esac
