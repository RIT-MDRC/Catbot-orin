#!/usr/bin/env bash
set -euo pipefail

service_name=catbot-orin.service
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)

usage() {
    cat <<'EOF'
Usage: ./services/dev.sh [status|logs|follow|start|stop|restart|build]

  status    Show service status (default).
  logs      Show all journal entries from this boot.
  follow    Stream journal entries from this boot (last 100 first).
  start     Start the service using the remaining attempt budget.
  stop      Stop the service without triggering a retry.
  restart   Stop, reset the attempt budget, and start again.
  build     Build the workspace (runs services/build.sh).

logs/follow accept additional journalctl options, for example --since '10 min ago'.
logs uses journalctl's pager by default; pass --no-pager to print directly.
build accepts services/build.sh options, for example --pull or --full-clean;
run ./services/dev.sh build --help for the full list.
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
    logs|follow|build) ;;
    *)
        usage >&2
        exit 2
        ;;
esac

case "$action" in
    # No sudo: build.sh must run as the workspace user and enforces that itself.
    build) exec "$script_dir/build.sh" "$@" ;;
    status) as_root systemctl --no-pager --full status "$service_name" ;;
    # No --no-pager or --lines here: journalctl pages by default on a tty
    # and shows all entries for this boot; user-supplied flags in "$@",
    # e.g. --no-pager or --lines=100, still apply.
    logs) as_root journalctl --unit="$service_name" --boot "$@" ;;
    follow) as_root journalctl --unit="$service_name" --boot --lines=100 --follow "$@" ;;
    start|stop) as_root systemctl "$action" "$service_name" ;;
    restart)
        # Stop first so a pending automatic restart cannot race the counter reset.
        as_root systemctl stop "$service_name"
        as_root systemctl reset-failed "$service_name"
        as_root systemctl start "$service_name"
        ;;
esac
