#!/usr/bin/env bash
# Operator-selected Main 1.0 hardware defaults for the supported mounted rig.
# --simulate, --audit, --plan-only, --main-2 and help stay unprivileged/offline.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ $# -eq 1 && "$1" == --check-environment ]]; then
  exec bash "$script_dir/main_program.sh" "$@"
fi
main1_offline=false
for argument in "$@"; do
  case "$argument" in
    --simulate|--audit|--plan-only|--main-2|--help|-h|--check-environment)
      main1_offline=true ;;
  esac
done
main1_arguments=(--arm --chassis --profile weld)
if [[ "$main1_offline" == false ]]; then
  main1_arguments+=(--execute --supported --mapping-confirmed)
  if [[ "$(id -u)" -ne 0 ]]; then
    exec sudo --preserve-env=DISPLAY,XAUTHORITY,ROS_DOMAIN_ID \
      bash "$script_dir/main_program.sh" "${main1_arguments[@]}" "$@"
  fi
fi
exec bash "$script_dir/main_program.sh" "${main1_arguments[@]}" "$@"
