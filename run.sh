#!/usr/bin/env bash
# Use the active Isaac Lab Python environment. Do not inherit another project's paths.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$root/manifest.json" ]]; then
    default_assets="$root"
else
    default_assets="$root/isaaclab_fr3_duo/assets"
fi
assets="${FR3_ASSETS_DIR:-$default_assets}"
python="${FR3_PYTHON:-python}"
case "${1:-help}" in
    demo|auto)
        mode="$1"
        shift
        case "${1:-}" in
            door|warehouse|kitchen) task="$1" ;;
            *) echo "Usage: bash run.sh demo {door|warehouse|kitchen} [--help]" >&2; exit 2 ;;
        esac
        shift
        if [[ "$mode" == auto ]]; then set -- "$@" --control auto; fi
        export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
        exec "$python" -B -u -m "isaaclab_fr3_duo.demos.$task" --assets "$assets" "$@"
        ;;
    check)
        shift
        exec "$python" -B "$root/scripts/check_assets.py" --assets "$assets" "$@"
        ;;
    door|warehouse|kitchen|kitchen_vr|kitchen_plate_vr_ready|robot|all)
        scene="$1"
        shift
        exec "$python" -B -u "$root/isaaclab_fr3_duo/view_stage.py" --assets "$assets" --scene "$scene" "$@"
        ;;
    *)
        echo "Usage: bash run.sh {check|robot|door|warehouse|kitchen|kitchen_vr|kitchen_plate_vr_ready|all} [options]"
        echo "Demos: bash run.sh {demo|auto} {door|warehouse|kitchen} [--help]"
        echo "Example: bash run.sh all --headless --steps 120"
        [[ "${1:-help}" == help || "${1:-}" == --help ]] || exit 2
        ;;
esac
