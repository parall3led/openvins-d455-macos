#!/usr/bin/env bash
# Runs d455_vio live, with and without sudo, against a stand-in for the camera
# program, and checks that only that program is root. Needs passwordless sudo
# (CI) and UPSTREAM_DIR; run it as a normal user.
set -euo pipefail
vio="$(cd "$(dirname "${1:?path to d455_vio}")" && pwd)/$(basename "$1")"
here="$(cd "$(dirname "$0")" && pwd)"
((EUID != 0)) || { echo "run as a normal user" >&2; exit 2; }
work="$(mktemp -d /tmp/d455_live.XXXXXX)"
trap 'sudo rm -rf "$work"' EXIT
chain="$here/data/kalibr_imucam_d455_stereo_frd.yaml"
python3 "$here/stereo_replay_check.py" make "$work/stream.ovss"

# Same command line as d455_ovss_producer; notes who ran it.
bin="$work/bin"; mkdir "$bin"
cp "$vio" "$bin/d455_vio"
ln -s "$(dirname "$vio")/ov_msckf_replay" "$bin/ov_msckf_replay"
mkdir "$work/config"
cp -R "$(dirname "$vio")/../config/rs_d455" "$work/config/rs_d455"
cat > "$bin/d455_ovss_producer" <<EOF
#!/bin/sh
id -u >> "$work/camera_uid"
case "\$*" in
  *--write-calib\ -) exec cat "$chain" ;;
esac
exec cat "$work/stream.ovss"
EOF
chmod +x "$bin/d455_ovss_producer"

live() {  # name, command...
  local name=$1; shift
  sudo rm -f "$work/camera_uid"
  "$@" --record "$work/$name.ovss" --tum "$work/$name.tum" --results "$work/$name.ovvr"
  python3 "$here/stereo_replay_check.py" check "$work/$name.ovvr" "$chain"
  cmp "$work/stream.ovss" "$work/$name.ovss"
  for file in "$work/$name".*; do
    [[ -O $file ]] || { echo "$file is not owned by $(id -un)" >&2; exit 1; }
  done
}

live with_sudo sudo "$bin/d455_vio"
[[ $(sort -u "$work/camera_uid") == 0 ]] || { echo "the camera did not run as root" >&2; exit 1; }
live plain "$bin/d455_vio"
expected=$([[ $(uname -s) == Darwin ]] && echo 0 || id -u)
[[ $(sort -u "$work/camera_uid") == "$expected" ]] || { echo "wrong user for the camera" >&2; exit 1; }

# A camera that cannot be opened must fail, not hang or look like a run.
printf '#!/bin/sh\necho "no camera" >&2\nexit 3\n' > "$bin/d455_ovss_producer"
status=0; sudo "$bin/d455_vio" --tum "$work/none.tum" || status=$?
[[ $status -eq 3 && ! -e $work/none.tum ]] || { echo "missing camera not reported (exit $status)" >&2; exit 1; }
echo "native live runs OK"
