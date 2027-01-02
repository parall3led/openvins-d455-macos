#!/usr/bin/env bash
# Runs d455_vio live, with and without sudo, against a stand-in for the camera
# program, and checks that only that program is root. Needs UPSTREAM_DIR and a
# password given to sudo beforehand (check.sh --live); run it as a normal user.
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
cp "$(dirname "$vio")/d455_check" "$bin/d455_check"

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

# The IMU chain comes from the user's folder and must get through sudo into the
# estimator: noisier gyro values have to make it less sure of its orientation.
# (Not of another path: vision never corrects this short stream.)
sed -E 's/^( +gyroscope_noise_density:).*/\1 0.005/' "$work/config/rs_d455/kalibr_imu_chain.yaml" > "$work/imu.yaml"
live with_sudo sudo "$bin/d455_vio"
(cd "$work" && live imu_chain sudo "$bin/d455_vio" --imu-chain imu.yaml)
python3 - "$work/with_sudo.ovvr" "$work/imu_chain.ovvr" <<'PY'
import os, sys
sys.path.insert(0, os.environ["UPSTREAM_DIR"] + "/zstudio/src")
from zstudio.stream import VioState, read_results
base, noisy = ([r for r in read_results(open(p, "rb")) if isinstance(r, VioState)][-1].sigma_ori[0] for p in sys.argv[1:])
print(f"orientation uncertainty {base:.5f} rad, with the noisier IMU chain {noisy:.5f}")
assert noisy > base, "--imu-chain changed nothing"
PY
status=0; sudo "$bin/d455_vio" --imu-chain "$chain" --tum "$work/bad.tum" || status=$?
[[ $status -eq 2 ]] || { echo "a camera chain was accepted as an IMU chain (exit $status)" >&2; exit 1; }
[[ $(sort -u "$work/camera_uid") == 0 ]] || { echo "the camera did not run as root" >&2; exit 1; }
live plain "$bin/d455_vio"
expected=$([[ $(uname -s) == Darwin ]] && echo 0 || id -u)
[[ $(sort -u "$work/camera_uid") == "$expected" ]] || { echo "wrong user for the camera" >&2; exit 1; }

# The camera check runs the same program the same way. The stand-in is shaken
# half way, so the check must read it to the end and say so.
sudo rm -f "$work/camera_uid"
status=0; sudo "$bin/d455_check" camera --stereo > "$work/check.txt" || status=$?
cat "$work/check.txt"
[[ $status -eq 1 && $(cat "$work/camera_uid") == 0 ]] || { echo "camera check: exit $status" >&2; exit 1; }
grep -q 'd455_ir_right: 180 samples, 30.0 Hz' "$work/check.txt"
grep -q 'varies too much' "$work/check.txt"
grep -q 'IMU: 1200 samples, 200.0 Hz' "$work/check.txt"

# A camera that cannot be opened must fail, not hang or look like a run.
printf '#!/bin/sh\necho "no camera" >&2\nexit 3\n' > "$bin/d455_ovss_producer"
status=0; sudo "$bin/d455_vio" --tum "$work/none.tum" || status=$?
[[ $status -eq 3 && ! -e $work/none.tum ]] || { echo "missing camera not reported (exit $status)" >&2; exit 1; }
status=0; sudo "$bin/d455_check" camera > "$work/check.txt" || status=$?
[[ $status -eq 1 ]] && grep -q 'failed with status 3' "$work/check.txt" || { echo "camera check missed a dead camera" >&2; exit 1; }
echo "native live runs OK"
