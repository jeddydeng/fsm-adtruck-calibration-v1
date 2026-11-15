#!/usr/bin/env bash
set -euo pipefail

source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
workspace_dir="${CALIBRATION_ROOT}/ros_ws"
calibrator="${workspace_dir}/src/camera_usb_pkg/scripts/calibrate_intrinsics.py"
selection="${1:-}"
session_dir="${2:-}"
model="${3:-}"

if [[ ( ! "${selection}" =~ ^[0-9]$ && "${selection}" != "-" ) || -z "${session_dir}" ]]; then
  echo "Usage: $0 CAMERA_KEY[0-9|-] SESSION_DIRECTORY [pinhole|fisheye]" >&2
  exit 2
fi

case "${selection}" in
  1) camera_name="video_rear_left" ;;
  2) camera_name="video_front_left" ;;
  3) camera_name="video_front_right" ;;
  4) camera_name="video_rear_right" ;;
  5) camera_name="video_rear_mid" ;;
  6) camera_name="video_front_mid" ;;
  7) camera_name="fisheye_front" ;;
  8) camera_name="fisheye_rear" ;;
  9) camera_name="fisheye_left" ;;
  0) camera_name="fisheye_right" ;;
  -) camera_name="traffic_light_front" ;;
esac

if [[ "${selection}" =~ ^[1-6]$ && -n "${CALIBRATION_CAMERA_CONFIG:-}" ]]; then
  camera_config="${CALIBRATION_CAMERA_CONFIG}"
  [[ "$camera_config" = /* ]] || camera_config="${CALIBRATION_ROOT}/$camera_config"
  camera_name="$("${CALIBRATION_PYTHON}" -c 'import sys,yaml; c=yaml.safe_load(open(sys.argv[1])); print(next(x["camera_name"] for x in c["cameras"] if x["index"]==int(sys.argv[2])-1))' "$camera_config" "$selection")"
fi

# Use the reviewed model for this physical camera when no explicit model is supplied.
if [[ -z "${model}" && "${selection}" =~ ^[1-6]$ && -n "${CALIBRATION_CAMERA_CONFIG:-}" ]]; then
  configured_model="$("${CALIBRATION_PYTHON}" -c 'import sys,yaml; c=yaml.safe_load(open(sys.argv[1])); print(next(x.get("calibration_model","plumb_bob") for x in c["cameras"] if x["index"]==int(sys.argv[2])-1))' "$camera_config" "$selection")"
  if [[ "$configured_model" == rational_polynomial ]]; then
    CAMERA_RATIONAL_MODEL="${CAMERA_RATIONAL_MODEL:-1}"
  fi
fi
if [[ -z "${model}" ]]; then
  case "${selection}" in
    0|7|8|9) model="fisheye" ;;
    *) model="pinhole" ;;
  esac
fi
if [[ "${model}" != "pinhole" && "${model}" != "fisheye" ]]; then
  echo "Model must be pinhole or fisheye." >&2
  exit 2
fi
if [[ -d "${session_dir}/images" ]]; then
  image_dir="${session_dir}/images"
else
  image_dir="${session_dir}"
fi
if [[ ! -d "${image_dir}" ]]; then
  echo "Image directory does not exist: ${image_dir}" >&2
  exit 1
fi

result_dir="${CALIBRATION_OUTPUT_ROOT:-${CALIBRATION_ROOT}/output}/intrinsics"
# All four fisheyes use the robust equidistant pipeline at their native
# image resolution (800x600 on the black vehicle), including the left camera.
if [[ "${model}" == fisheye ]]; then
  reference_args=()
  camera_config="${CALIBRATION_ROOT}/${CALIBRATION_CAMERA_CONFIG:-config/black_vehicle/camera_devices.yaml}"
  if [[ -r "$camera_config" ]] && "${CALIBRATION_PYTHON}" -c 'import sys,yaml; c=yaml.safe_load(open(sys.argv[1])); sys.exit(0 if any(x.get("camera_name")==sys.argv[2] and x.get("fisheye_fix_k4",False) for x in c["cameras"]) else 1)' "$camera_config" "$camera_name"; then
    reference_args+=(--fix-k4)
  fi
  reference="${CALIBRATION_ROOT}/config/black_vehicle/intrinsics/${camera_name}/report.json"
  if [[ -r "$reference" ]] && "${CALIBRATION_PYTHON}" - "$reference" "$image_dir" <<'PYREF'
import json,sys,cv2
from pathlib import Path
report=json.loads(Path(sys.argv[1]).read_text())
images=sorted(p for p in Path(sys.argv[2]).iterdir() if p.suffix.lower() in ('.jpg','.png','.jpeg'))
image=cv2.imread(str(images[0])) if images else None
valid=(report.get('quality_pass') and report.get('real_capture') and
       report.get('model')=='equidistant' and image is not None and
       tuple(report.get('resolution',[]))==(image.shape[1],image.shape[0]))
sys.exit(0 if valid else 1)
PYREF
  then
    reference_args+=(--reference-report "$reference")
  fi
  exec "${CALIBRATION_PYTHON}" "${CALIBRATION_ROOT}/process/robust_fisheye_intrinsics.py" \
    --input-dir "${image_dir}" \
    --output-dir "${result_dir}/${camera_name}_$(date +%Y%m%d_%H%M%S)" \
    --camera-name "${camera_name}" --seed-attempts "${CAMERA_FISHEYE_SEED_ATTEMPTS:-36}" "${reference_args[@]}"
fi
# Nanoseconds prevent concurrent validation runs for one camera from
# overwriting each other when they start within the same second.
output="${result_dir}/${camera_name}_$(date +%Y%m%d_%H%M%S_%N).yaml"
extra_args=()
if [[ "${CAMERA_RATIONAL_MODEL:-0}" == "1" ]]; then
  if [[ "${model}" == "fisheye" ]]; then
    echo "CAMERA_RATIONAL_MODEL=1 is incompatible with fisheye mode." >&2
    exit 2
  fi
  extra_args+=(--rational-model)
fi
if [[ "${selection}" == "-" ]]; then
  if [[ "${model}" != "pinhole" ]]; then
    echo "The traffic-light camera stable profile requires the pinhole model." >&2
    exit 2
  fi
  if [[ "${CAMERA_RATIONAL_MODEL:-0}" == "1" ]]; then
    echo "CAMERA_RATIONAL_MODEL=1 is not supported by the traffic-light stable profile." >&2
    exit 2
  fi
  # At 320x240 the unconstrained five-coefficient solution varied substantially
  # across 40/60/80-view subsets. These physical constraints produced the best
  # four-fold stability without materially increasing held-out error.
  extra_args+=(
    --fix-principal-point
    --fix-aspect-ratio
    --zero-tangent-distortion
    --fix-k3
  )
fi
if [[ "${CAMERA_FISHEYE_DISABLE_CONDITION_CHECK:-0}" == "1" ]]; then
  if [[ "${model}" != "fisheye" ]]; then
    echo "CAMERA_FISHEYE_DISABLE_CONDITION_CHECK=1 requires fisheye mode." >&2
    exit 2
  fi
  extra_args+=(--disable-fisheye-condition-check)
fi

"${CALIBRATION_PYTHON}" "${calibrator}" \
  --input-dir "${image_dir}" \
  --output "${output}" \
  --camera-name "${camera_name}" \
  --target charuco \
  --squares-x 12 \
  --squares-y 8 \
  --square-length-m 0.070 \
  --marker-length-m 0.050 \
  --dictionary DICT_5X5_100 \
  --minimum-corners 20 \
  --minimum-views 20 \
  --maximum-views "${CAMERA_CALIBRATION_MAX_VIEWS:-100}" \
  --max-view-error-px 0.8 \
  --model "${model}" \
  ${extra_args[@]+"${extra_args[@]}"}

echo "Calibration result (not yet installed as the live CameraInfo): ${output}"
echo "Review the JSON quality report and undistorted images before replacing camera_info YAML."
