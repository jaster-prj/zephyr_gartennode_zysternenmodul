#!/usr/bin/env bash
set -euo pipefail

qemu_source="${1:?usage: install-qemu-device.sh QEMU_SOURCE_DIR}"
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
device_source="$script_dir/pressure_sensor.c"
device_target="$qemu_source/backends/gartennode_pressure_sensor.c"
model_dir="$script_dir/../cistern_model"
model_source="$model_dir/cistern_model.c"
model_header="$model_dir/cistern_model.h"
model_target="$qemu_source/backends/gartennode_cistern_model.c"
model_header_target="$qemu_source/backends/cistern_model.h"
meson_file="$qemu_source/backends/meson.build"
qom_schema="$qemu_source/qapi/qom.json"

[[ -f "$qemu_source/meson.build" && -f "$meson_file" && -f "$qom_schema" ]] || {
  echo "Not a QEMU source tree: $qemu_source" >&2
  exit 1
}

cp "$device_source" "$device_target"
cp "$model_source" "$model_target"
cp "$model_header" "$model_header_target"
old_device="$qemu_source/backends/gartennode_zysternenmodule_behavior.c"
if [[ -f "$old_device" ]]; then
  rm "$old_device"
fi
sed -i "/gartennode_zysternenmodule_behavior.c/d" "$meson_file"
if ! grep -q "gartennode_pressure_sensor.c" "$meson_file"; then
  sed -i "/^), numa])/a system_ss.add(files('gartennode_pressure_sensor.c'))" "$meson_file"
fi
if ! grep -q "gartennode_cistern_model.c" "$meson_file"; then
  sed -i "/^), numa])/a system_ss.add(files('gartennode_cistern_model.c'))" "$meson_file"
fi

python3 - "$qom_schema" <<'PY'
from pathlib import Path
import sys

path = Path(sys.argv[1])
text = path.read_text(encoding="utf-8")
qom_type = "gartennode-pressure-sensor"
struct_name = "GartenNodePressureSensorProperties"

if f"'{qom_type}'," not in text:
    marker = "    'filter-buffer',"
    if marker not in text:
        raise SystemExit(f"QEMU ObjectType enum layout not recognized: {path}")
    text = text.replace(marker, f"    '{qom_type}',\n" + marker, 1)

if f"'{qom_type}':" not in text:
    marker = "      'filter-buffer':"
    if marker not in text:
        raise SystemExit(f"QEMU QOM schema layout not recognized: {path}")
    text = text.replace(
        marker, f"      '{qom_type}': '{struct_name}',\n" + marker, 1
    )

marker = "##\n# @ObjectOptions:"
definition = f"""##
# @{struct_name}:
#
# Configuration for the standalone cistern pressure sensor model.
#
# @node-configuration: JSON pressure transfer configuration.
##
{{ 'struct': '{struct_name}',
   'data': {{
       '*node-configuration': 'str'
   }} }}

"""
if marker not in text:
    raise SystemExit(f"QEMU ObjectOptions marker not found: {path}")
begin = text.find(f"##\n# @{struct_name}:")
if begin >= 0:
    end = text.index(marker, begin)
    text = text[:begin] + definition + text[end:]
else:
    text = text.replace(marker, definition + marker, 1)
path.write_text(text, encoding="utf-8")
PY
