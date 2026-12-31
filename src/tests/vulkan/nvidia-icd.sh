#!/usr/bin/env bash
# Usage: export VK_DRIVER_FILES=$(bash src/tests/vulkan/nvidia-icd.sh). Needs vulkaninfo (package vulkan-tools).
# Prints the Vulkan driver manifest of the NVIDIA driver. With only this manifest the loader cannot select
# llvmpipe, so a GPU test fails instead of passing on the CPU. Set NVIDIA_ICD for a manifest in another folder.
set -euo pipefail
icd=${NVIDIA_ICD:-}
for file in /etc/vulkan/icd.d/nvidia_icd*.json /usr/share/vulkan/icd.d/nvidia_icd*.json; do
    if [ -z "$icd" ] && [ -s "$file" ]; then icd=$file; fi
done
[ -s "$icd" ] || { echo "No NVIDIA Vulkan driver manifest. Install the GL package of the driver (libnvidia-gl)." >&2; exit 1; }
info=$(VK_DRIVER_FILES=$icd vulkaninfo)
grep -E 'deviceName|driverInfo' <<< "$info" | sort -u >&2
grep -Eq 'vendorID *= *0x10de' <<< "$info" || { echo "$icd reports no NVIDIA device" >&2; exit 1; }
for extension in VK_KHR_ray_tracing_pipeline VK_KHR_acceleration_structure; do
    grep -q "$extension" <<< "$info" || { echo "The driver does not support $extension" >&2; exit 1; }
done
echo "$icd"
