#!/bin/bash
# Run from repository root. Only source code is transferred.
set -euo pipefail
dir=$(mktemp -d)
trap 'rm -rf -- "$dir"' EXIT
cp deploy/health/{health.py,power.py,recover.py,status.py,upgrade_cloud.py,deploy.py,install_file.py,komatachi-health.service} \
   deploy/stereo/{sync.py,aligned.py,sync.service,aligned.service,cloud_maps.service,cloud_maps.py} \
   tools/cloud_check.py "$dir/"
cd "$dir"
shasum -a 256 *.py *.service > SHA256SUMS
COPYFILE_DISABLE=1 tar -cf - SHA256SUMS *.py *.service
