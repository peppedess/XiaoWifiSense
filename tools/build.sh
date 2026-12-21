#!/usr/bin/env bash
set -euo pipefail
idf.py build
cd build
esptool.py --chip esp32s3 merge_bin -o wifisense-merged.bin @flash_args
