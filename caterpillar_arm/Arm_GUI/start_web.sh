#!/bin/sh
# Same key every time, so the bookmark http://krishnaranganathan.local:8080/?key=6A2T_UAp keeps working.
cd "$(dirname "$0")" && exec python3 -u arm_web.py --key 6A2T_UAp "$@"
