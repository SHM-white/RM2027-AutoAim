#!/bin/bash
# 启动 third_party/OmniScope 的上位机网页调试门户
set -e
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
exec "$ROOT/third_party/OmniScope/host/start.sh" "$@"
