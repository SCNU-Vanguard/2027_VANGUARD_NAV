#!/usr/bin/env bash
# 编译并运行帧往返自检（不接硬件、不起 ROS）。
#
# 用与固件同一份 libxr 把 ChassisTarget 打包成帧，再用 Topic::Server 解回来，
# 验证帧长、话题 CRC32 和 12 字节载荷。需要先 colcon build 过 ros2_libxr。
set -euo pipefail

TOOLS_DIR=$(cd "$(dirname "$0")" && pwd)
PKG_DIR=$(cd "$TOOLS_DIR/../src/ros2_libxr" && pwd)
WS=$(cd "$TOOLS_DIR/../../.." && pwd)

LIBXR="$PKG_DIR/libxr"
XR_LIB="$WS/build/ros2_libxr/libxr/libxr.a"
FLAGS="$WS/build/ros2_libxr/libxr/CMakeFiles/xr.dir/flags.make"
OUT="$WS/build/frame_roundtrip"

if [ ! -d "$LIBXR/src" ]; then
    echo "找不到 libxr 源码：$LIBXR（子模块未拉取，见 src/ROS2_LIBXR/DEPS.md）" >&2
    exit 1
fi
if [ ! -f "$XR_LIB" ]; then
    echo "找不到 $XR_LIB，先执行：colcon build --packages-up-to ros2_libxr" >&2
    exit 1
fi

if [ -f "$FLAGS" ]; then
    DEFS=$(sed -n 's/^CXX_DEFINES = //p' "$FLAGS")
    INCS=$(sed -n 's/^CXX_INCLUDES = //p' "$FLAGS")
else
    echo "未找到 flags.make，回退到手工包含路径" >&2
    DEFS="-DLIBXR_SYSTEM_linux -DLIBXR_DEFAULT_SCALAR=double"
    INCS=""
    for d in "$LIBXR/src" "$LIBXR/src/core" "$LIBXR/src/system" "$LIBXR/src/utils" \
             "$LIBXR/src/structure" "$LIBXR/src/middleware" "$LIBXR/src/driver" \
             "$LIBXR/system/linux" "$LIBXR/driver/linux" "$LIBXR/lib/Eigen" \
             "$LIBXR"/src/core/*/ "$LIBXR"/src/middleware/*/ "$LIBXR"/src/structure/*/ \
             "$LIBXR"/src/utils/*/; do
        INCS="$INCS -I$d"
    done
fi

echo "[selftest] 编译 $TOOLS_DIR/frame_roundtrip.cpp"
# shellcheck disable=SC2086
/usr/bin/c++ -std=gnu++20 -O1 $DEFS $INCS -I"$PKG_DIR/include" \
    "$TOOLS_DIR/frame_roundtrip.cpp" -o "$OUT" "$XR_LIB" -lpthread -ludev

echo "[selftest] 运行帧往返"
RT=0
"$OUT" || RT=$?

echo
echo "[selftest] 编译并运行下行映射单测"
/usr/bin/c++ -std=gnu++20 -O1 -I"$PKG_DIR/include" \
    "$TOOLS_DIR/tx_mapping_test.cpp" -o "$WS/build/tx_mapping_test"
MT=0
"$WS/build/tx_mapping_test" || MT=$?

exit $((RT | MT))
