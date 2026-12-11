# 依赖版本

三个子模块必须与下位机 `bsp-dev-mc02` 的 `User/xrobot.lock` 对齐，否则串口帧对不上。

| 路径 | 仓库 | 必须锁定的 commit |
| --- | --- | --- |
| `src/ros2_libxr/libxr` | `xrobot-org/libxr` | `5161373dbe6d9d9fb1904d90e0ebd4344a44047a` |
| `src/ros2_libxr/include/SharedTopic` | `xrobot-org/SharedTopic` | `6005712610dc754e842482f52fd2c5a335f67d99` |
| `src/ros2_libxr/include/SharedTopicClient` | `xrobot-org/SharedTopicClient` | `bff1fa12b5895803d5594a6db165a086f4a59e68` |

## 为什么必须对齐

串口帧由 libxr 的 `Topic::PackedData` 定义，两个版本的布局不同：

| | 旧（本仓库原来的 pin：libxr `006996a`） | 新（固件在用：libxr `5161373`） |
| --- | --- | --- |
| 头长度 | 17 字节 | 16 字节 |
| 时间戳 | 8 字节 | 6 字节 |
| 版本字段 | 无 | 1 字节 |
| 帧尾 | 无 | 1 字节 payload CRC8 |

字段偏移（前缀、长度、话题 CRC32）相同，所以抓包时看起来「像」是通的，
但长度和时间戳宽度不同，解出来的边界会整体错位，表现为接收端一帧都收不到或偶发错帧。
`PACK_BASE_SIZE` 在新版是 **17**（16 字节头 + 1 字节帧尾），整帧 = 17 + 载荷长度。

话题标识用「话题名的 CRC32」，且 libxr **不做末尾异或**：

```
crc32("chassis_data") = zlib.crc32("chassis_data") ^ 0xFFFFFFFF = 0x4149F404
```

头部/帧尾的 CRC8 参数：初值 `0xFF`、反射多项式 `0x8C`、无末尾异或；
头部 CRC8 覆盖前 15 字节，帧尾 CRC8 覆盖「整个头 + 载荷」。

谁想自己用别的语言组帧（比如测试脚本），不要凭表推——直接对表：
`tools/frame_roundtrip.cpp` 会把 `chassis_data` / `gimbal_quat` / `gimbal_telec_state`
在固定时间戳下打出的十六进制帧打印出来，`tools/pty_bridge_selftest.py` 启动时就拿它做逐字节比对。

## 子模块状态说明

本机网络只通 HTTPS 下载、`git fetch` 超时，所以这三个目录是
「文件内容已按上表版本填充、但没有 `.git`」的状态：

- `colcon build` 能正常编译；
- `git submodule update --init` 会失败（目录非空且不是 git 仓库）；
- `git submodule status` 显示 `-<旧 commit>`，与实际内容不一致。

有网环境请按下面步骤恢复成正常子模块，并提交新的 gitlink：

```bash
cd src/ROS2_LIBXR
git submodule deinit -f src/ros2_libxr/libxr \
    src/ros2_libxr/include/SharedTopic src/ros2_libxr/include/SharedTopicClient
rm -rf src/ros2_libxr/libxr src/ros2_libxr/include/SharedTopic \
    src/ros2_libxr/include/SharedTopicClient
git submodule update --init --recursive
git -C src/ros2_libxr/libxr checkout 5161373dbe6d9d9fb1904d90e0ebd4344a44047a
git -C src/ros2_libxr/include/SharedTopic checkout 6005712610dc754e842482f52fd2c5a335f67d99
git -C src/ros2_libxr/include/SharedTopicClient checkout bff1fa12b5895803d5594a6db165a086f4a59e68
git add src/ros2_libxr/libxr src/ros2_libxr/include/SharedTopic \
    src/ros2_libxr/include/SharedTopicClient
```

git 协议不通、只能下载时，用 zip 覆盖（codeload 可用）：

```bash
tmp=$(mktemp -d)
curl -L -o $tmp/libxr.zip https://codeload.github.com/xrobot-org/libxr/zip/5161373dbe6d9d9fb1904d90e0ebd4344a44047a
curl -L -o $tmp/st.zip    https://codeload.github.com/xrobot-org/SharedTopic/zip/6005712610dc754e842482f52fd2c5a335f67d99
curl -L -o $tmp/stc.zip   https://codeload.github.com/xrobot-org/SharedTopicClient/zip/bff1fa12b5895803d5594a6db165a086f4a59e68
unzip -q $tmp/libxr.zip -d $tmp && unzip -q $tmp/st.zip -d $tmp && unzip -q $tmp/stc.zip -d $tmp
cp -r $tmp/libxr-*/             src/ros2_libxr/libxr/
cp -r $tmp/SharedTopic-*/       src/ros2_libxr/include/SharedTopic/
cp -r $tmp/SharedTopicClient-*/ src/ros2_libxr/include/SharedTopicClient/
```
