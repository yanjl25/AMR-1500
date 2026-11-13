#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""接收驱动板通过 UDP 发来的调试日志。

用法::

    python firmware/tools/udp_log_listen.py
    python firmware/tools/udp_log_listen.py -o log.txt

板子侧配置见 ``firmware/app/net.c`` 顶部的 ``AMR_NET_*`` 宏：

===========  ==========================================
板子 IP      ``192.168.58.100/24``（固定，非 DHCP）
日志发往     ``192.168.58.101:9999``（**单播**）
===========  ==========================================

⚠️ **日志是「单播到固定 IP」的，不是广播**（2026-09-30 由广播改为单播 ——
这条百兆链上跑着 micro-ROS 控制指令，广播是给全网的噪音）。

⇒ **跑本脚本的这台电脑，网卡 IP 必须正好是 ``192.168.58.101``。**
   只把网卡"配到 192.168.58.x"**收不到任何东西，而且不会有任何报错** ——
   看起来就像板子没在发。这是最容易踩的一脚。

地址要动的时候是三处（网段在 net.c 里只写一个数）：
  · 板子本机 IP     ``firmware/app/net.c`` 的 ``AMR_NET_SUBNET_C``
  · 日志目的 IP    同文件的 ``AMR_NET_LOG_DST_D``（当前 = 101）
  · 本机网卡 IP    跟着改到同一个地址

一行一个 UDP 报文，直接打印；``-o`` 可同时落盘，便于事后 grep。
"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))


import argparse
import socket
import sys
import time


def main():
    ap = argparse.ArgumentParser(description="接收驱动板的 UDP 调试日志")
    ap.add_argument("-p", "--port", type=int, default=9999,
                    help="监听端口（需与 net.c 的 AMR_NET_LOG_PORT 一致）")
    ap.add_argument("-b", "--bind", default="0.0.0.0",
                    help="绑定地址，默认全部网卡")
    ap.add_argument("-o", "--out", default=None,
                    help="同时写入该文件（UTF-8）")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # ⚠️ 故意**不设 SO_REUSEADDR**：
    #    设了它，端口被别的程序占用时也能"绑定成功"，于是报文被那个程序
    #    收走，本脚本静静地什么都收不到 —— 一个本该立刻报错的冲突变成了
    #    一次错误的排查方向。不设它，冲突会直接抛出来。
    #
    # ⚠️ 同一个 UDP 端口在 Windows 上**只能有一个监听者**。
    #    开着网络调试助手(NetAssist) 等工具时，先关掉再跑本脚本。
    try:
        sock.bind((args.bind, args.port))
    except OSError as exc:
        print("bind %s:%d failed: %s" % (args.bind, args.port, exc),
              file=sys.stderr)
        print("=> 端口已被别的程序占用（例如 NetAssist）。"
              "先关掉它，或用 -p 换一个端口。", file=sys.stderr)
        return 1

    out = open(args.out, "w", encoding="utf-8") if args.out else None

    print("# 监听 udp/%d ...（Ctrl-C 停止）" % args.port)
    if out:
        print("# 同时写入 %s" % args.out)

    try:
        while True:
            data, addr = sock.recvfrom(65535)
            text = data.decode("utf-8", errors="replace").rstrip("\r\n")

            # 板子给的行本身带自己的毫秒时间戳，这里再加一个"收到时刻"，
            # 两者之差就是网络+缓冲引入的延迟，排查卡顿时有用。
            stamp = time.strftime("%H:%M:%S")
            line = "[%s] %s" % (stamp, text)

            print(line, flush=True)
            if out:
                out.write(line + "\n")
                out.flush()
    except KeyboardInterrupt:
        print("\n# 已停止")
    finally:
        if out:
            out.close()
        sock.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
