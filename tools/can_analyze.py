#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""分析 CAN 抓包导出（Tab 分隔：序号 方向 时间 状态 名称 帧ID 格式 类型 DLC 数据）"""
import io, os, sys, collections

D = os.path.dirname(os.path.abspath(__file__))
CAN = os.path.join(D, '..', '..', 'Documents', 'can帧截取')

def frames(path):
    out = []
    with io.open(path, encoding='utf-8', errors='replace') as f:
        for ln in f:
            p = ln.rstrip('\n').split('\t')
            if len(p) < 10:
                continue
            fid = p[5].strip()
            if not fid.startswith('0x'):
                continue
            try:
                fid_i = int(fid, 16)
            except ValueError:
                continue
            data = p[9].strip().split(' ')
            data = [int(x, 16) for x in data if x != '']
            out.append((p[2], fid_i, data))
    return out

def main():
    for fn in os.listdir(CAN):
        if not fn.endswith('.txt'):
            continue
        path = os.path.join(CAN, fn)
        fr = frames(path)
        ids = collections.Counter(f for _, f, _ in fr)
        print('====', fn, '==== 总帧', len(fr))
        for k, v in sorted(ids.items()):
            print('  %04X  %d' % (k, v))

if __name__ == '__main__':
    main()
