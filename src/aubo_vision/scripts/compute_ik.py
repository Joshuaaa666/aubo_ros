#!/usr/bin/env python2
# coding=utf-8
"""
计算目标位置的 IK 关节角，输出给 plan_to_centroid.py 使用
用法: compute_ik.py x y z
输出: joint1 joint2 joint3 joint4 joint5 joint6
"""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '../../../src/data_generation/scripts'))

import libpyauboi5

RS_SUCC = 0

def main():
    if len(sys.argv) < 4:
        print("Usage: compute_ik.py x y z")
        sys.exit(1)

    tx, ty, tz = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])

    result = libpyauboi5.initialize()
    if result != RS_SUCC:
        sys.exit(1)

    RSHD = libpyauboi5.create_context()
    result = libpyauboi5.login(RSHD, "192.168.10.100", 8899)
    if result != RS_SUCC:
        libpyauboi5.destory_context(RSHD)
        libpyauboi5.uninitialize()
        sys.exit(1)

    waypoint = libpyauboi5.get_current_waypoint(RSHD)
    if not waypoint:
        libpyauboi5.logout(RSHD)
        libpyauboi5.destory_context(RSHD)
        libpyauboi5.uninitialize()
        sys.exit(1)

    ik_result = libpyauboi5.inverse_kin(RSHD, waypoint['joint'], [tx, ty, tz], waypoint['ori'])
    
    libpyauboi5.logout(RSHD)
    libpyauboi5.destory_context(RSHD)
    libpyauboi5.uninitialize()

    if ik_result and 'joint' in ik_result:
        joints = ik_result['joint']
        # 第一行：当前关节角；第二行：目标关节角
        print("{:.10f} {:.10f} {:.10f} {:.10f} {:.10f} {:.10f}".format(*waypoint['joint']))
        print("{:.10f} {:.10f} {:.10f} {:.10f} {:.10f} {:.10f}".format(*joints))
    else:
        sys.exit(1)

if __name__ == "__main__":
    main()
