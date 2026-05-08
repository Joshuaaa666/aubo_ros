#!/usr/bin/env python2
# coding=utf-8
"""按关节角移动机械臂（Python 2，配合 plan_to_centroid.py 使用）"""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
import libpyauboi5

RS_SUCC = 0

def main():
    if len(sys.argv) < 7:
        sys.exit(1)
    joints = tuple(float(v) for v in sys.argv[1:7])

    libpyauboi5.initialize()
    RSHD = libpyauboi5.create_context()
    if libpyauboi5.login(RSHD, "192.168.10.100", 8899) != RS_SUCC:
        sys.exit(1)

    waypoint = libpyauboi5.get_current_waypoint(RSHD)
    if not waypoint:
        sys.exit(1)

    tool_dynamics = {"position": (0, 0, 0), "payload": 1.0, "inertia": (0, 0, 0, 0, 0, 0)}
    libpyauboi5.robot_startup(RSHD, 6, tool_dynamics)
    libpyauboi5.init_global_move_profile(RSHD)

    result = libpyauboi5.move_joint(RSHD, joints)

    libpyauboi5.robot_shutdown(RSHD)
    libpyauboi5.logout(RSHD)
    libpyauboi5.destory_context(RSHD)
    libpyauboi5.uninitialize()

    sys.exit(0 if result == RS_SUCC else 1)

if __name__ == "__main__":
    main()
