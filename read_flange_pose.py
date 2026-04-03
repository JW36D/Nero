#!/usr/bin/env python3
"""实时读取 Nero 当前法兰位姿。"""

import argparse
import time

from pyAgxArm import AgxArmFactory, create_agx_arm_config


def build_argparser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="实时读取 Nero 法兰位姿")
    parser.add_argument("--channel", default="can0", help="CAN 通道名，默认 can0")
    parser.add_argument(
        "--interface",
        default="socketcan",
        help="CAN 接口类型，默认 socketcan",
    )
    parser.add_argument(
        "--mode",
        choices=("normal", "leader", "none"),
        default="normal",
        help="连接后切换的模式，默认 leader；手眼标定手拖时建议 leader",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.02,
        help="打印周期，单位秒，默认 0.02",
    )
    return parser


def main() -> None:
    args = build_argparser().parse_args()

    cfg = create_agx_arm_config(
        robot="nero",
        comm="can",
        channel=args.channel,
        interface=args.interface,
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()
    time.sleep(0.1)

    if args.mode == "normal":
        robot.set_normal_mode()
        time.sleep(0.1)
    elif args.mode == "leader":
        robot.set_leader_mode()
        time.sleep(0.1)

    print(f"channel={args.channel}, mode={args.mode}, interval={args.interval}s")
    if args.mode == "leader":
        print("当前为 leader 模式，可手动拖动机械臂并实时读取位姿。")
    elif args.mode == "normal":
        print("当前为 normal 模式，机械臂通常不能手动拖动。")

    last_timestamp = None
    while True:
        flange_pose = robot.get_flange_pose()
        if flange_pose is not None:
            x, y, z, roll, pitch, yaw = flange_pose.msg
            is_fresh = flange_pose.timestamp != last_timestamp
            last_timestamp = flange_pose.timestamp
            print(
                "flange_pose:",
                {
                    "x_m": x,
                    "y_m": y,
                    "z_m": z,
                    "roll_rad": roll,
                    "pitch_rad": pitch,
                    "yaw_rad": yaw,
                    "hz": flange_pose.hz,
                    "timestamp": flange_pose.timestamp,
                    "fresh": is_fresh,
                },
            )
        time.sleep(args.interval)


if __name__ == "__main__":
    main()
