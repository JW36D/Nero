#!/usr/bin/env python3
"""Leader drag + one-key robot pose capture for hand-eye calibration."""

import argparse
import json
import time
from pathlib import Path

from pyAgxArm import AgxArmFactory, create_agx_arm_config


def build_argparser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="手眼标定机器人位姿采集")
    parser.add_argument("--channel", default="can0", help="CAN 通道名，默认 can0")
    parser.add_argument(
        "--interface",
        default="socketcan",
        help="CAN 接口类型，默认 socketcan",
    )
    parser.add_argument(
        "--output",
        default="handeye_robot_samples.jsonl",
        help="输出文件，默认 handeye_robot_samples.jsonl",
    )
    parser.add_argument(
        "--normal-wait",
        type=float,
        default=0.25,
        help="切到 normal 后等待反馈稳定的时间，默认 0.25 秒",
    )
    parser.add_argument(
        "--leader-wait",
        type=float,
        default=0.1,
        help="切回 leader 后等待的时间，默认 0.1 秒",
    )
    parser.add_argument(
        "--read-timeout",
        type=float,
        default=1.5,
        help="等待新反馈的超时时间，默认 1.5 秒",
    )
    return parser


def wait_for_fresh_message(getter, last_timestamp, timeout: float):
    start = time.monotonic()
    latest = None
    while time.monotonic() - start < timeout:
        msg = getter()
        if msg is not None:
            latest = msg
            if last_timestamp is None or msg.timestamp != last_timestamp:
                return msg
        time.sleep(0.02)
    return latest


def append_jsonl(path: Path, data: dict) -> None:
    with path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(data, ensure_ascii=False) + "\n")


def main() -> None:
    args = build_argparser().parse_args()
    output_path = Path(args.output).expanduser()

    cfg = create_agx_arm_config(
        robot="nero",
        comm="can",
        channel=args.channel,
        interface=args.interface,
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()
    time.sleep(0.1)
    robot.set_leader_mode()
    time.sleep(args.leader_wait)

    last_flange_timestamp = None
    last_joint_timestamp = None
    sample_index = 0

    print(f"已进入 leader 模式，可手拖机械臂。")
    print(f"输出文件: {output_path}")
    print("每次把机械臂拖到目标位姿后按回车采样；输入 q 再回车退出。")

    while True:
        command = input(f"[sample {sample_index}] 回车采样 / q 退出: ").strip().lower()
        if command == "q":
            break

        robot.set_normal_mode()
        time.sleep(args.normal_wait)

        flange_pose = wait_for_fresh_message(
            robot.get_flange_pose,
            last_flange_timestamp,
            args.read_timeout,
        )
        joint_angles = wait_for_fresh_message(
            robot.get_joint_angles,
            last_joint_timestamp,
            args.read_timeout,
        )
        arm_status = robot.get_arm_status()

        if flange_pose is None:
            print("采样失败：没有读到法兰位姿。")
        elif joint_angles is None:
            print("采样失败：没有读到关节角。")
        else:
            sample = {
                "sample_index": sample_index,
                "captured_at": time.time(),
                "channel": args.channel,
                "flange_pose": flange_pose.msg,
                "flange_pose_timestamp": flange_pose.timestamp,
                "joint_angles": joint_angles.msg,
                "joint_angles_timestamp": joint_angles.timestamp,
                "motion_status": None if arm_status is None else arm_status.msg.motion_status,
            }
            append_jsonl(output_path, sample)
            last_flange_timestamp = flange_pose.timestamp
            last_joint_timestamp = joint_angles.timestamp
            sample_index += 1
            print("已保存样本:", sample)

        robot.set_leader_mode()
        time.sleep(args.leader_wait)

    print("采集结束。")


if __name__ == "__main__":
    main()
