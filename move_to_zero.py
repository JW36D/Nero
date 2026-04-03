#!/usr/bin/env python3
"""Move Nero arm back to a script-defined zero pose and open the gripper fully.

注意：
当前仓库里的 Nero 驱动不支持通过 SDK 下发“将当前位置写入控制器零点”的指令，
所以这里的“零点”是脚本中定义的回零姿态，而不是控制器内持久化零位。
"""

import argparse
import time
from typing import Optional

from pyAgxArm import AgxArmFactory, create_agx_arm_config


ZERO_JOINTS = [
    0.026511551337793867,
    -0.5728868736746187,
    0.013439035240356337,
    2.146655,
    0.019233528356977513,
    -0.06309365245959501,
    1.5388218948983605,
]

ZERO_SPEED_PERCENT = 7
JOINT_TOLERANCE_RAD = 0.02
ENABLE_TIMEOUT_S = 8.0
MOVE_TIMEOUT_S = 60.0
GRIPPER_MAX_WIDTH_M = 0.1
GRIPPER_FORCE_N = 1.0


def get_joint_msg(robot, timeout: float = 2.0):
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        joint_msg = robot.get_joint_angles()
        if joint_msg is not None:
            return joint_msg
        time.sleep(0.02)
    return None


def wait_until_enabled(robot, timeout: float) -> bool:
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        if robot.enable():
            return True
        time.sleep(0.05)
    return False


def joints_close(actual: Optional[list], target: list, tolerance: float) -> bool:
    if actual is None or len(actual) != len(target):
        return False
    return all(abs(a - b) <= tolerance for a, b in zip(actual, target))


def wait_until_reached(robot, target: list, timeout: float, tolerance: float) -> bool:
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        joint_msg = robot.get_joint_angles()
        status = robot.get_arm_status()

        actual = joint_msg.msg if joint_msg is not None else None
        if joints_close(actual, target, tolerance):
            if status is None or status.msg.motion_status == 0:
                return True

        time.sleep(0.05)
    return False


def set_gripper_max_open(end_effector) -> None:
    try:
        param = end_effector.get_gripper_teaching_pendant_param(
            timeout=1.0,
            min_interval=0.0,
        )
        if param is not None and round(param.msg.max_range_config, 3) != 0.1:
            ok = end_effector.set_gripper_teaching_pendant_param(
                teaching_range_per=param.msg.teaching_range_per,
                max_range_config=0.1,
                teaching_friction=param.msg.teaching_friction,
                timeout=1.0,
            )
            if not ok:
                print("警告：夹爪最大行程配置为 0.1m 失败，将直接发送最大张开命令。")
    except Exception as exc:
        print(f"警告：读取/设置夹爪最大行程失败：{exc}")

    end_effector.move_gripper(width=GRIPPER_MAX_WIDTH_M, force=GRIPPER_FORCE_N)
    time.sleep(0.5)


def build_argparser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="将 Nero 机械臂以速度 7 回到预设零点姿态，并把夹爪张开到最大。"
    )
    parser.add_argument("--channel", default="can0", help="CAN 通道名，默认 can0")
    parser.add_argument(
        "--interface",
        default="socketcan",
        help="CAN 接口类型，默认 socketcan",
    )
    parser.add_argument(
        "--speed",
        type=int,
        default=ZERO_SPEED_PERCENT,
        help="运行速度百分比，默认 7",
    )
    parser.add_argument(
        "--move-timeout",
        type=float,
        default=MOVE_TIMEOUT_S,
        help="回零等待超时，单位秒，默认 60",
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
    end_effector = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)

    robot.connect()
    time.sleep(0.1)
    robot.set_normal_mode()
    time.sleep(0.1)

    current_joint_msg = get_joint_msg(robot)
    if current_joint_msg is not None:
        print("当前关节角度:", current_joint_msg.msg)
    else:
        print("警告：暂未读取到当前关节角度，仍将继续下发回零命令。")

    if not wait_until_enabled(robot, ENABLE_TIMEOUT_S):
        raise RuntimeError("机械臂使能失败，请检查 CAN 连接和上电状态。")

    robot.set_speed_percent(args.speed)
    print(f"开始回零，目标角度: {ZERO_JOINTS}")
    print(f"速度百分比: {args.speed}")
    robot.move_j(ZERO_JOINTS)

    if wait_until_reached(
        robot,
        target=ZERO_JOINTS,
        timeout=args.move_timeout,
        tolerance=JOINT_TOLERANCE_RAD,
    ):
        print("机械臂已到达零点姿态。")
    else:
        print("警告：等待机械臂到达零点超时，请检查实际运动状态。")

    set_gripper_max_open(end_effector)
    print("已发送夹爪最大张开命令。")

    final_joint_msg = get_joint_msg(robot, timeout=1.0)
    if final_joint_msg is not None:
        print("当前关节角度:", final_joint_msg.msg)

    gripper_feedback = end_effector.get_gripper_ctrl_states()
    if gripper_feedback is not None:
        print(
            "夹爪反馈:",
            {
                "width_m": gripper_feedback.msg.width,
                "force_N": gripper_feedback.msg.force,
                "status_code": gripper_feedback.msg.status_code,
            },
        )


if __name__ == "__main__":
    main()
