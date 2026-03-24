import time
import math
from pyAgxArm import create_agx_arm_config, AgxArmFactory


# ====== 1) 根据你的实际环境修改这里 ======
CAN_CHANNEL = "can0"
SPEED_PERCENT = 20   # 先低速，安全一点

# 两个你已经验证过“不会碰撞”的安全关节点位（单位：rad）
# 下面只是示例值，你必须按你自己的机械臂实际安全姿态修改
HOME_J = [0.0, 0.2, 0.2, 0.0, 0.0, 0.0, 0.0]
OBS_J  = [0.3, 0.4, 0.1, 0.2, 0.0, 0.1, 0.0]

# 一个简单的目标法兰位姿（单位：m, rad）
# 格式: [x, y, z, roll, pitch, yaw]
# 下面只是模板示例，首次调试时建议改成“接近当前姿态的小改动”
P_TARGET = [0.30, 0.00, 0.35, 0.0, 0.0, 0.0]
L_TARGET = [0.32, 0.00, 0.35, 0.0, 0.0, 0.0]


# ====== 2) 初始化连接 ======
def create_robot():
    cfg = create_agx_arm_config(
        robot="nero",
        comm="can",
        channel=CAN_CHANNEL,
        interface="socketcan",
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()
    return robot


# ====== 3) 实用工具函数 ======
def wait_enable(robot, timeout=5.0):
    """循环使能，直到成功或超时"""
    start = time.time()
    while time.time() - start < timeout:
        if robot.enable():
            return True
        time.sleep(0.05)
    return False


def print_joint_angles(robot):
    msg = robot.get_joint_angles()
    if msg is None:
        print("关节角读取失败")
        return
    print("joint_angles(rad):", msg.msg)


def print_flange_pose(robot):
    msg = robot.get_flange_pose()
    if msg is None:
        print("法兰位姿读取失败")
        return
    print("flange_pose [x,y,z,r,p,y]:", msg.msg)


def print_arm_status(robot):
    msg = robot.get_arm_status()
    if msg is None:
        print("机械臂状态读取失败")
        return

    s = msg.msg
    print("arm_status:")
    print("  ctrl_mode     =", getattr(s, "ctrl_mode", None))
    print("  arm_status    =", getattr(s, "arm_status", None))
    print("  mode_feedback =", getattr(s, "mode_feedback", None))
    print("  motion_status =", getattr(s, "motion_status", None))
    print("  err_status    =", getattr(s, "err_status", None))


def wait_motion_done(robot, timeout=15.0):
    """
    根据 get_arm_status().msg.motion_status 等待动作完成
    文档中: 0=已到位, 1=未到位
    """
    start = time.time()
    while time.time() - start < timeout:
        msg = robot.get_arm_status()
        if msg is not None:
            motion_status = getattr(msg.msg, "motion_status", None)
            if motion_status == 0:
                return True
        time.sleep(0.05)
    return False


def move_j_and_wait(robot, joints, name="move_j"):
    print(f"\n执行 {name}: {joints}")
    robot.move_j(joints)
    ok = wait_motion_done(robot)
    print(f"{name} 完成: {ok}")
    print_joint_angles(robot)
    print_flange_pose(robot)
    print_arm_status(robot)


def move_p_and_wait(robot, pose, name="move_p"):
    print(f"\n执行 {name}: {pose}")
    robot.move_p(pose)
    ok = wait_motion_done(robot)
    print(f"{name} 完成: {ok}")
    print_joint_angles(robot)
    print_flange_pose(robot)
    print_arm_status(robot)


def move_l_and_wait(robot, pose, name="move_l"):
    print(f"\n执行 {name}: {pose}")
    robot.move_l(pose)
    ok = wait_motion_done(robot)
    print(f"{name} 完成: {ok}")
    print_joint_angles(robot)
    print_flange_pose(robot)
    print_arm_status(robot)


def estop(robot):
    print("\n!!! 触发电子急停 !!!")
    robot.electronic_emergency_stop()
    time.sleep(0.5)
    print_arm_status(robot)


# ====== 4) 主菜单 ======
def menu():
    print("\n======== Nero 调试菜单 ========")
    print("1  -> 打印当前关节角")
    print("2  -> 打印当前法兰位姿")
    print("3  -> 打印整体状态")
    print("4  -> move_j 到 HOME_J")
    print("5  -> move_j 到 OBS_J")
    print("6  -> move_p 到 P_TARGET")
    print("7  -> move_l 到 L_TARGET")
    print("8  -> 电子急停")
    print("9  -> 退出")
    print("===============================")


def main():
    robot = create_robot()
    print("已连接")

    # 建议先使能，再设置速度
    if not wait_enable(robot):
        print("使能失败，请检查机械臂状态/CAN/电源")
        return

    print("使能成功")
    robot.set_speed_percent(SPEED_PERCENT)
    print(f"速度已设置为 {SPEED_PERCENT}%")

    # 启动时先看一眼当前状态
    print_joint_angles(robot)
    print_flange_pose(robot)
    print_arm_status(robot)

    while True:
        menu()
        cmd = input("请输入指令: ").strip()

        try:
            if cmd == "1":
                print_joint_angles(robot)

            elif cmd == "2":
                print_flange_pose(robot)

            elif cmd == "3":
                print_arm_status(robot)

            elif cmd == "4":
                move_j_and_wait(robot, HOME_J, "HOME_J")

            elif cmd == "5":
                move_j_and_wait(robot, OBS_J, "OBS_J")

            elif cmd == "6":
                move_p_and_wait(robot, P_TARGET, "P_TARGET")

            elif cmd == "7":
                move_l_and_wait(robot, L_TARGET, "L_TARGET")

            elif cmd == "8":
                estop(robot)

            elif cmd == "9":
                print("退出程序")
                break

            else:
                print("无效输入，请重试")

        except KeyboardInterrupt:
            print("\n收到 Ctrl+C，执行电子急停")
            estop(robot)
            break
        except Exception as e:
            print(f"\n发生异常: {e}")
            print("建议先不要继续发运动指令，必要时手动急停")
            break


if __name__ == "__main__":
    main()