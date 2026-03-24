import time
import signal
import sys
from pyAgxArm import create_agx_arm_config, AgxArmFactory

MASTER_CHANNEL = "can_right"
SLAVE_CHANNEL = "can_left"

RUN_HZ = 200            # 主从循环频率，200Hz 起步更稳
PRINT_HZ = 2            # 每秒打印状态次数
STARTUP_DELAY = 1.0     # 模式切换后等待稳定
ENABLE_TIMEOUT = 5.0    # 从臂使能超时（秒）


class DualNeroTeleop:
    def __init__(self):
        self.master = None
        self.slave = None
        self.running = True
        self.last_print_time = 0.0

    def create_robot(self, channel: str):
        cfg = create_agx_arm_config(
            robot="nero",
            comm="can",
            channel=channel,
            interface="socketcan",
        )
        robot = AgxArmFactory.create_arm(cfg)
        robot.connect()
        return robot

    def safe_stop(self, reason="manual stop"):
        print(f"\n[STOP] {reason}")
        try:
            if self.slave is not None:
                self.slave.electronic_emergency_stop()
                print("[OK] slave emergency stop sent")
        except Exception as e:
            print(f"[WARN] slave estop failed: {e}")

        try:
            if self.master is not None:
                self.master.electronic_emergency_stop()
                print("[OK] master emergency stop sent")
        except Exception as e:
            print(f"[WARN] master estop failed: {e}")

    def wait_enable(self, robot, timeout=5.0):
        start = time.time()
        while time.time() - start < timeout:
            try:
                if robot.enable():
                    return True
            except Exception:
                pass
            time.sleep(0.02)
        return False

    def print_status_brief(self):
        now = time.time()
        if now - self.last_print_time < 1.0 / PRINT_HZ:
            return
        self.last_print_time = now

        try:
            msg = self.master.get_leader_joint_angles()
            if msg is not None:
                print("[MASTER] leader joints:", [round(x, 4) for x in msg.msg])
        except Exception as e:
            print(f"[WARN] master read failed: {e}")

        try:
            msg = self.slave.get_joint_angles()
            if msg is not None:
                print("[SLAVE ] current joints:", [round(x, 4) for x in msg.msg])
        except Exception as e:
            print(f"[WARN] slave read failed: {e}")

    def init(self):
        print("[1/5] connecting master:", MASTER_CHANNEL)
        self.master = self.create_robot(MASTER_CHANNEL)

        print("[2/5] connecting slave :", SLAVE_CHANNEL)
        self.slave = self.create_robot(SLAVE_CHANNEL)

        print("[3/5] set master -> leader mode")
        self.master.set_leader_mode()

        print("[4/5] set slave  -> follower mode")
        self.slave.set_follower_mode()

        time.sleep(STARTUP_DELAY)

        print("[5/5] enable slave")
        ok = self.wait_enable(self.slave, ENABLE_TIMEOUT)
        print("[INFO] slave enable:", ok)

        if not ok:
            raise RuntimeError("slave enable timeout")

        print("[READY] Teleop is ready.")
        print("现在可以手拖主臂， 从臂将跟随。")
        print("按 Ctrl+C 安全停止。")

    def run(self):
        period = 1.0 / RUN_HZ
        while self.running:
            t0 = time.time()

            msg = self.master.get_leader_joint_angles()
            if msg is not None and msg.msg is not None:
                joints = list(msg.msg)

                # 基本保护：只接受 7 轴数据
                if len(joints) == 7:
                    self.slave.move_js(joints)

            self.print_status_brief()

            dt = time.time() - t0
            sleep_time = period - dt
            if sleep_time > 0:
                time.sleep(sleep_time)

    def stop(self):
        self.running = False
        self.safe_stop("Ctrl+C or exception")


def main():
    app = DualNeroTeleop()

    def handle_sigint(sig, frame):
        app.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_sigint)

    try:
        app.init()
        app.run()
    except KeyboardInterrupt:
        app.stop()
    except Exception as e:
        print(f"[ERROR] {e}")
        app.safe_stop("exception")
        raise


if __name__ == "__main__":
    main()