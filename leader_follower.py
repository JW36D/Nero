import time
import signal
from pyAgxArm import create_agx_arm_config, AgxArmFactory

MASTER_CHANNEL = "can1"
SLAVE_CHANNEL = "can0"

RUN_HZ = 200            # 主从循环频率，200Hz 起步更稳
PRINT_HZ = 2            # 每秒打印状态次数
STARTUP_DELAY = 1.0     # 模式切换后等待稳定
ENABLE_TIMEOUT = 5.0    # 从臂使能超时（秒）
GRIPPER_SYNC_HZ = 50    # 夹爪同步频率
GRIPPER_WIDTH_EPS = 0.0005  # 宽度变化阈值（m）
DEFAULT_GRIPPER_MAX_RANGE = 0.1


class DualNeroTeleop:
    def __init__(self):
        self.master = None
        self.slave = None
        self.master_ee = None
        self.slave_ee = None
        self.running = True
        self.last_print_time = 0.0
        self.last_gripper_sync_time = 0.0
        self.last_slave_gripper_width = None
        self.master_gripper_max_range = DEFAULT_GRIPPER_MAX_RANGE
        self.slave_gripper_max_range = DEFAULT_GRIPPER_MAX_RANGE

    def create_robot(self, channel: str):
        cfg = create_agx_arm_config(
            robot="nero",
            comm="can",
            channel=channel,
            interface="socketcan",
        )
        robot = AgxArmFactory.create_arm(cfg)
        return robot

    def get_master_gripper_command(self):
        if self.master_ee is None:
            return None, None

        # Protocol V1.2.1 + SDK parser map show 0x159 is treated as
        # gripper control feedback. In leader mode we should read this first.
        gcs = self.master_ee.get_gripper_ctrl_states()
        if gcs is not None and gcs.msg is not None:
            return getattr(gcs.msg, "width", None), getattr(gcs.msg, "force", 1.0)

        gs = self.master_ee.get_gripper_status()
        if gs is not None and gs.msg is not None:
            return getattr(gs.msg, "width", None), getattr(gs.msg, "force", 1.0)

        return None, None

    @staticmethod
    def _normalize_max_range(value):
        if value is None:
            return DEFAULT_GRIPPER_MAX_RANGE
        v = float(value)
        if abs(v - 0.07) < 1e-6:
            return 0.07
        if abs(v - 0.1) < 1e-6:
            return 0.1
        return DEFAULT_GRIPPER_MAX_RANGE

    def refresh_gripper_teaching_params(self):
        if self.master_ee is None or self.slave_ee is None:
            return

        try:
            master_param = self.master_ee.get_gripper_teaching_pendant_param(
                timeout=1.0, min_interval=0.0
            )
            if master_param is not None and master_param.msg is not None:
                self.master_gripper_max_range = self._normalize_max_range(
                    getattr(master_param.msg, "max_range_config", None)
                )
                print(
                    "[MASTER] teach param:",
                    "range_per=",
                    getattr(master_param.msg, "teaching_range_per", None),
                    "max_range=",
                    self.master_gripper_max_range,
                    "friction=",
                    getattr(master_param.msg, "teaching_friction", None),
                )
        except Exception as e:
            print(f"[WARN] master teaching param read failed: {e}")

        try:
            slave_param = self.slave_ee.get_gripper_teaching_pendant_param(
                timeout=1.0, min_interval=0.0
            )
            if slave_param is not None and slave_param.msg is not None:
                self.slave_gripper_max_range = self._normalize_max_range(
                    getattr(slave_param.msg, "max_range_config", None)
                )
                print(
                    "[SLAVE ] teach param:",
                    "range_per=",
                    getattr(slave_param.msg, "teaching_range_per", None),
                    "max_range=",
                    self.slave_gripper_max_range,
                    "friction=",
                    getattr(slave_param.msg, "teaching_friction", None),
                )
        except Exception as e:
            print(f"[WARN] slave teaching param read failed: {e}")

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

        try:
            if self.master_ee is not None:
                width, _ = self.get_master_gripper_command()
                if width is not None:
                    print("[MASTER] gripper width:", round(width, 4))
        except Exception as e:
            print(f"[WARN] master gripper read failed: {e}")

        try:
            if self.slave_ee is not None:
                gs = self.slave_ee.get_gripper_status()
                if gs is not None:
                    print("[SLAVE ] gripper width:", round(gs.msg.width, 4))
        except Exception as e:
            print(f"[WARN] slave gripper read failed: {e}")

    def sync_gripper(self):
        if self.master_ee is None or self.slave_ee is None:
            return

        now = time.time()
        if now - self.last_gripper_sync_time < 1.0 / GRIPPER_SYNC_HZ:
            return
        self.last_gripper_sync_time = now

        try:
            width, force = self.get_master_gripper_command()
            if width is None:
                return

            max_range = min(self.master_gripper_max_range, self.slave_gripper_max_range)
            width = max(0.0, min(max_range, float(width)))
            force = max(0.0, min(3.0, float(force)))

            if (
                self.last_slave_gripper_width is not None
                and abs(width - self.last_slave_gripper_width) < GRIPPER_WIDTH_EPS
            ):
                return

            self.slave_ee.move_gripper(width=width, force=force)
            self.last_slave_gripper_width = width
        except Exception as e:
            print(f"[WARN] gripper sync failed: {e}")

    def init(self):
        print("[1/5] connecting master:", MASTER_CHANNEL)
        self.master = self.create_robot(MASTER_CHANNEL)

        print("[2/5] connecting slave :", SLAVE_CHANNEL)
        self.slave = self.create_robot(SLAVE_CHANNEL)

        print("[2.5/5] init grippers")
        self.master_ee = self.master.init_effector(self.master.OPTIONS.EFFECTOR.AGX_GRIPPER)
        self.slave_ee = self.slave.init_effector(self.slave.OPTIONS.EFFECTOR.AGX_GRIPPER)

        print("[2.8/5] connect master/slave")
        self.master.connect()
        self.slave.connect()

        print("[3/5] set master -> leader mode")
        self.master.set_leader_mode()

        print("[4/5] set slave  -> follower mode")
        self.slave.set_follower_mode()

        time.sleep(STARTUP_DELAY)

        print("[4.5/5] read gripper teaching params")
        self.refresh_gripper_teaching_params()

        # print("[5/5] enable slave")
        # ok = self.wait_enable(self.slave, ENABLE_TIMEOUT)
        # print("[INFO] slave enable:", ok)

        # if not ok:
        #     raise RuntimeError("slave enable timeout")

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

            self.sync_gripper()

            self.print_status_brief()

            dt = time.time() - t0
            sleep_time = period - dt
            if sleep_time > 0:
                time.sleep(sleep_time)

    def stop(self):
        self.running = False


def main():
    app = DualNeroTeleop()

    def handle_sigint(sig, frame):
        app.stop()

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
