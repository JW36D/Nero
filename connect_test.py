from pyAgxArm import create_agx_arm_config, AgxArmFactory

cfg = create_agx_arm_config(robot="nero", comm="can", channel="can_left", interface="socketcan")
robot = AgxArmFactory.create_arm(cfg)
robot.connect()
import time
while True:
    ja = robot.get_joint_angles()
    if ja is not None:
        print(ja.msg)
    time.sleep(0.01)