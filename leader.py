import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory

cfg = create_agx_arm_config(robot="nero", comm="can", channel="can_left")
robot = AgxArmFactory.create_arm(cfg)
robot.connect()
robot.set_leader_mode()

while True:
    msg = robot.get_leader_joint_angles()
    if msg is not None:
        print(msg.msg)
    time.sleep(0.01)