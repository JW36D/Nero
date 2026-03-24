import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory

cfg = create_agx_arm_config(robot="nero", comm="can", channel="can_right")
robot = AgxArmFactory.create_arm(cfg)
robot.connect()
robot.set_normal_mode()
time.sleep(1)

while not robot.enable():
    time.sleep(0.01)

