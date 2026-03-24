import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory

cfg = create_agx_arm_config(robot="nero", comm="can", channel="can_right")
robot = AgxArmFactory.create_arm(cfg)
gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
robot.connect()

time.sleep(0.5)
print("gripper is_ok =", gripper.is_ok())
print("gripper fps   =", gripper.get_fps())
print("status        =", gripper.get_gripper_status())