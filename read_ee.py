import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory


cfg = create_agx_arm_config(robot="nero", comm="can", channel="can0")
robot = AgxArmFactory.create_arm(cfg)
gripper = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
robot.connect()

time.sleep(0.5)
gripper.move_gripper(width=0.01, force=1.0)
print("Gripper target width set to 0.05 m")
