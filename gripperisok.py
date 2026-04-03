import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory

cfg = create_agx_arm_config(robot="nero", comm="can", channel="can0")
robot = AgxArmFactory.create_arm(cfg)
end_effector = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
robot.connect()

time.sleep(0.5)
print("effector is_ok =", end_effector.is_ok())


gs = end_effector.get_gripper_status()
if gs is not None:
    print("width(m)=", gs.msg.width, "force(N)=", gs.msg.force)
    print("hz=", gs.hz, "timestamp=", gs.timestamp)
time.sleep(1)

# 张开到 5cm，力 1N
end_effector.move_gripper(width=0.05, force=1.0)
time.sleep(1.0)

# 闭合（宽度 0）
end_effector.move_gripper(width=0.02, force=1.0)