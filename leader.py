import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory

cfg = create_agx_arm_config(robot="nero", comm="can", channel="can0")
robot = AgxArmFactory.create_arm(cfg)
end_effector = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
robot.connect()

# while not robot.enable():
#     time.sleep(0.01)

robot.set_leader_mode()
time.sleep(0.1)

# robot.set_normal_mode()
# time.sleep(0.1)


while True:
    # msg = robot.get_leader_joint_angles()
    # if msg is not None:
    #     print("关节角度:",msg.msg)

    gcs = end_effector.get_gripper_ctrl_states()
    if gcs is not None:
        print("width(m)=", gcs.msg.width, "force(N)=", gcs.msg.force)
    time.sleep(0.01)

# while True:
#     gs = end_effector.get_gripper_status()
#     if gs is not None:
#         print("width(m)=", gs.msg.width, "force(N)=", gs.msg.force)
#         print("hz=", gs.hz, "timestamp=", gs.timestamp)
#         # break
#     time.sleep(0.05)