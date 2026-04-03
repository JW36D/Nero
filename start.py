import time
from pyAgxArm import create_agx_arm_config, AgxArmFactory

cfg = create_agx_arm_config(robot="nero", comm="can", channel="can0")
robot = AgxArmFactory.create_arm(cfg)
robot.connect()
robot.set_normal_mode()



# print("robotic arm joint_nums =", robot.joint_nums)

# for joint_index in range(1, robot.joint_nums + 1):
#     start_t = time.monotonic()
#     while True:
#         if robot.enable(joint_index):
#             print(f"enable joint {joint_index} success")
#             break
#         if time.monotonic() - start_t > 5.0:
#             print(f"enable joint {joint_index} timeout (5s)")
#             break
#         time.sleep(0.01)

# while True:
#     arm_status = robot.get_arm_status()
#     if arm_status is not None:
#         print(arm_status.msg)
#         print(arm_status.hz, arm_status.timestamp)
#     time.sleep(0.02)

while True:
    ja = robot.get_joint_angles()
    if ja is not None:
        print(ja.msg)
        print(ja.hz, ja.timestamp)
    time.sleep(0.005)


# ja = robot.get_joint_angles()
# if ja is not None:
#     print(ja.msg)
#     print(ja.hz, ja.timestamp)
# time.sleep(0.5)

# print("enabling robot...")
# while not robot.enable():
#     time.sleep(0.01)


