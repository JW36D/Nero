from pyAgxArm import create_agx_arm_config, AgxArmFactory
robot_cfg = create_agx_arm_config(robot="nero", comm="can", channel="can_right", interface="socketcan")
robot = AgxArmFactory.create_arm(robot_cfg)
robot.connect()
robot.set_normal_mode()