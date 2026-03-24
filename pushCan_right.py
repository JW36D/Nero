from pyAgxArm import create_agx_arm_config, AgxArmFactory
robot_cfg = create_agx_arm_config(robot="nero", comm="can", channel="can_right", interface="socketcan")
robot1 = AgxArmFactory.create_arm(robot_cfg)
robot1.connect()
robot1.set_normal_mode()