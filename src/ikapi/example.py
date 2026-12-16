from src.ikapi import A2DKinematics


def main():
    ik = A2DKinematics()

    left_zero_pose = ik.forward_left()
    print("left zero pose matrix:")
    print(left_zero_pose)
    #关节为0时的末端位姿
    right_zero_pose = ik.forward_right()
    print("right zero pose matrix:")
    print(right_zero_pose)

    #     custom left joint:
    # {'idx01_waist_lift_joint': 0.2, 
    #  'idx02_waist_pitch_joint': 0.3, 
    #  'idx05_left_arm_joint1': 0.5, 
    #  'idx06_left_arm_joint2': 0.0, 
    #  'idx07_left_arm_joint3': 0.0, 
    #  'idx08_left_arm_joint4': -0.4, 
    #  'idx09_left_arm_joint5': 0.0, 
    #  'idx10_left_arm_joint6': 0.0, 
    #  'idx11_left_arm_joint7': 0.0, 
    #  'left_robotiq_finger_joint': 0.0}
    custom_left_joints = ik.zero_left_joints()
    custom_left_joints["idx01_waist_lift_joint"] = 0.2
    custom_left_joints["idx02_waist_pitch_joint"] = 0.3
    custom_left_joints["idx05_left_arm_joint1"] = 0.5
    custom_left_joints["idx08_left_arm_joint4"] = -0.4
    custom_left_pose = ik.forward_left(custom_left_joints)
    print("custom left pose matrix:")
    print(custom_left_pose)
    print("custom left joint:")
    print(custom_left_joints)


    custom_right_joints = ik.zero_right_joints()
    custom_right_joints["idx12_right_arm_joint1"] = -0.5
    custom_right_joints["idx15_right_arm_joint4"] = 0.4
    custom_right_pose = ik.forward_right(custom_right_joints)
    print("custom right pose matrix:")
    print(custom_right_pose)

    left_solution = ik.inverse_left(custom_left_pose, initial_position=custom_left_joints)
    print("left ik:", left_solution)

    right_solution = ik.inverse_right(custom_right_pose, initial_position=custom_right_joints)
    print("right ik:", right_solution)

    ik.close()


if __name__ == "__main__":
    main()
