from FRMotionAPI.robots.AUBO import AuboRobot
# from robot_motion_plan import RobotTrajectoryPlanner
from FRMotionAPI.robot_motion_plan import RobotTrajectoryPlanner
import numpy as np


if __name__ == '__main__':
    robot=AuboRobot("10.109.40.63")
    angle_cert_pose=robot.getTcpAnglePose()
    # robot.getJointPositionsAngle()
    # angle_cert_pose[2]-=0.06
    # robot.example_movel_angle(angle_cert_pose)

    angle_joint_pose=robot.getJointPositionsAngle()



    # # -----------------servo joint v2-----------------------
    
    home_cart_pose = [0.006220021855534546, -0.3975747302666475, 0.5599200851771473, -179.38134396873127, -0.0017399852382853351, 90.84392508831921]
    home_joint_pose = [-58.8862933168317, 33.37925433168317, 127.9821151859504, 4.1515315594059405, 89.49497215346535, -59.590965346534645]
    target_cart_pose = [0.06927137339995851, -0.8342650473520062, 0.49343517731499387, -179.38094697014313, -0.00010599358019464111, 90.84642651325026]
    target_joint_pose = [-71.44376547029702, -13.102877475247524, 96.86021435950413, 19.636448019801982, 89.29308477722773, -72.15106745049505]

    target_cart_pose2 = [0.07098259459160546, -0.8283516939357226, 0.7145244233173843, -179.53385487755045, 0.10830542668733759, 90.97995410479172]
    target_joint_pose2 = [-71.21944616336634, -9.307162747524751, 79.9631973140496, -0.9073329207920794, 89.41174195544554, -72.02111695544554]


    robot.example_movel_angle(home_cart_pose.copy())
    # robot.example_movej_angle(home_joint_pose.copy())

    q_init = np.array(home_joint_pose.copy())
    # target = np.array(target_cart_pose.copy())
    targets = np.array([[0.06927137339995851, -0.8342650473520062, 0.49343517731499387, -179.38094697014313, -0.00010599358019464111, 90.84642651325026],
                        [0.07098259459160546, -0.8283516939357226, 0.7145244233173843, -179.53385487755045, 0.10830542668733759, 90.97995410479172]])

    # Create FK solver
    planner = RobotTrajectoryPlanner(
        urdf_path = "./aubo_description/urdf/aubo_i10H.urdf",
        base_link="base_link",
        tip_link="wrist3_Link"
    )
    
    # Print joint info
    info = planner.get_joint_info()
    print(f"\nRobot Info:")
    print(f"  DOF: {info['dof']}")
    print(f"  Joints: {info['joint_names']}")

    valid, violations = planner.validate_joint_limits(home_joint_pose.copy(),is_angle=True)
    if not valid:
        print(f"\nJoint limit violations:")
        for v in violations:
            print(f"  {v}")
        if input("\nContinue anyway? (y/N): ").lower() != 'y':
            # sys.exit(1)
            pass
    
    # Plan

    # # 多段规划 → 一条完整轨迹
    # traj = planner.plan_multi_waypoint_trajectory(
    #     q_init, targets,
    #     q_is_angle=True, target_is_angle=True,
    #     vmax=0.5, amax=0.5, sample_dt=0.01,
    #     use_nullspace=True, use_log=False,
    #     pos_tol=5e-4, rot_tol=5e-3,
    #     max_iters=10000, tau_max=0.1
    # )


    # 方法2：一次性多段规划
    traj = planner.plan_via_joint_path(q_init, targets,q_is_angle=True, target_is_angle=True,
                        vmax=0.5, amax=0.5, sample_dt=0.01,
                        use_nullspace=True, use_log=False,
                        pos_tol=5e-4, rot_tol=5e-3,
                        max_iters=10000, tau_max=0.1)
    # planner.save_csv(traj, "full_trajectory.csv")

    data = planner.extract_trajectory_data(traj)
    print(f"Times: {data['times'].shape}")           # (N,)
    print(f"Positions: {data['positions'].shape}")   # (N, dof)
    print(f"Velocities: {data['velocities'].shape}") # (N, dof)
    print(f"Positions: {data['positions']}")   # (N, dof)
    print(f"joint_names: {data['joint_names']}")

    joint_pose_rad = data['positions']
    robot.exampleServoj1(joint_pose_rad,is_angle=False)

    
    
