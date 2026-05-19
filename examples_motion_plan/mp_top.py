from FRMotionAPI.motion_plan.mp_top import JointMotionPlanner
from FRMotionAPI.Kinematics.unified_kinematic_pla import KinematicsSolverPla
    

# 使用示例
if __name__ == '__main__':
    
    # 测试数据
    start_joints = [-59.49914913366338, 33.3641707920792, 128.20790289256198, 
                        5.715578589108912, 91.71441831683167, -60.165686881188115]
    target_poses = [
        [0.003641100163481745, -0.7581416378073874, 0.49947188144919213, 
         178.03706504666417, 0.03524930951384048, 90.8135200896591],
        [-0.09017923678087533, -0.9258611995964894, 0.44830137360721817, 
         -167.67497848186798, -1.8473139695136984, 27.200702153573033],
        [-0.09713551126364738, -0.9054365195710466, 0.35065690232358804, 
         -167.67497848186798, -1.8473139695136984, 27.200702153573033]
    ]
    
    aubo = KinematicsSolverPla(
            urdf_path='./aubo_description/urdf/aubo_i10H.urdf',
            base_link='base_link',
            tip_link='wrist3_Link',
            joint_prefix=None
            # 不指定 joint_limits_deg，自动从URDF解析
        )
    aubo.print_joint_info()

    target_joints_list = aubo.make_mp_waypoints(start_joints,target_poses,
                                                max_iterations=500,
                                                tolerance=1e-4,
                                                use_log=False)
    print('target_joints_list: ',target_joints_list)

    
    
    # 慢速模式
    slow_planner = JointMotionPlanner(max_velocity_limits=[2.088, 2.082, 3.27, 3.6, 3.3, 3.078],  # 限制速度上限
                                        max_acceleration_limits=[3.0, 3.0, 3.0, 4.0, 4.0, 4.0],
                                        control_cycle=0.02,
                                        use_top=True,
                                        verbose=True
                                    )
    q_interp = slow_planner.plan(
        start_joints_deg=start_joints, 
        target_joints_deg_list=target_joints_list, 
        velocity_ratio=0.05, # 0.1
        acceleration_ratio=0.05,
        time_scaling=1.0,
        interpolation_type='cubic',
        num_interp_steps=800,
        output_unit='deg'
    )
    print(f"\n慢速模式总时间: {q_interp['total_time']:.3f} 秒")
    print('q_interp: ',q_interp['position'])

    # from FRMotionAPI.robots.AUBO import AuboRobot

    # robot=AuboRobot("10.109.40.63")
    # angle_cert_pose=robot.getTcpAnglePose()
    # robot.example_movej_angle(start_joints.copy(), acc=0.8,speed=0.65)
    # robot.exampleServoj1(q_interp['position'],is_angle=True)
