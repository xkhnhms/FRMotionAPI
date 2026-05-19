from FRMotionAPI.Kinematics.unified_kinematic_pla import KinematicsSolverPla
import numpy as np

# 使用示例
if __name__ == '__main__':
    

    print("\n" + "="*60)
    print("AUBO")
    print("="*60)
    
    try:
        aubo = KinematicsSolverPla(
            urdf_path='./aubo_description/urdf/aubo_i10H.urdf',
            base_link='base_link',
            tip_link='wrist3_Link',
            joint_prefix=None
        )
        aubo.print_joint_info()
        
        # 测试获取速度限制
        vel_limits = aubo.get_joint_velocity_limits()
        print(f"关节速度限制 (rad/s): {vel_limits}")
        
        # 测试获取加速度限制
        acc_limits = aubo.get_joint_acceleration_limits()
        print(f"关节加速度限制 (rad/s²): {acc_limits}")
        
        # 测试获取所有限制
        all_limits = aubo.get_all_joint_limits()
        print(f"\n所有关节限制信息:")
        print(f"  关节名称: {all_limits['names']}")
        
        homePoseJoint = np.array([-59.49914913366338, 33.3641707920792, 128.20790289256198, 
                                  5.715578589108912, 91.71441831683167, -60.165686881188115])
        
        cart_pose = aubo.forward_kinematics(homePoseJoint)
        print(f": {cart_pose}")
        
    except Exception as e:
        print(f"AUBO测试失败: {e}")
        import traceback
        traceback.print_exc()
    

    print("\n" + "="*60)
    print("FR3 7轴机械臂 (手动指定限位)")
    print("="*60)
    
    # FR3的真实关节限位（度）
    fr3_limits_deg = [
        (-166.2, 166.2),   # fr3_joint1
        (-105.2, 105.2),   # fr3_joint2
        (-166.2, 166.2),   # fr3_joint3
        (-176.3, -6.7),    # fr3_joint4
        (-164.8, 164.8),   # fr3_joint5
        (25.2, 264.8),     # fr3_joint6
        (-174.8, 174.8)    # fr3_joint7
    ]
    
    # FR3的速度限制（rad/s）从URDF中获取
    fr3_velocity_limits = [
        2.62,  # joint1
        2.62,  # joint2
        2.62,  # joint3
        2.62,  # joint4
        5.26,  # joint5
        4.18,  # joint6
        5.26   # joint7
    ]
    
    # FR3的加速度限制（rad/s²）近似值
    fr3_acceleration_limits = [
        6.0,   # joint1 (从deceleration_limit)
        6.0,   # joint2
        6.0,   # joint3
        6.0,   # joint4
        10.0,  # joint5
        8.0,   # joint6
        10.0   # joint7
    ]
    
    try:
        fr3 = KinematicsSolverPla(
            urdf_path='./fr3.urdf',
            base_link='base',
            tip_link='fr3_link8',
            joint_prefix='fr3_joint',
            joint_limits_deg=fr3_limits_deg,  # 手动指定限位
            joint_velocity_limits=fr3_velocity_limits,  # 手动指定速度限制
            joint_acceleration_limits=fr3_acceleration_limits  # 手动指定加速度限制
        )
        fr3.print_joint_info()
        

        print("\n获取关节速度限制:")
        vel_limits = fr3.get_joint_velocity_limits()
        for i, (name, vel) in enumerate(zip(fr3.get_joint_names(), vel_limits)):
            print(f"  {name}: {vel:.3f} rad/s ({np.rad2deg(vel):.1f}°/s)")
        
        print("\n获取关节加速度限制:")
        acc_limits = fr3.get_joint_acceleration_limits()
        for i, (name, acc) in enumerate(zip(fr3.get_joint_names(), acc_limits)):
            print(f"  {name}: {acc:.3f} rad/s² ({np.rad2deg(acc):.1f}°/s²)")
        
        home_pose_joint = np.array([-48.289, -13.751, -49.452, -80.094, -11.001, 70.399, 34.521])
        up_move_pose = np.array([-0.154693, -0.438972, 0.643817, 179.034353, 0.164774, -179.987475])
        
        fr3_pose = fr3.forward_kinematics(home_pose_joint)
        print(f"\nFR3 初始位姿: {fr3_pose}")
        
        ik_solution = fr3.inverse_kinematics(
            home_pose_joint,
            up_move_pose,
            max_iterations=500,
            tolerance=1e-4,
            use_log=True
        )
        print(f": {ik_solution}")
        
    except Exception as e:
        print(f"FR3测试失败: {e}")
        import traceback
        traceback.print_exc()
