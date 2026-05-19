from FRMotionAPI.Kinematics.unified_kinematic import UnifiedKinematics
import numpy as np

# 使用示例
if __name__ == '__main__':
    
    # === AUBO ===
    print("\n" + "="*60)
    print("AUBO")
    print("="*60)
    
    aubo = UnifiedKinematics(
        urdf_path='./aubo_description/urdf/aubo_i10H.urdf',
        base_link='base_link',
        tip_link='wrist3_Link',
        joint_prefix=None 
    )
    aubo.print_joint_info()
    print('------------')
    print('get_joint_limits_deg: ',aubo.get_joint_limits_deg())
    
    homePoseJoint = [-59.49914913366338, 33.3641707920792, 128.20790289256198, 
                     5.715578589108912, 91.71441831683167, -60.165686881188115]
    
    cart_pose = aubo.forward_kinematics(homePoseJoint)
    print(f"{cart_pose}")
    

    target_pose = [-0.09713551126364738, -0.9054365195710466, 0.35065690232358804, 
                   -167.67497848186798, -1.8473139695136984, 27.200702153573033]
    
    ik_solution = aubo.inverse_kinematics(
        homePoseJoint,
        target_pose,
        max_iterations=1000,
        tolerance=1e-4,
        use_log=True
    )
    print(f"\n{ik_solution}")

  
    # === FR3 示例（7轴） ===
    print("\n" + "="*60)
    print("FR3 7轴机械臂")
    print("="*60)
    
    fr3 = UnifiedKinematics(
        urdf_path='./franka_description/fr3.urdf',
        base_link='base',
        tip_link='fr3_link8',
        joint_prefix='fr3_joint' 
    )
    fr3.print_joint_info()
    print('------------')
    print('get_joint_limits_deg: ',fr3.get_joint_limits_deg())
    
  
    home_pose = [-0.154693, -0.438972, 0.743817, 179.034353, 0.164774, -179.987475]
    home_pose_joint = [-48.289, -13.751, -49.452, -80.094, -11.001, 70.399, 34.521]
    up_move_pose = [-0.154693, -0.438972, 0.643817, 179.034353, 0.164774, -179.987475]

    fr3_pose = fr3.forward_kinematics(home_pose_joint)
    print(f"FR3 初始位姿: {fr3_pose}")

    ik_solution = fr3.inverse_kinematics(
        home_pose_joint,
        up_move_pose,
        max_iterations=1000,
        tolerance=1e-4,
        use_log=True
    )
    print(f"\n{ik_solution}")
  
