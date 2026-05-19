from FRMotionAPI.Kinematics.teact_kinematic import  FilesystemPath,create_env,resolve_pose,inverse_kinematic
import numpy as np

if __name__ == '__main__':
    print("创建 Aubo 机器人环境")
    base_path = "./aubo_description/urdf"
    urdf_path = FilesystemPath(f"{base_path}/aubo_i10H_v1.urdf")
    srdf_path = FilesystemPath(f"{base_path}/aubo_i10H_v1.srdf")

    env = create_env(urdf_path,srdf_path)
    kin_group = env.getKinematicGroup("manipulator_i10H")
    print(f"成功获取运动学组，关节数量: {len(kin_group.getJointNames())}")

    # q_init_cart = [0.006219003130980189, -0.39757270615087265, 0.5599120108393485, 178.03474356469798, 0.03564292742256733, 90.81348963666778]
    # q_init = np.array([-59.49914913366338, 33.3641707920792, 128.20790289256198, 5.715578589108912, 91.71441831683167, -60.165686881188115])

    # t2 = [  -0.09017923678087533, -0.9258611995964894, 0.44830137360721817, -167.67497848186798, -1.8473139695136984, 27.200702153573033]
    # t3 = [  -0.09713551126364738, -0.9054365195710466, 0.35065690232358804, -167.67497848186798, -1.8473139695136984, 27.200702153573033]

    
    test_joints_deg = [-59.49914913366338, 33.3641707920792, 128.20790289256198, 5.715578589108912, 91.71441831683167, -60.165686881188115]  # 简单姿态
    

    fk_result = kin_group.calcFwdKin(np.deg2rad(test_joints_deg))
    # tool0_pose = fk_result["tool0"]

    tool0_pose = fk_result["wrist3_Link"]
    robot_pose = resolve_pose(tool0_pose)
    print(f"FK 位姿: {[round(x, 4) for x in robot_pose]}")
    

    print("\n" + "="*60)
    
    # solutions = inverse_kinematic(kin_group, robot_pose, [0, 0, 0, 0, 0, 0])
    solutions = inverse_kinematic(kin_group, robot_pose, test_joints_deg, tip_link_name = "wrist3_Link",working_frame = "base_link")
    print(f"找到 {len(solutions)} 个解")
    
    for i, sol in enumerate(solutions):
        print(f"解 {i+1}: {[round(x, 2) for x in sol]}")
        
        verify_fk = kin_group.calcFwdKin(np.deg2rad(sol))
        # verify_pose = resolve_pose(verify_fk["tool0"])
        verify_pose = resolve_pose(verify_fk["wrist3_Link"])
        print(f"  验证位姿: {[round(x, 4) for x in verify_pose]}")
        print(f"  原始位姿: {[round(x, 4) for x in robot_pose]}")
    
    # 测试目标位姿
    print("\n" + "="*60)

    # target_pose_xyzrpy = [-0.09017923678087533, -0.9258611995964894, 0.44830137360721817, 
    #                       -167.67497848186798, -1.8473139695136984, 27.200702153573033]

    target_pose_xyzrpy = [-0.09713551126364738, -0.9054365195710466, 0.35065690232358804, 
                          -167.67497848186798, -1.8473139695136984, 27.200702153573033]
    print(f"目标位姿: {[round(x, 4) for x in target_pose_xyzrpy]}")
    
    # 计算目标距离
    dist = np.sqrt(target_pose_xyzrpy[0]**2 + target_pose_xyzrpy[1]**2 + target_pose_xyzrpy[2]**2)
    print(f"目标距离: {dist:.4f} m")
    
    if dist > 1.3:
        print("目标距离可能超出工作空间 (Aubo i10H 最大半径约 1.3m)")
    
    solutions2 = inverse_kinematic(kin_group, target_pose_xyzrpy, test_joints_deg)
    print(f"找到 {len(solutions2)} 个逆解")
    
    for i, sol in enumerate(solutions2):
        print(f"解 {i+1}: {[round(x, 2) for x in sol]}")
