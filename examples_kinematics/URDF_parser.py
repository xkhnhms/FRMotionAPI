from FRMotionAPI.Kinematics.URDF_parser import UnifiedRobotModel


# 使用示例
if __name__ == '__main__':
    
    # === AUBO 示例 ===
    print("\n" + "="*60)
    print("加载 AUBO i10H")
    print("="*60)
    
    aubo = UnifiedRobotModel(
        # urdf_path="./aubo_description/urdf/aubo_i10H.urdf",
        urdf_path="./aubo_description/urdf/aubo_i10H_origin.urdf",
        base_link="base_link",
        tip_link="wrist3_Link",
        joint_prefix=None  # AUBO使用原始关节名
    )
    aubo.print_joint_info()
    
    # 获取关节限位
    lower, upper = aubo.get_joint_limits_deg()
    print(f"关节下限: {lower}")
    print(f"关节上限: {upper}")
    
    # === FR3 示例 ===
    print("\n" + "="*60)
    print("加载 FR3")
    print("="*60)
    
    fr3 = UnifiedRobotModel(
        urdf_path="./franka_description/fr3.urdf",
        base_link="base",
        tip_link="fr3_link8",
        joint_prefix="fr3_joint" 
    )
    fr3.print_joint_info()
    
    # 获取关节限位
    lower, upper = fr3.get_joint_limits_deg()
    print(f"关节下限: {lower}")
    print(f"关节上限: {upper}")
    
    # 验证关节名称
    print(f"\nFR3关节名称: {fr3.get_joint_names()}")
