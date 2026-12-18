# 本地机械模型源文件

将原始装配模型放在 `step/robot.STEP`。原始 CAD 由 Git 管理。Docker 构建使用导出的模型文件。

当前转换脚本所对应的 SHA-256：

```text
a726c412c92a0921116bb8dcd5bd87b85d46945e7781c8d9479bebe6126c39d9
```

运行网页、Gazebo 和 RViz 不需要原始 STEP：仓库保留了描述包中的 URDF/SDF 和 STL 网格。

只有重建机械模型时才需要 STEP，步骤见 [仿真说明](../docs/simulation/README.md) 和 [ros2_control 说明](../docs/simulation/ROS2_CONTROL.md)。STEP 更换后需要重新检查零件编号与关节映射，不能直接沿用旧配置。
