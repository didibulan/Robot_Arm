## 发送宏定义开关
- gravity_alg.c```#define CAN_TRANSMIT_GRAVITY_ALG```
- master_gravity_sampling```#define CAN_TRANSMIT_MASTER_GRAVITY_SAMPLING```
## 文件层级和包含关系
```mermaid
flowchart LR
    root["机械臂架构模块化集成:<br/>采样/重力补偿"]
    root --> APP["APP"]
    root --> ROBOMODULE["ROBOMODULE"]
    root --> COMPONENTS["COMPONENTS"]
    root --> TOOL["TOOL/ASSETS"]

    subgraph APP
        A1["Arm_task.c<br/>Arm_task.h"]
        A2["gravity<br/>master_devices.c<br/>master_devices.h"]
        A3["App_Init.c<br/>App_Init.h"]
        A4["README.md"]
        A5["robot_config.h"]
        A1 --> A2
    end

    subgraph ROBOMODULE
        sampling["sampling<br/>master_gravity_sampling.c<br/>master_gravity_sampling.h"]
        GAFSD["gravity_alg_for_sampling_debug<br/>gravity_alg.c<br/>gravity_alg.h"]
        RJT["robomodule_joint_trajectory<br/>joint_trajectory.c<br/>joint_trajectory.h"]
        Robo["Robotics<br/>Alg_calc.cpp<br/>Alg_calc.h<br/>c_robotics.cpp<br/>c_robotics.h<br/>dev_matrix.h<br/>dev_robotics.cpp<br/>dev_robotics.h"]
        comp["compensation<br/>master_gravity_comp_model.c<br/>master_gravity_comp_model.h<br/>master_gravity_compensation.c<br/>master_gravity_compensation.h"]
    end

    subgraph COMPONENTS
        Ref["Refere<br/>refere_devices.c<br/>refere_devices.h"]
        motor["motor_devices<br/>motor_devices.c<br/>motor_devices.h"]
    end

    subgraph TOOL["TOOL/ASSETS"]
        T1["fit_master_gravity_components.py"]
        T2["mini7_fitted.urdf"]
        T3["mini7_gravity_model.c"]
    end

    A2 --> sampling
    sampling --> GAFSD
    motor --> GAFSD
```
## 机械臂架构模块化集成：采样/重力补偿
| 层级 | 模块名称 | 源码文件 |
| ---- | -------- | -------- |
| APP | Arm_task | Arm_task.c、Arm_task.h |
| APP | gravity | master_devices.c、master_devices.h |
| APP | App_Init | App_Init.c、App_Init.h |
| APP | 配置文档 | README.md、robot_config.h |
| ROBOMODULE | sampling | master_gravity_sampling.c、master_gravity_sampling.h |
| ROBOMODULE | gravity_alg_for_sampling_debug | gravity_alg.c、gravity_alg.h |
| ROBOMODULE | robomodule_joint_trajectory | joint_trajectory.c、joint_trajectory.h |
| ROBOMODULE | Robotics | Alg_calc.cpp、Alg_calc.h、c_robotics.cpp、c_robotics.h、dev_matrix.h、dev_robotics.cpp、dev_robotics.h |
| ROBOMODULE | compensation | master_gravity_comp_model.c、master_gravity_comp_model.h、master_gravity_compensation.c、master_gravity_compensation.h |
| COMPONENTS | Refere | refere_devices.c、refere_devices.h |
| COMPONENTS | motor_devices | motor_devices.c、motor_devices.h |
| TOOL/ASSETS | 拟合工具与模型 | fit_master_gravity_components.py、mini7_fitted.urdf、mini7_gravity_model.c |
## 安全保护机制
