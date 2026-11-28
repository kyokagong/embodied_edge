# 知识维护约定

以下为用户明确要求：不提交Git；不再使用superpowers；迭代必须继承上一版已验证行为；过时文档从当前docs入口移除；保持原始历史可追溯。

每条运行结论注明证据范围：源代码事实、软件测试、只读真机观测、真实动作验收分别记录。模型加载/预热不等于已执行动作；历史模型成功不等于新模型成功。未知项只能写为未知，不允许为使门通过而写成verified。

增加执行限制属于行为变更，不能混在目录迁移、模块化或升级模型中。改动前核对[a891b86基线](q1/verified-baseline.md)及历史profile/真实日志，继承软处理、原始动作历史与站姿准备；部署完成须核对SDK实际权限，不以页面按钮状态代替。

当前部署证据放`artifacts/q1/deployment/`，原始真机报告放`artifacts/q1/reports/`，硬件原样配置放`artifacts/q1/training-alignment/`。模型与URDF等资源仍在根`resources/`，不重新创建顶层q1代码工程。

Bumi版本为用户确认的EDU，后续保留高层/低层两种模式；G1及元点小桥不在本轮实施。PICO现有SDK预览与完整真机跟随须分开陈述。当前文档不保留未实施方案为已验证知识。

部署约定：用户要求普通进程，不修改系统systemd。仅授权过一次清理本项目的runtime、policy-runner、console三个unit，2026-11-14已完成并备份；后续部署不再操作它们或厂商服务。部署文件按官方SDK 2.1.6放入`/opt/embodied_edge`、`/home/user/embodied_edge`和`/robot/persist/log/embodied_edge`。旧路径仅作为历史备份，不是继续部署入口。
