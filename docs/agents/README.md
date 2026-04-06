# 项目 Agent 角色卡

这里把项目里固定的 6 个协作角色单独拆成文件，方便后续直接查阅和复用。

- `Descartes`：电机协议、参数、反馈格式分析
- `Socrates`：STM32 底层固件、CubeMX、`.ioc`
- `Maxwell`：关节控制、MIT/私有协议策略、运动学与步态
- `Planck`：CLion/CMake/OpenOCD/ST-Link、构建和调试链路
- `Mencius`：代码审查、风险识别、技术债预警
- `Zeno`：日志、快照、回退锚点和恢复辅助

这些角色的长期规则仍以根目录 `AGENTS.md` 为准，这里只是把角色说明拆开保存。
