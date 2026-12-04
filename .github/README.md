# 343 抓取与任务流程

本分支取自 2026 年 12 月 4 日 343 机器人正式使用的功能包，包含抓放、两种识别流程、桌面清理、停靠链交接、动作与多桌任务编排，以及对应的回归测试。本次同步涵盖双臂清理与依次投放、余物返桌选点、单臂恢复、投放纠偏和机器人端作业状态上报。

## 恢复到 343 配套工作区

1. 将分支检出到 `ros2_ws/src/autolife_shelf_grasp_306`。从包根目录执行 `git lfs pull`，获取随版本管理的五个视觉和语音权重。
2. 使用 Qwen + SAM 时执行 `python3 models/qwen3-vl-4b/restore_weights.py`。它从 Qwen 官方固定版本下载两个 GGUF 文件，核对字节数和 SHA-256 后写入模型目录。已匹配的文件会直接复用。Linux x86_64 的 llama.cpp 运行文件随分支提供，现场构建版本为 12887（e89795bf7）。
3. 在已有机器上沿用现场配置和示教库。恢复到空目录时，从单独保存的现场备份（例如 `343-local-settings-and-actions.tgz`）解开 `config/`、`data/`，其中含 343 夹爪标定、保存的动作、纠偏参考和任务。压缩包的 `deployment/343/` 附有原工作区入口及环境脚本。覆盖已有示教库前应先备份。
4. 使用已有 343 配套工作区的 `ros2_ws/bin/grasp` 启动。原厂驱动、机器人环境、控制中心和导航服务由工作区提供。

[功能包说明](../README.md) · [Qwen 官方模型版本](https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct-GGUF/tree/1cd86afb9a95c410a6038ab3b40d8b578c892266)
