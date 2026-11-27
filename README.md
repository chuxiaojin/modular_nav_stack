# Hybrid A* 移动机器人路径规划算法库

本项目按阶段实现独立的 C++17 Hybrid A* 算法库。目前是 M0 工程准备阶段，`basic_demo` 仅用于验证编译、运行和 CTest。

## 开发环境

- Windows 上安装 VS Code，通过 WSL 扩展连接 Ubuntu 24.04。
- 在 Ubuntu 中使用 GCC、CMake 和 Make 构建。
- VS Code 连接成功时，窗口左下角显示 `WSL: Ubuntu`。打开本项目目录后，CMake Tools 使用 `Ubuntu Debug` 预设。

当前项目目录在 Windows 的 `D:\agentprojects\codex-projects\modular_nav_stack`，在 Ubuntu 中对应 `/mnt/d/agentprojects/codex-projects/modular_nav_stack`。

## 构建和验证

在 VS Code 的 Ubuntu 终端中，从项目根目录运行：

```sh
cmake --preset ubuntu-debug
cmake --build --preset ubuntu-debug
ctest --preset ubuntu-debug
./build/ubuntu-debug/basic_demo
```

后续里程碑将逐步加入地图、车辆模型、碰撞检测和规划器。
