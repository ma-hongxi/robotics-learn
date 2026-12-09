# 串联机械臂学习目录（D:\RoboticsLearn）

这里是你学习串联机械臂编程与仿真的专属英文工作目录（避免中文路径导致仿真库报错）。

## 1. 如何在 VS Code 中开始运行

1. 打开桌面或开始菜单中的 **Visual Studio Code**（界面已配置为简体中文）。
2. 点击顶部菜单 **文件 → 打开文件夹**，选择 `D:\RoboticsLearn`。
3. 点击左侧 `01_hello_6dof_arm.py` 文件，确认窗口**右下角**显示的 Python 解释器为 `3.11.x ('robotics': conda)`（已通过 `.vscode/settings.json` 自动绑定）。
4. 点击编辑器右上角的 **▶ 运行 Python 文件**，浏览器会自动弹出一个 **Puma560 六自由度串联机械臂的 3D 实时动画**，同时生成关节角度/角速度曲线图 `puma560_joint_trajectory.png`。

## 2. 常用环境命令速查（在 VS Code 终端里输入）

```powershell
# 激活机器人专用环境
conda activate robotics

# 查看当前已安装的包
pip list

# 以后需要装新库（已配置清华加速源）
pip install 库名
```

## 3. Git 日常 4 条常用命令

```powershell
git status                  # 查看修改了哪些文件
git add .                   # 把修改放进暂存区
git commit -m "说明文字"     # 提交一个版本记录
git push                    # 推送到 GitHub
```

## 4. 环境安装位置备忘（全在 D 盘，不占 C 盘）

- VS Code：`D:\DevTools\VSCode`
- Miniconda：`D:\DevTools\Miniconda3`
- 专用 Python 环境：`D:\DevTools\Miniconda3\envs\robotics`（Python 3.11）
- Conda / pip 缓存：`D:\DevTools\cache\`
