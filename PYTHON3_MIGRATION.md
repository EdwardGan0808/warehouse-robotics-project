# Python 3 迁移说明

本次迁移按“Python 3 系列”处理，实际验证环境是 Windows x64、CPython 3.12.14。
不保证兼容精确的 Python 3.0，依赖清单也不是为 3.0 配置的。
原项目 README 标注 Python 2.7，并非 Python 2.4。

## 安装和运行

在本项目根目录打开 PowerShell，使用已安装的 Python 3.12：

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
cd src
..\.venv\Scripts\python.exe simulator.py
```

按 Q 退出。控制面板入口为 `control.py`。程序依赖相对资源路径，运行时应在 `src` 目录。

无图形短仿真（时间单位为模拟世界中的分钟）：

```powershell
..\.venv\Scripts\python.exe simulator.py -t 0.1
```

在项目根目录运行回归检查：

```powershell
.\.venv\Scripts\python.exe test_python3.py
```

## 改动

- 转换 Python 2 的打印、异常捕获、迭代器和字典视图相关代码。
- 将包内隐式导入改为显式相对导入。
- 自定义 `src/queue.py` 改名为 `src/port_queue.py`，避免遮蔽 Python 3 标准库。相关业务导入已更新。
- 用内置 `set` 和 `collections.deque` 替代旧模块导入，删除未使用且已移除的 `imp` 导入。
- 网格编号使用整数除法；绘制网格时将循环次数转换为整数。
- 优先队列增加入队序号，避免同优先级时比较不可排序的路径对象。
- 修复 multiprocessing Queue 的上下文参数，验证 Windows spawn 子进程写入。
- 更新 cmd2 初始化参数，并兼容 Windows 下的规划器文件路径。
- 保留现有 Protobuf 生成代码，固定 protobuf 3.20.3；直接升级 protobuf 可能导致旧生成代码失效。
- enum 使用 Python 3 标准库，不再安装 enum34。当前源码不导入 networkx、pandas，因此未将它们列为运行依赖。

## 验证范围

已通过全部源码编译、6 项回归测试、默认配置下 6 秒无图形仿真。
回归测试覆盖规划器模块导入、网格索引和遍历、优先队列同优先级路径、Protobuf 字节往返、控制台初始化与补全、Windows 子进程队列、SDL dummy 模式绘图。

未逐一长时间运行所有规划算法，也未人工检查交互窗口的全部操作。
旧 Protobuf 生成代码可能输出弃用提示，不影响上述已验证功能。
