# 辉羲 R1 原生推理插件

`omo-huixi-r1` 是独立的 Apache-2.0 插件。OMO 主包不含此插件、厂商 SDK、系统库或模型。BotLab 项目只负责携带原始 ONNX、预编译 REF、清单和验证样本。请只加载可信来源的 REF。

## 源码和依赖

本插件沿用 [RhinoForge 的 REF 适配流程](https://github.com/HUIXI-AI/RhinoForge/blob/12019de1ffce72973c0155cc9193f104812e6bba/python/rpu_backend/adapters/wevisone_vl/pixel_ref.py)和[基准测试方法](https://github.com/HUIXI-AI/RhinoForge/blob/12019de1ffce72973c0155cc9193f104812e6bba/examples/wevisone_vl/benchmark_ref.py)。具体版本和改动在 `NOTICE` 中。Python 适配层按实际张量名称和形状绑定输入输出，去除了上游的图像尺寸和后处理逻辑。原生桥接代码在 `bridge.cpp`，通过板上公开的系统接口调用 RhinoRT 和 HxIL。无需 `py_rrt_engine`、其他 runner 或私有源码。

编译需要 R1 的 Linux aarch64 环境、g++（C++17）、Python 3、wheel 以及板上已有的 RhinoRT 和 HxIL 头文件与动态库。运行依赖板上匹配的驱动、`/dev/rpu`、系统动态库及 Python 环境中的 NumPy。请勿将系统库、厂商头文件或设备模型复制进插件。

## 构建与安装

在 R1 上进入本目录运行构建。使用运行 OMO 控制器的 Python 环境安装 wheel。构建脚本只使用本地文件，生成的 wheel 中包含 Python、C++ 源码和由它们构建的可执行文件。

```bash
python3 build.py
python -m pip install --no-index --no-deps dist/omo_huixi_r1-0.1.0-py3-none-linux_aarch64.whl
python -c 'from omo_huixi_r1 import create_backend; print(create_backend().describe())'
```

由板卡安装器管理的环境可选择离线打包。将构建好的插件 wheel 传到打包机，在支持此插件的 OMO 源码根目录运行以下命令。把平台参数换成目标板的架构、Python 和 glibc 版本，`OMO_REVISION` 需指向打包机可获取且支持此插件的版本。

```bash
python3 scripts/install_board.py --pack omo-r1.tar --platform aarch64-3.12.16-2.35 \
  --revision "$OMO_REVISION" --accelerator huixi \
  --plugin-wheel ./omo_huixi_r1-0.1.0-py3-none-linux_aarch64.whl
```

显式选择此选项才会把独立插件 wheel 放进升级包的 `wheels/`。插件随对应的 OMO 版本安装和回退。安装检验不初始化 RPU。端口、运行库兼容性、输出精度和推理速度由目标板在验证项目时检查。

## 运行边界

每个打开的 REF 使用一个常驻子进程。进程通过私有 Unix socket 传输按模型顺序排列的 float32 张量，互不共享 RhinoRT 上下文。由操作系统文件锁协调使用同一锁的控制器。进程隔离不能代替对模型来源的检查。

仅支持与板上 RhinoRT REF 版本一致、单函数、具名静态连续的 float32 端口。多输入输出按名称匹配，维数为 1 至 8。启动前检查模型和环境，已选定的推理会话遇到超时、非有限输出或子进程退出时直接报错。项目打包见 OMO 的《控制器模型加速》。
