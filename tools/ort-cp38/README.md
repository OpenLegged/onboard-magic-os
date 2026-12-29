# ONNX Runtime 1.19.2+omo.1

这是 Linux ARM64、标准 CPython 3.8 的 CPU 推理包。脚本从 [微软 v1.19.2 源码](https://github.com/microsoft/onnxruntime/tree/v1.19.2) 构建，保留原生 API 版本 1.19.2，在 Python 包元数据中标记本地版本。仅回移 [PR #28344](https://github.com/microsoft/onnxruntime/pull/28344) 中的 ARM 索引检查，不调整线程数量、CPU 枚举或电源模式。

## 从头构建

在原生 ARM64 主机上准备 Docker、Python 3、curl 和 Bash，从仓库根目录执行以下命令。已验证 Docker 虚拟机约 8 GB 内存，内存不足时降低 JOBS。

```sh
WORK_DIR="$HOME/.cache/omo-ort-cp38" JOBS=6 bash tools/ort-cp38/reproduce.sh
```

脚本使用固定摘要的 manylinux 2.28 镜像。源码和依赖下载到 WORK_DIR，每次在新容器中解压编译。默认产物位于 WORK_DIR/dist。CMake 依赖使用源码内的摘要。Eigen 的 GitLab 归档内容与 GitHub 镜像同一提交 e7248b26a1ed53fa030c5c459f7ea095dfd276ac 逐文件一致，脚本固定了重新生成的归档摘要。若下载内容发生变化，先核实来源。

bounds.py 在编译前直接提取打过补丁的数组写入代码，使用带边界断言的 C++ 容器测试容量 4、8 和编号 -1、0、3、4、7。此测试覆盖相关写入逻辑，不能替代部分核心离线设备的模型验证。

## 验收

在单独的 CPython 3.8 环境安装 wheel 和依赖，使用 NumPy 1.24.4，执行以下命令。请在不含模型的目录执行最小测试。

```sh
python -m pip check
python -I -B /path/to/probe.py installed
python -I -c 'import importlib.metadata as m; print(m.version("onnxruntime"))'
```

最后一行应显示 1.19.2+omo.1。onnxruntime.__version__ 和 get_version_string() 仍为 1.19.2。校验制品时使用 SHA-256 和包元数据。不要把本地版本直接放入所有板卡共用的 pip 搜索目录，以免改变选版优先级。

策略对照需要在独立临时目录放置 Go2 Velocity 的 policy.onnx。使用官方 1.18.1 的 Python 运行 probe.py baseline 生成 baseline.npy，再用已安装修复包的 Python 运行 probe.py installed。脚本只调用 CPU 推理，覆盖一组全零和 99 组固定随机输入。可追加输出文件名保存每次推理耗时，单位为微秒。计时前预热 20 次。两次运行使用相同的 NumPy 和线程配置。旧版故障对照应在设置资源限制和超时的子进程内进行。
