# 控制器模型加速

**OMO 按板卡和模型自动选择推理后端。** 项目继续声明原始 ONNX，部署归档、构建 ID、网页协议和控制计划保持不变。控制服务默认绑在小核（如 RK3588 的 A55）上，控制器默认优先大核（如 A76）。

| 板卡 | 默认行为 |
| --- | --- |
| Rockchip RK3588 / RK3576 / RK356x | 部署后自动转换为 FP16 RKNN，与 CPU 结果对照通过后启用，按 ONNX 内容缓存在 `~/.omo/accelerators`。同一模型只转换一次，RK3588 上每个约需 6 秒 |
| D-Robotics RDK | 自动使用 `~/.omo/accelerators/bpu` 中已验证的产物。厂商编译器只能在电脑上运行且需要校准数据，请按下文准备，产物目录以原始 ONNX 的 SHA-256 命名 |
| NVIDIA Jetson 或独显 | 逐个模型比较 CPU、CUDA 和 TensorRT。只有输出通过验证、推理耗时中位数低于 CPU 的 GPU 后端才会自动启用 |
| 其他设备 | 使用 ONNX Runtime CPU |

- **无法加速时**　形状不固定、转换失败或对照不通过的模型使用 CPU。运行日志逐个列出模型使用的硬件，例如 `omo: assets/models/policy.onnx: NPU` 或 `CPU (原因)`。
- **自动对照的范围**　使用固定种子的随机输入，余弦相似度至少为 0.99，相对误差至多为 0.10，不能替代闭环仿真与真机验收。
- **真机启动**　只读取已有结果，跳过转换和测速。还没有可用结果的模型本次使用 CPU，可以先运行一次仿真。
- **小模型**　1.5 MB 左右的策略网络在 RK3588 的 NPU 上每次约 0.3 ms，与小核 CPU 相当。模型越大，NPU 的优势越明显。
- **转换工具**　由 `install_board.py` 装入 `~/.omo/npu`，约占 1 GB：首次安装经 SSH 传入；板卡不联网时，网页上传的升级包带上 `--accelerator rknn` 也会一并装入或更新，见[升级与回退](install-release.md#由板卡安装器管理的服务)。驱动已加载但推理失败时，控制器会报错，不会改用 CPU 重试。
- **启动时准备**　服务启动后在后台编译控制图的执行循环（每次安装一次，RK3588 上约 20 到 45 秒），再准备已部署项目当前版本的模型。仿真启动等待执行循环和模型准备，合计最多 80 秒。真机启动不等待。循环没有编译好时不启动控制器，直接说明原因（仍在编译，或编译失败的报错）。
- **自选 CPU 核心**　可用 `taskset` 限定服务启动时允许的 CPU 范围。控制器在这个范围内默认优先大核；单个项目可通过 [`inference.cpu_affinity`](sim2real.md#板端控制器选核) 为 HIL 控制器和真机策略计算进程显式选择大核或小核。

## NVIDIA 自动选择

在 OMO 控制器使用的 Python 环境中安装与板卡驱动匹配的 ONNX Runtime。运行 `python -c "import onnxruntime as ort; print(ort.get_available_providers())"` 查看已注册的提供程序。只要有 `CUDAExecutionProvider` 或 `TensorrtExecutionProvider` 之一就可以参加测试。OMO 不会自动安装或更换驱动。只有 CPU 版运行库时，日志会说明原因。

部署和服务启动时，OMO 在独立进程里准备模型。也可以在板上运行 `omo sim ./project --seconds 2`。独立的 `omo wire host` 和 `omo ros host` 使用相同的准备流程。

项目中显式声明了 `Model(..., provider="wasm")` 或 `provider="webgpu"` 的模型沿用 SDK 的 CPU 或 CUDA 选择。自动选择按 ONNX 内容匹配，同一项目中内容完全相同的模型共用一份判断。板端显式指定的提供程序优先。

1. 对于使用内嵌权重、固定形状和 float32 输入输出的 ONNX，先用 CPU 运行，再逐一检查可用的 GPU 后端。每个后端必须实际注册为会话的第一提供程序，并且 16 组输入的每个输出都通过精度检查。
2. 对照和测速都使用控制器的绑定缓冲区。每个后端预热 3 次，取随后 9 次调用的耗时中位数。CPU 与 GPU 同速时保留 CPU，两个 GPU 后端同速且都快于 CPU 时选 CUDA。TensorRT 允许 FP16，须生成可复用的引擎。构建超时仍保留已验证且更快的 CUDA 结果。
3. 选择结果保存在 `~/.omo/accelerators/nvidia/<环境摘要>/<ONNX 的 SHA-256>/verified.json`。更换模型、可见设备、驱动版本、运行库版本或推理线程配置时会重新匹配。需要重新测速时，先停止控制器和服务，移走对应模型的缓存目录，再启动仿真。

例如，`omo: assets/policy.onnx: GPU CUDA (CPU 1.200 ms, CUDA 0.480 ms, TensorRT 0.650 ms)` 表示这次选择了 CUDA。启动后以 `omo-inference` 中的实际会话为准。提供程序的优先顺序不代表每个算子都在同一硬件上执行。已选中的后端加载或推理失败时控制器会报错，运行中不会切换后端重试。

## 选择或关闭

| 目的 | 设置 |
| --- | --- |
| 自动使用 NPU、BPU 或 GPU | 不作任何设置，或设置 `OMO_ORT_PROVIDER=auto`。指定其他提供程序会关闭自动选择 |
| 只加速一个模型 | 启动时加 `--accelerator /opt/omo/models/vision`。参数指向下面验证过的目录 |
| 加速多个模型 | 每个目录分别传一次 `--accelerator`，或在服务环境中设置 `OMO_ACCELERATORS=/opt/omo/models/vision:/opt/omo/models/actor` |
| 本次只用 CPU | `--no-accelerators` 忽略环境中的加速目录，关闭可选 CPU 调优，强制 `CPUExecutionProvider` |
| 只优化 CPU 路径 | 显式设置 `OMO_ORT_CPU_OPT=1`。纯 CPU 会话使用顺序执行、禁止线程池空转。静态 FP32 模型可复用已绑定的输入输出缓冲区。动态形状等不适用的模型保留普通 ORT 调用。此选项不改变[板端推理线程数](sim2real.md#板端推理线程数) |

命令行选择适用于 `omo serve`、`omo ros serve`、`omo sim`、`omo wire host` 和 `omo ros host`。命令行覆盖环境变量，只影响本次进程及其控制器。配置目录按原始 ONNX 内容的 SHA-256 匹配，重命名不影响选择。内容相同的模型共用选择，内容变化后须重新准备和验证。未匹配模型沿用普通 ONNX Runtime 路径。同一摘要不能指定两个目录。

## 1. 在编译机准备产物

Rockchip 板卡通常无需执行以下步骤，它们适用于 RDK 和需要自定义编译参数的模型。

安装带 `runtime` 依赖的 OMO。内置编译器支持形状固定、输入输出为 float32、权重内嵌的 ONNX。动态模型可以直接使用普通 ONNX Runtime。如需加速，请先导出固定形状的版本并用同一份文件构建项目。

| 硬件 | 编译机 | 板端 Python 环境 | 产物 |
| --- | --- | --- | --- |
| Rockchip RKNN | rknn-toolkit2 | rknn-toolkit-lite2 和匹配的 librknnrt，须能查询张量元数据；带零拷贝接口（rknn_create_mem / rknn_set_io_mem，`install_board.py` 装的 2.5.0 即是）时输入输出内存绑定时一次绑好 | `.rknn` |
| RDK X5 / S100 | Docker 和匹配目标芯片的 OpenExplorer 工具链镜像 | 提供 `HB_HBMRuntime` 的 hbm_runtime 及对应系统库 | X5 用 `.bin`，S100 用 `.hbm` |

厂商依赖需自行装入对应环境。以下两条命令按目标板选择一条。RKNN 默认 FP16，使用 INT8 时追加 `--quant int8 --calibration calibration.npz`。

```bash
omo accelerate prepare vision.onnx --backend rknn --out vision-rk \
  --options '{"target_platform":"rk3588"}'

omo accelerate prepare vision.onnx --backend bpu --out vision-rdk \
  --calibration calibration.npz \
  --options '{"march":"bayes-e","docker_image":"your-openexplorer-image:version"}'
```

RDK 示例的镜像名需替换为实际镜像。S100 的 `march` 改成目标工具链支持的 `nash-e`。输出目录包括编译后的模型和 `manifest.json`。同一目录仅复用模型、后端、精度、编译参数和校准文件均一致的结果。更换工具链版本时使用新目录重新编译。把整个目录、原始 ONNX 和独立的验证样本复制到目标板。加速目录由设备管理员维护，放在项目、上传目录和临时运行目录之外，只使用可信的工具链和产物。

校准和验证文件都使用 NPZ。每个键是一个 ONNX 输入名，值为有限的 float32 数据。第一维是样本数，余下维度须与模型完全一致。所有输入的样本数须相同。若输入 `obs` 的形状为 `[1,384]`，则 100 个样本应保存为 `[100,1,384]`。使用真实观测，覆盖预计工作范围，验证集和校准集分开。可用 `numpy.savez("validation.npz", obs=observations)` 保存。

## 2. 在目标板对照验证

以下以 RKNN 为例。在部署控制器使用的 Python 环境中执行。验证仅比较模型输出，不启动控制器或连接电机。

```bash
omo accelerate verify vision.onnx --artifact /opt/omo/models/vision-rk \
  --samples validation.npz --options '{"core_mask":0}'
```

BPU 使用对应的产物目录，按需给 `--options` 传入 `'{"bpu_cores":[0],"priority":10}'`。运行参数会随校验结果保存在 `verified.json`。重新选择核心或更换板卡、驱动后应在目标板重新校验。

校验逐样本、逐输出与 CPU ONNX 对照。默认余弦相似度至少为 0.99，且相对 L2 误差至多为 0.10，可用 `--min-cosine` 和 `--max-relative-error` 调整。两个输出均为零时视为相同。检查同时覆盖张量名称、形状和有限值。模型输出对照只能反映提供的样本，不能替代闭环仿真与真机验收。

## 3. 指定产物

默认行为已自动启用加速。需要使用自己准备的产物（如 INT8 或指定 NPU 核心）时，按以下方式指定。指定后不再自动加速其他模型。

```bash
omo sim ./project --seconds 2 --accelerator /opt/omo/models/vision-rk
omo sim ./project --seconds 2 --no-accelerators
```

前台服务沿用原来的连接参数，按需追加 `--accelerator /opt/omo/models/vision-rk`。自管 systemd 服务可在服务单元中设置以下内容。安装器托管的 `omo-hil-controller.service` 供 SSH 和直连共用，连接脚本会拒绝修改过的单元或附加覆盖文件。请在独立的前台服务或板端任务中测试加速配置。

```ini
[Service]
Environment="OMO_ACCELERATORS=/opt/omo/models/vision-rk"
```

停止控制会话后重启服务，使新配置生效。删除该设置并重启即可取消选择。无需改动连接凭据。运行中不会自动切换硬件。

设备状态及运行记录中的 `runtime.model_backends` 按模型摘要列出已验证的加速选择。运行日志中的 `omo-inference` 显示实际加载的后端和精度。RKNN 模型的输入输出内存在控制器绑定时由 `rknn_create_mem` 分配、`rknn_set_io_mem` 绑定一次，每拍只写输入和 `rknn_run`；输入按 NPU 的原生类型和布局写入（fp16、NCHW、NHWC、5 维 NC1HWC2），输出由 NPU 直接转成 float32。绑定时用真实模型做一次与普通调用（`rknn_inputs_set` / `rknn_outputs_get`）的逐值对照：库没有零拷贝接口、内存绑不上或对照不一致时，该模型改用普通 NPU 调用，运行日志以 `omo-rknn:` 开头写明原因。用 `calls` 和 `inference_ms` 对照开启前后的控制器耗时。若已匹配的加速产物损坏、驱动不可用或推理失败，控制器会报错，不会改用 CPU 重试。需要 CPU 时请显式停用。

## 扩展厂商支持

OMO 适配了 [botlab-python #49](https://github.com/OpenLegged/botlab-python/pull/49) 的编译器与后端接口。插件按相同的名字分别注册到 `botlab.hil.compilers` 和 `botlab.hil.backends`。编译器在编译机生成一个二进制文件并返回 `CompiledArtifact`，板端适配器提供 `describe`、`load`、`infer` 和 `close`。插件需要保持原 ONNX 端口的名称和形状。插件只从本机安装的 Python 包加载，网关不接收插件路径或编译命令。
