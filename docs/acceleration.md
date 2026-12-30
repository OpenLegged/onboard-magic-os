# 控制器模型加速

**OMO 先识别板卡，再为每个模型选择推理后端。** 项目继续声明原始 ONNX。OMO 根据设备树和板卡信息识别 Rockchip、辉羲 R1 或 RDK。只有这些板卡均未匹配时才检测 NVIDIA Jetson 或独显。未识别到支持的硬件时使用 ONNX Runtime CPU。

自动选择时，OMO 对照 CPU 输出，比较通过验证的后端与 CPU 的推理耗时中位数。只有更快的后端才会启用。同一项目里的不同模型可以分别使用加速器和 CPU。[手动指定产物或提供程序](#选择或关闭)会关闭自动选择。

| 板卡 | 默认行为 |
| --- | --- |
| Rockchip RK3588 / RK3576 / RK356x | 部署后自动转换为 FP16 RKNN，按 ONNX 内容缓存在 `~/.omo/accelerators`。同一模型只转换一次，RK3588 上每个约需 6 秒 |
| D-Robotics RDK X5 / S100 | 支持[随项目部署预编译模型](#随项目部署-bpu-模型)。板端按芯片匹配、验证并缓存，也可使用管理员已验证的产物。板端不编译 ONNX |
| 辉羲 R1 | [随项目部署预编译 REF](#随项目部署辉羲-r1-rpu-模型)，由独立插件调用板上已有的 RhinoRT 和 HxIL。板端不编译 ONNX |
| NVIDIA Jetson 或独显 | 对原始 ONNX 逐个比较 CPU、CUDA 和 TensorRT，缓存[验证和测速结果](#nvidia-自动选择) |
| 其他设备 | 使用 ONNX Runtime CPU |

- **无法加速时**　准备阶段会排除不支持模型形状、转换失败或对照不通过的后端。当前板卡没有可用的加速后端时使用 CPU。运行日志按模型列出结果，例如 `omo: assets/models/policy.onnx: NPU` 或 `CPU (原因)`。已选后端加载或推理失败时，控制器停止并报错。
- **自动对照的范围**　随包 BPU 和 RPU 使用项目提供的验证样本，RKNN 和 NVIDIA 使用固定种子的 16 组随机输入。余弦相似度至少为 0.99，相对 L2 误差至多为 0.10。仍需进行闭环仿真与真机验收。
- **真机启动**　只读取已有结果，跳过转换、验证和测速。尚未准备好的模型本次使用 CPU。可先运行一次网页 HIL。
- **小模型**　1.5 MB 左右的策略网络在 RK3588 的 NPU 上每次约 0.3 ms，与小核 CPU 相当。模型越大，NPU 的优势越明显。
- **RKNN 转换工具**　由 `install_board.py` 装入 `~/.omo/npu`，约占 1 GB：首次安装经 SSH 传入；板卡不联网时，网页上传的升级包带上 `--accelerator rknn` 也会一并装入或更新，见[升级与回退](install-release.md#由板卡安装器管理的服务)。驱动已加载但推理失败时，控制器会报错，不会改用 CPU 重试。
- **启动时准备**　服务启动后在后台编译控制图的执行循环（每次安装一次，RK3588 上约 20 到 45 秒），再准备已部署项目当前版本的模型。仿真启动等待执行循环和模型准备，合计最多 80 秒。真机启动不等待。循环没有编译好时不启动控制器，直接说明原因（仍在编译，或编译失败的报错）。
- **自选 CPU 核心**　服务默认绑在小核上，控制器默认优先大核。可用 `taskset` 限定服务启动时允许的 CPU 范围。单个项目可通过 [`inference.cpu_affinity`](sim2real.md#板端控制器选核) 为 HIL 控制器和真机策略计算进程显式选择大核或小核。

## NVIDIA 自动选择

在 OMO 控制器使用的 Python 环境中安装与板卡驱动匹配的 ONNX Runtime。运行 `python -c "import onnxruntime as ort; print(ort.get_available_providers())"` 查看已注册的提供程序。只要有 `CUDAExecutionProvider` 或 `TensorrtExecutionProvider` 之一就可以参加测试。OMO 不会自动安装或更换驱动。只有 CPU 版运行库时，日志会说明原因。

部署和服务启动时，OMO 在独立进程里准备模型。也可以在板上运行 `omo sim ./project --seconds 2`。独立的 `omo wire host` 和 `omo ros host` 使用相同的准备流程。

项目中显式声明了 `Model(..., provider="wasm")` 或 `provider="webgpu"` 的模型沿用 SDK 的 CPU 或 CUDA 选择。自动选择按 ONNX 内容匹配，同一项目中内容完全相同的模型共用一份判断。板端显式指定的提供程序优先。

1. 对于使用内嵌权重、固定形状和 float32 输入输出的 ONNX，先用 CPU 运行，再逐一检查可用的 GPU 后端。每个后端必须实际注册为会话的第一提供程序，并且 16 组输入的每个输出都通过精度检查。
2. 对照和测速都使用控制器的绑定缓冲区。每个后端预热 3 次，取随后 9 次调用的耗时中位数。CPU 与 GPU 同速时保留 CPU，两个 GPU 后端同速且都快于 CPU 时选 CUDA。TensorRT 允许 FP16，须生成可复用的引擎。构建超时仍保留已验证且更快的 CUDA 结果。
3. 选择结果保存在 `~/.omo/accelerators/nvidia/<环境摘要>/<ONNX 的 SHA-256>/verified.json`。更换模型、可见设备、驱动版本、运行库版本或推理线程配置时会重新匹配。需要重新测速时，先停止控制器和服务，移走对应模型的缓存目录，再启动仿真。

例如，`omo: assets/policy.onnx: GPU CUDA (CPU 1.200 ms, CUDA 0.480 ms, TensorRT 0.650 ms)` 表示这次选择了 CUDA。启动后以 `omo-inference` 中的实际会话为准。提供程序的优先顺序不代表每个算子都在同一硬件上执行。已选中的后端加载或推理失败时控制器会报错，运行中不会切换后端重试。

## 随项目部署 BPU 模型

在 BotLab 中继续使用 `Model("assets/models/policy.onnx")`。电脑和目标板都需要支持随包验证的 OMO，板端控制器的 Python 环境还要能导入 `from hbm_runtime import HB_HBMRuntime`。只部署来自可信来源的模型。板型按[地瓜的设备标识](https://github.com/D-Robotics/rdk_model_zoo/blob/main/docs/release/platforms.json)区分，S100P 和 S600 不使用 S100 的产物。

**已有预编译文件时**，在项目根目录按实际板型执行下面一条命令。也可以分别执行两条，让同一个项目支持两块板。命令从原始 ONNX 读取输入输出信息，复制二进制和样本，生成 `manifest.json`，不会调用编译器或替换非空目录。

```bash
omo accelerate bundle assets/models/policy.onnx --artifact ../build/policy.bin \
  --samples ../build/validation.npz --out assets/models/accelerators/rdk-x5

omo accelerate bundle assets/models/policy.onnx --artifact ../build/policy.hbm \
  --samples ../build/validation.npz --out assets/models/accelerators/rdk-s100
```

```text
assets/models/
├── policy.onnx
└── accelerators/
    ├── rdk-x5/
    │   ├── model.bin
    │   ├── manifest.json
    │   └── validation.npz
    └── rdk-s100/
        ├── model.hbm
        ├── manifest.json
        └── validation.npz
```

多个模型可在板型下再分一层，例如把 `--out` 分别设为 `assets/models/accelerators/rdk-x5/actor` 和 `assets/models/accelerators/rdk-x5/encoder`。名称只用于整理文件。OMO 按原始 ONNX 的 SHA-256 匹配。同一板型下相同 ONNX 只放一份，重复匹配时该模型使用 CPU。

**只有 ONNX 时**，先在电脑上按[编译步骤](#1-在编译机准备产物)运行 `omo accelerate prepare`。把输出的 `model.bin` 或 `model.hbm`、`manifest.json` 以及独立的 `validation.npz` 放进对应目录即可。校准数据不用随包上传。验证样本应覆盖真实观测范围，按输入名保存为 float32 数组，首维为样本数。例如 `obs` 的形状为 `[1,384]`，则样本形状为 `[N,1,384]`。NPZ 文件及解压后总量均不超过 256 MiB。

**首次部署**，在 BotLab 打开整个项目文件夹或包含这些文件的 `.botlab.zip`，部署并运行一次网页 HIL。选中项目版本后，OMO 在后台启动独立进程，将板上 BPU 的输出与 CPU ONNX 对照。通过后用首组验证样本比较推理耗时中位数。CPU 更快或两者相同时继续用 CPU，保留验证结果，后续启动不重复测速。也可在目标板上运行 `omo sim ./project --seconds 2`。查看运行日志的 `omo-inference`，确认实际使用 `HB_HBMRuntime`。板型未知、文件不匹配、缺少依赖或验证失败时，该模型使用 CPU，日志列出原因。真机启动只读已有结果，不等待验证。

OMO 忽略项目里的 `verified.json`。板端只把通过验证的产物、清单和本机验证记录保存到 `~/.omo/accelerators/bpu/packaged/<板型>/<摘要>/`。更改 ONNX、二进制或样本后需更新对应文件和清单，重新部署验证。没有携带相应文件的项目不会使用这份缓存。更换驱动或运行库后，可在停止服务后移走对应缓存并重新运行 HIL。管理员预先验证且测速推荐加速的 `~/.omo/accelerators/bpu/<ONNX 的 SHA-256>/` 对同一 ONNX 优先，显式设置的加速目录或推理后端仍优先于自动选择。

## 随项目部署辉羲 R1 RPU 模型

控制器仍然使用 `Model("assets/models/policy.onnx")`。先在 R1 的控制器环境单独安装基于 [RhinoForge](https://github.com/HUIXI-AI/RhinoForge) 的 `omo-huixi-r1` 插件。见[插件源码和构建步骤](../plugins/huixi-r1/README.md)。OMO 主包不含插件、SDK、运行库或模型，插件仅动态调用板上已有的系统库。请只用来源可信且与板上 RhinoRT 版本匹配的 REF。

在电脑上准备同一策略的 ONNX、预编译 REF 和验证样本。REF 只支持单函数，具名输入和输出需与 ONNX 一一对应，形状静态、内存连续、数据类型为 float32。模型内部精度由编译方决定。样本使用与 BPU 相同的 NPZ 约定。比如 ONNX 输入 `obs` 为 `[1, 669]`，则保存 `obs` 为 `[N, 1, 669]` 的 float32 数组。应包含具有代表性的真实观测。

```bash
omo accelerate bundle assets/models/policy.onnx --artifact ../build/policy.ref \
  --samples ../build/validation.npz --out assets/models/accelerators/huixi-r1
```

保留 ONNX 和输出目录内的 `model.ref`、`manifest.json`、`validation.npz`。多模型可在 `huixi-r1/` 下按模型各建一个目录。整个项目可通过 BotLab 文件夹或 ZIP 部署。同一项目可同时携带其他板型的模型。R1 由设备树完整标识 `hx,r1` 或 `huixi,r1` 匹配。

首次部署后运行一次 HIL 或板端仿真。OMO 在独立进程逐样本、逐输出对照 CPU ONNX，要求最差余弦相似度至少 0.99、最大相对 L2 误差至多 0.10。使用首组输入预热 3 次，测量 9 次，记录中位数、P95 和最大绝对误差。只有通过精度检查且 RPU 中位耗时更短才选择 `HuixiRhinoRT`。RPU 耗时包含进程通信。验证失败、缺少插件或当前环境无可用缓存时，真机启动使用 CPU。已选定的推理会话发生故障会直接报错。

板端缓存目录为 `~/.omo/accelerators/huixi/packaged/huixi-r1/<摘要>/`。缓存匹配 ONNX、REF、样本和端口信息，并检查内核版本、驱动版本、系统库及插件内容。更换后需重新验证。验证通过但 CPU 更快时也缓存测速结论。OMO 忽略项目提供的 `verified.json`。未随项目携带对应 REF 时，不会从此目录自动选用它。真机启动只读已有结果，不启动验证。

## 选择或关闭

| 目的 | 设置 |
| --- | --- |
| 自动选择 NPU、BPU、RPU、GPU 或 CPU | 不作任何设置，或设置 `OMO_ORT_PROVIDER=auto`。指定其他提供程序会关闭自动选择 |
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

RDK 示例的镜像名需替换为实际镜像。S100 的 `march` 改成目标工具链支持的 `nash-e`。输出目录包括编译后的模型和 `manifest.json`。同一目录仅复用模型、后端、精度、编译参数和校准文件均一致的结果。更换工具链版本时使用新目录重新编译。随包部署时按[项目目录约定](#随项目部署-bpu-模型)放置产物。手动部署时，把整个目录、原始 ONNX 和独立的验证样本复制到目标板。手动部署的加速目录由设备管理员维护，放在项目、上传目录和临时运行目录之外，只使用可信的工具链和产物。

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

需要使用自己准备的产物（如 INT8 或指定 NPU 核心）时，按以下方式指定。指定后不再自动加速其他模型。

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

OMO 内置 `rknn`、`bpu`、`cuda`、`tensorrt`、`openvino`、`qnn`、`cann` 和 `huixi` 后端。只有本文开头列出的硬件参与自动选择。

第三方推理后端注册到 `botlab.inference.backends`，提供 `describe` 和 `open`。旧版 `botlab.hil.backends` 入口仍可用。若需要编译器，用相同的名字注册到 `botlab.hil.compilers`，在编译机生成一个二进制文件并返回 `CompiledArtifact`。插件需要保持原 ONNX 端口的名称和形状。插件只从本机安装的 Python 包加载，网关不接收插件路径或编译命令。
