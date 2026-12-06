# Dummy V2 + 双 K230 模仿学习（ACT）零基础实战与云端训练指南

本文面向第一次做机械臂模仿学习训练：从**本地双视角采集演示数据**，到**上传云端 GPU 训练 ACT 策略**，再到**下载模型回本地真机安全闭环运行**，全流程一步到位。

---

## 一、硬件与双相机命名总览

所有脚本均按 USB 序列号自动识别设备（不怕 Windows 重新分配 COM 号）：

| 设备 | 代号 / 通道 | 作用 |
| --- | --- | --- |
| **全局俯视 K230** | `cam_top`（USB OTG `COM15` + 控制台 `COM10`） | 俯瞰整个桌面工作区，640×480 @ 15 FPS（带自动重连与 3.5 s 冻结看门狗） |
| **腕部特写 K230** | `cam_wrist`（Wi-Fi TCP `8088` + 串口 `COM11`） | 夹爪指尖特写（640×480 @ ~10 FPS **全非阻塞零分配**走 Wi-Fi），串口 `COM11` 专供 50 Hz 遥操作控制 |
| **Star Arm 102-LD** | `leader_arm`（CH340 `COM17`） | 主动遥操作臂（6 关节 + 夹爪手柄，60 Hz Windows 1 ms 定时采集） |
| **Dummy V2 从动臂** | 经 `cam_wrist` USB Host 挂载 | 实际执行臂，临界阻尼轨迹规划 + 精确离桌包络 + CAN 错峰加速度加固 + 300 ms 看门狗 |

> **隐私安全**：Wi-Fi 密码保存在 `K230_Dummy_USB/calibration_data/imitation/local_wifi.json`，已加入 `.gitignore`，不会被提交到 GitHub。

---

## 二、第 1 步：本地双视角采集高质量演示数据

### 1. 先安全演练一遍（不动真机）
在仓库目录 `K230_Dummy_USB` 下运行（运行前请先关闭 `DummyK230Studio`，避免占用 `COM11`）：

```powershell
cd "c:\Users\liaoliusheng\Desktop\Dummy project\K230_Dummy_USB"
python tools/imitation/record.py --task pick_blue_cube
```

打开浏览器访问 http://127.0.0.1:8766/ ，确认：
- 左边 `cam_top`、右边 `cam_wrist` 均流畅显示 13–15 FPS；
- 拖动 102-LD 主动臂时，底部「目标动作」数字实时跟随变化。

### 2. 开启真机双视角遥操作录制（V2 推荐采 50～60 条高质量演示）

```powershell
$env:PYTHONPATH='K230_Dummy_USB\.venv-workbench\Lib\site-packages'
python K230_Dummy_USB/tools/imitation/record.py --task pick_cube_v2_dual --cameras cam_top,cam_wrist --execute I_UNDERSTAND_MOTION
```

操作流程（网页按钮或按快捷键）：
1. 等待左上角状态变为 **「真机跟随: 真机：跟随中」**，并确认左右两路相机帧率正常、顶部无红条冻结报警；
2. 放好目标方块（如 V2 只抓红块、开局保持空盘），点击 **「开始录制 (R)」**（或按 `R` 键）；
3. 用 102-LD 平稳完成一次「直线接近 → 腕部对准下探 → 合爪 → 抬起 → 放进托盘并完全张爪 → 回观察位」；
4. 完成后立刻点击 **「结束并保存 (S)」**（若中途绕路、手入镜、掉块或没落盘，点 **「丢弃本条 (D)」** 绝不存脏数据！）；
5. 全部录完点击 **「打包上传 ZIP」**，会自动把数据集与最新 `act_model.py / dataset_io.py / train_act.py` 一并打包为单个 `.zip`。

### 新手采数据 5 条黄金法则（直接决定成功率！）
1. **第一关先做小范围泛化**：比如蓝色方块只放在标定板中央 `12 cm × 12 cm` 区域内、每次挪动 2–4 cm，先用 30–40 条验证闭环，成功后随时追加数据扩范围；
2. **节奏干脆、别长时间发呆**：每条控制在 `8～15 秒`，不要录进去大段静止不动的空帧；
3. **只保存成功的演示**：夹歪了、掉了、磕到了立刻点「丢弃」，50 条干净数据远胜 100 条夹杂失误的数据；
4. **动作风格保持一致**：比如每次都从上方垂直下探再合爪，不要一半从左边绕、一半从右边绕；
5. **相机别碰歪、灯光别剧烈变化**：采集与后续测试保持同样的桌面照明和 `cam_top` 支架位置。

---

## 三、第 2 步：上传云端 GPU 训练 ACT（第一次训练保姆级指引）

你需要上传到云端的只有 **4 个东西**：
- `K230_Dummy_USB/tools/imitation/act_model.py`
- `K230_Dummy_USB/tools/imitation/dataset_io.py`
- `K230_Dummy_USB/tools/imitation/train_act.py`
- `K230_Dummy_USB/datasets/pick_blue_cube.zip`

### 推荐方案 A：AutoDL（国内最快，最推荐新手，全程约 10–15 分钟，花费 < 1 元）
1. 注册/登录 [AutoDL](https://www.autodl.com/)，充值 5–10 元即可；
2. 点击 **租用新实例** → 选一张 **RTX 4090 / RTX 3090 / RTX 4090D**（按量计费 ~1.5–2 元/小时）→ 镜像选 **PyTorch 2.1+ / Python 3.10+ / CUDA 11.8+**；
3. 开机后点击 **JupyterLab**，进入 `/root/autodl-tmp/`（数据盘空间大），新建文件夹 `dummy_act/`，把上面 3 个 `.py` 文件和 `pick_blue_cube.zip` 直接拖拽上传进去；
4. 在 JupyterLab 打开 **Terminal（终端）**，依次执行：

```bash
cd /root/autodl-tmp/dummy_act
unzip -q pick_cube_v2_dual.zip   # 已自动内置最新 act_model.py / dataset_io.py / train_act.py

# 检查 GPU 是否可用
python -c "import torch; print(torch.cuda.is_available(), torch.cuda.get_device_name(0))"

# 正式启动 ACT V2 高精度双视角训练（默认 192×256 + layer3 + 2D-PE + obs_next + 无 RandomAffine + RAM 缓存）
python train_act.py \
  --data_dir ./pick_cube_v2_dual \
  --out_dir ./runs/pick_cube_v2_dual \
  --epochs 200 \
  --batch_size 32 \
  --num_workers 4
# 若需要支持“托盘内已有方块时的连续抓取”，额外追加 --tray_aug 即可
```

> 若网络下载 ImageNet ResNet18 权重慢，可在运行前加国内镜像环境变量：`export HF_ENDPOINT=https://hf-mirror.com`，或 AutoDL 开启学术加速 `source /etc/network_turbo`。

### 备选方案 B：Google Colab（免费 T4 GPU，无需花钱，约 25–40 分钟）
1. 把上述 3 个 `.py` 文件和 `pick_blue_cube.zip` 上传到 Google Drive 的 `MyDrive/dummy_act/`；
2. 打开 Colab 新建 Notebook → 菜单 **代码执行程序 → 更改运行时类型 → T4 GPU**；
3. 在 Cell 中运行：

```python
from google.colab import drive
drive.mount('/content/drive')

!mkdir -p /content/work
!cp /content/drive/MyDrive/dummy_act/*.py /content/work/
!unzip -q /content/drive/MyDrive/dummy_act/pick_blue_cube.zip -d /content/work/

!python /content/work/train_act.py \
  --data_dir /content/work/pick_blue_cube \
  --out_dir /content/drive/MyDrive/dummy_act/runs/pick_blue_cube \
  --epochs 300 \
  --batch_size 32 \
  --num_workers 2
```

---

## 四、第 3 步：新手怎么看训练曲线判断“训好了没”？

训练过程每 10 个 epoch（以及刷新最佳验证集时）都会打印一行日志：
```
[Epoch 120/300] train_l1=0.0680 kl=0.0150 | val_l1(z=0)=0.1120 | elapsed=210s ★ NEW BEST
```

- **`train_l1`**：训练集归一化后的动作平均绝对误差（L1）。正常会从 `~0.8` 稳步降到 **`0.04～0.08`**；
- **`val_l1(z=0)`（最关键指标！）**：在没见过的验证 episode 上按真机推理方式（`z=0`）测得的 L1 误差，脚本会自动把 `val_l1` 最低的那一轮保存为 **`best.pt`**；
  - `< 0.15`：通常已经能在真机上稳稳完成动作；
  - `0.15～0.25`：大方向对，但落点可能偏 1–2 cm（建议多补 20 条演示或继续训到 400 epoch）；
  - `> 0.35` 且不再下降：常见原因是演示数据太少（< 20 条）、物体范围太大、或采集时有脏轨迹/双相机时间戳不同步。
- **`kl`**：CVAE 隐空间散度，正常会保持在 `0.005～0.05` 之间。

训练结束后，下载云端的 **`runs/pick_blue_cube/best.pt`** 到本地 `K230_Dummy_USB/runs/pick_blue_cube/best.pt`（大小约 ~100 MB），然后**别忘了在 AutoDL 关机释放实例**以免继续扣费！

---

## 五、第 4 步：本地真机闭环部署（先空跑、再慢速真跑）

本地 Windows 已装有 PyTorch CPU，直接加载 `best.pt` 推理（单次前向约 30–60 ms，配合 Temporal Ensembling 跑 10–15 Hz 非常稳）。

### 1. 先空跑验证（不动真机，确认加载权重、双相机取图和推理耗时）
```powershell
python tools/imitation/eval_policy.py --checkpoint runs/pick_blue_cube/best.pt
```
观察终端输出的 `infer=XXms` 和 `目标=[j1..j6] 爪=X.XX` 是否平稳合理。

### 2. 真机闭环执行（全程带板端离桌下限、碰撞包络、限速与急停）
```powershell
$env:PYTHONPATH='K230_Dummy_USB\.venv-workbench\Lib\site-packages'
python K230_Dummy_USB/tools/imitation/eval_policy.py `
  --checkpoint K230_Dummy_USB/runs/pick_cube_v2_dual/best.pt `
  --execute I_UNDERSTAND_MOTION
```
- 自动从 checkpoint 读取单/双视角配置与 V1/V2 架构（本地 CPU 双视角实测 `44.5 ms/step` 稳跑 15 Hz）；
- 默认已配置实测最稳基线（`--max-speed 25 --max-acc 100 --min-height-mm 15 --grip-hw-gain 1.0`）；如需增强托盘放爪开度，可追加 `--grip-hw-gain 1.6`（带阶段门控，仅在夹紧搬运后的放盘阶段生效，绝不干扰抓取闭合）；
- **随时按 `Ctrl-C`** 即可平稳减速并安全回起始观察位。

---

## 六、后续进阶路线：从模仿学习走向强化学习（RL）

当你跑通第一个 ACT 抓取闭环后，下一步无缝切入强化学习有两条最实用的路：
1. **真机残差 RL / HIL-SERL（推荐）**：以训好的 ACT 策略作为先验，用 `cam_top` 单张 AprilTag PnP 快速算出桌面方块与目标区的真实毫米距离作为稀疏/稠密 Reward，在真机上微调成功率从 70% 冲到 98%；
2. **MuJoCo Sim2Real RL**：利用仓库里已导出带惯量的 `urdf/dummy_v2_k230.urdf`（含 MuJoCo 编译选项）+ `cam_top` 单图 PnP 外参，在仿真中大规模训练 PPO/SAC，再用视觉域随机化迁回真机。
