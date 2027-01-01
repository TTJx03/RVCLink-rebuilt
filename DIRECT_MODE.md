# 直连模式（Direct Mode）— 隔离开发，未实机验证

桥接模式（暂时稳定版存档）与云端模式代码/固件均未修改。本目录与
`src/client/direct_mode.py`、`tests/test_direct_mode.py` 为全部新增文件。

## 链路
```
INMP441 (SCK=GPIO4 WS=GPIO5 SD=GPIO6)
  -> ESP32-S3 I2S 采集 48k mono
  -> WiFi UDP 8768 -> 电脑客户端 DirectModeCore
  -> 48k->16k, 按 sample_length 累积成块
  -> 现有 LocalServer + RVCClient 协议 (wire in 16k / out 32k, 不变)
  -> on_audio 32k->48k, 切 480 采样包, 定速 10ms/包
  -> WiFi UDP 8766 -> ESP32 环形缓冲 (桥接版原样, 无微丢)
  -> USB UAC 麦克风 -> 手机
```

## 协议（双向同桥接包格式）
- 包：4 字节小端序号 + 480 个 int16 mono @48k = 964 字节 = 10ms
- 上行（原声）：ESP32 -> PC UDP **8768**
- 下行（变声后）：PC -> ESP32 UDP **8766**（与桥接相同端口/格式，
  但桥接与直连固件不会同时刷在一块板上，不冲突）
- 自动发现：ESP32 每 2 秒广播 `RVCDIRECT <ip>` 到 UDP 8767。
  桥接是 `RVCBRIDGE`，前缀不同，两模式不会互相误连；
  客户端 `parse_discovery` 明确忽略 `RVCBRIDGE`。
- 汇合（rendezvous）：ESP32 开机时不知道电脑 IP。电脑得知 ESP32
  地址后（自动发现或手动填）先发 4 字节 hello `RVCH` 到
  ESP32:8766，固件记下电脑 IP，上行发往 `<电脑IP>:8768`；
  下行音频包也会刷新这个记录。hello 不进音频缓冲。
  上行音频到达前，客户端在每次收到发现广播时重发 hello。

## 客户端核心 `src/client/direct_mode.py`（无 UI）
- `DirectModeCore(rvc_client, esp32_ip="", sample_length=0.26)`
- 调用方负责：启动 LocalServer、连接 RVCClient、选模型/参数/咬字，
  并把 `rvc_client.on_audio = core.on_audio`。核心只做传输+重采样。
- 上行丢包：按序号计 lost/dup，缺口在 16k 域补静音（不压缩时间）；
  序号大跳变（>100）视为 ESP32 重启并重新同步。
- 下行：队列上限 100 包（1 秒），超限丢最旧，防陈旧音频堆积。
- `core.stats`：upstream_rx/lost/dup、rvc_blocks_sent、
  downstream_tx/queued、hello_sent、esp32_ip、error。
- 重采样为纯 Python（无 numpy 依赖）：48k->16k 三抽一平均，
  32k->48k 线性插值。音质未经实机评估，后续可换 soxr。

## 固件 `esp32-direct-fw/`
- 底座：桥接暂时稳定版 `esp32-bridge-fw-quality.zip` 的逐字副本，
  UAC/环形缓冲/无微丢行为原样保留（diff 只含新增与改名）。
- 新增：INMP441 I2S 任务（新版 `driver/i2s_std.h`，48k/32bit slot/
  mono LEFT）、上行 UDP 发送、hello 学习电脑 IP、发现广播改前缀。
- 烧录前改 `main/main.c` 顶部 `WIFI_SSID/WIFI_PASS`（占位符）。
- 串口日志：`DIRECT: rx ...`（下行，同桥接格式）、
  `DIRECT: mic tx N pkt/s, pc known/unknown`（上行）、
  `DIRECT: PC learned: ...`。

## 未验证事项（不要当成已通过）
1. **I2S 格式**：假设 INMP441 的 L/R 脚接 GND（LEFT slot）、
   32-bit slot、Philips 格式。麦克风测试只证明 avg/peak 有变化，
   未证明此配置。若无声，先试 `I2S_STD_SLOT_RIGHT`。
2. **麦克风增益**：`MIC_SHIFT=14` 为估算，未校准。太小声减小、
   爆音增大，只改这一个数。
3. **固件未编译**：本机无 ESP-IDF，未做编译验证；API 按 ESP-IDF
   5.x `i2s_std` 文档手写，首次 `idf.py build` 可能要修小错。
4. **AstraF0 / RVC 1227 未处理**：核心复用现有 LocalServer 协议，
   `validate_rvc_root` 仍查 `infer/rtrvc.py` + `configs/config.py`；
   1227 目录结构与 AstraF0 音高提取是否兼容，需单独核对，未做。
5. **UI 已接（direct-mode 分支）**：第三模式「直连模式」，
   主控台页含直连卡（根目录/ESP32 IP 自动发现+手动/启动本地
   服务/开始/停止/真实上行下行统计，未确认上行如实显示）+
   模型 + 咬字；参数页在直连下可见（音高 pm/rmvpe/fcpe、
   推理精度、全部参数，修改下发本地服务）。主控台与参数仍是
   两页（合并侵入大，未做）。离屏冒烟已验证三模式切换可见性；
   实机链路未验证。
6. 端到端延迟、WiFi 双向同时收发的稳定性、回声（手机外放被
   INMP441 收进去）均未测。

## 咬字参数（直连专属，2027-01-01）
1227 根目录含 `rvc_articulation/`（core.py ArticulationPad
pin_resident、config.py、loader.py、gate.py、
articulation_pad.wav）。直连卡新增两个参数，云端界面不显示、
云端 CONFIG 不带这两个键：
- `articulation_prefix` 前缀时长，默认 2.5s，范围 0.5–5.0s
- `articulation_resident` 常驻锚点比例，默认 0.5，范围 0.2–0.8

**假设语义（待 Td 确认）**：服务端适配层把 prefix 解释为干声
垫占用的最大上下文长度，即垫上下文 =
min(额外推理上下文, prefix×16000，10ms 帧对齐）；resident 为
该垫上下文中每帧钉住的比例。默认额外上下文约 1.4s < 2.5s，
所以默认 prefix 不起作用、行为与之前一致；只有把额外推理时长
调到 2.5s 以上或把 prefix 调小，prefix 才有可见效果。若 1227
包内 core.py 的 prefix 语义不同（如固定在每块前拼 2.5s），
需按包内实现修正。

## 2027-01-01 实测反馈修复
- 数据链路已通（上行/下行约 100 pkt/s、丢 0、buffer 50–60ms），
  但手机听到原声 = 推理未真正执行/直通。开始直连现在强制：
  未选本地模型直接拒绝启动；启动后核对服务模型列表含所选模型；
  set_model 后检查 ok 且 engine_status.mode=rvc 且 model_loaded，
  否则停掉 core/client/本地服务并弹窗显示直通原因 + 本地服务
  日志尾部，不再假装变声。状态行显示模型名、推理 ms、
  直通警告（来自 AUDIO_OUT meta）。
- 底噪：客户端上行加 DC 去除（约 90Hz 高通）+ 噪声门
  （开 -42dBFS / 关 -48dBFS，滞回+保持+淡入淡出）。
  固件 `MIC_SHIFT=14` 仍未校准，底噪仍大先增大到 15/16 对比。
- 界面：直连隐藏电脑麦/输出/WASAPI/刷新设备、预设、推理精度、
  精度规则；咬字区改「咬字（ESP32 麦录制）」，干声从 ESP32
  上行录制（运行中 tap / 未运行临时 UDP 监听）存
  `rvc_articulation/articulation_pad.wav`（16k）；咬字前缀/常驻
  滑杆移入咬字区；音高下拉直连只显示 AstraF0 且禁用，配置下发
  `f0_method=astraf0`，服务端透传给 1227 管线、不静默换 rmvpe，
  管线拒绝则直通原因可见；CUDA Graph/图预热切直连时重置未检测，
  只显示直连服务真实状态；开始/停止直连合并为一个按钮，
  本地服务随之启停。
