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
  downstream_tx/queued、hello_sent、esp32_ip、error；
  另有 inference_ms、engine_mode/engine_reason、model、
  upstream_rms_db、passthrough_streak/passthrough_suspected/
  passthrough_reason（见下「直通诊断」）。
- 重采样为纯 Python（无 numpy 依赖）：48k->16k 为 63 抽头 FIR
  低通（截止 7kHz）后三抽一，状态跨包保留；32k->48k 线性插值。
  音质未经实机评估，后续可换 soxr。

## 直通诊断 + 滋声修复（2027-01-01 核心层，未实机验证）
- **AUDIO_OUT 带 engine_status**：服务端 `_process_audio_job`
  白名单新增 `engine_status`（纯增量，旧客户端忽略），直连核心
  每帧从 on_audio meta 读 mode/reason，不再等每 50 帧的 STATS。
- **预热失败不再被吞**：适配层 status 新增 `warmup_error` /
  `warmup_f0_method` / `last_f0_method`；预热失败时 reason =
  「已加载…; 预热失败 (f0_method=…): …+traceback」，mode 仍为
  rvc（真实音频块失败才翻直通），真实推理成功后自动清除。
  预热 f0 跟随客户端最近配置：`note_config`（服务端在
  HELLO/CONFIG 时调用，引擎无此钩子则跳过）记录 f0_method，
  astraf0 配置用 astraf0 预热，其余仍 fcpe。`pipeline.infer`
  异常统一包装为 `pipeline.infer 失败 (f0_method=…): …`，
  直通 reason 能看出是音高方法问题。
- **持续直通检测（UI 待接）**：`DirectModeCore(...,
  on_passthrough=cb, passthrough_frame_threshold=20)`，也可
  构造后赋值 `core.on_passthrough = cb`。连续 20 帧
  engine_mode!=rvc 或 inference_ms<2 时 cb(reason) 只触发
  一次（reason 含服务端原因）；健康帧清零并重新武装。
  stats 同步 passthrough_streak/suspected/reason。
- **滋声链**：上行 DC 去除+噪声门（指数平滑 attack ~2ms /
  release ~35ms，替代线性斜坡）+ 固定 0.7 增益留余量 ->
  FIR 低通后抽取（8kHz 以上 INMP441 hiss 不再混叠回带内；
  丢包静音也走 FIR，边缘衰减不咔哒）；下行软限幅（0.8 满幅
  以下线性、以上 tanh 膝）+ 每块头部 96 采样（2ms）从上一块
  末采样交叉淡入，块接缝不咔哒、不加延迟、不改长度。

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
   模型 + 咬字。直连为单页界面（见下「直连单页界面」），
   参数页在直连下隐藏。离屏冒烟已验证三模式切换可见性；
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
  滑杆移入咬字区；音高在直连无下拉（见下单页界面），配置下发
  `f0_method=astraf0`，服务端透传给 1227 管线、不静默换 rmvpe，
  管线拒绝则直通原因可见；CUDA Graph/图预热切直连时重置未检测，
  只显示直连服务真实状态；开始/停止直连合并为一个按钮，
  本地服务随之启停。

## 直连单页界面（2027-01-01，仅 window.py，云端/桥接不变）
- 参数导航按钮/参数页在直连隐藏（主控台页签一并隐藏，只剩一页，
  不留空顶栏行）；九个基础参数（响应阈值/检索特征占比/淡入淡出/
  音调/响度因子/额外推理时长/性别因子/采样长度/本地输出音量）
  的原滑杆行控件重挂到主控台页「基础参数」卡，切回云端/桥接
  按原网格行列还原，不复制控件、不丢状态。主控台卡标题在直连隐藏。
- 右上角状态 pill（直连未启动等）在直连移入主控台状态行内，
  不占整行；切回云端/桥接还原到顶栏（桥接仍隐藏，同旧行为）。
- RVC参数（中值滤波/保护清辅音/说话人）与流式高级两个 tab
  及其内容、效果机架卡在直连隐藏（参数页本就隐藏，双保险）。
- 音高无下拉：图预热状态格旁文本标签「音高算法 AstraF0」；
  下拉控件本体隐藏，切回云端/桥接恢复 pm/rmvpe/fcpe。
- 直通警告：状态行读 core.stats 的 engine_mode/engine_reason/
  inference_ms，直通（mode 非 rvc 或推理 <2ms）时红字加粗
  「⚠ 直通警告: 原因」。core.on_passthrough（持续直通触发一次）
  已接线：停止直连 + 弹窗原因 + local-server.log 尾部；
  若 core 无此属性，_direct_tick 兜底：下行 >=20 包后连续
  3 个 1 秒 tick 仍直通才停（模型加载期不误停）。
- 图预热诚实显示（仅直连）：engine_status.cuda_graph=false 时
  图预热显示「不适用」（CUDA Graph 显示中性「未启用」，不弹窗）；
  图已启用但预热未完成且模型已加载时显示「未完成」并附
  warmup_error/reason（若服务端提供）。


## 2027-01-01 infer 签名 + 模型弹窗

- RVC 1227 `RVC.infer()` 只有 4 个位置参数（self+4，AstraF0 固定，
  无 f0_method），旧包 5 个。适配器用 `inspect.signature` 探测并缓存
  arity（日志 `pipeline.infer arity detected`），4 参省略 f0_method，
  5 参/*args 保持旧调用，云端旧包不变。预热与真实块共用
  `_infer_chunk` 同一调用点，一并修复。
- 直连模型选择改弹窗：「选择模型」打开列表（根目录
  `assets/weights` 扫描），双击或选中+确定；主界面只显示当前模型；
  直连隐藏内嵌列表与「使用/打开目录/刷新本地服务模型」。
  选择持久化 `direct_model_name`，运行中选择立即 set_model，
  未运行开始直连时使用。云端/桥接模型界面不变。
- 状态/弹窗只显示原因首行短摘要，完整 traceback 在弹窗
  「Show Details」与 tooltip/日志；状态标签限高不撑布局。

## 2027-01-01 latency/distortion round
- Inference real (~10.5 ms) but downstream queue grew to 200-300
  packets, >1 s delay, speech distortion/current noise, silence clean.
- TX queue cap 100 -> 30 packets (300 ms), drop-oldest counted in
  stats.downstream_dropped; queued ms shown in UI; sender paces
  9 ms/packet while queue >15 to drain backlog, else 10 ms,
  monotonic perf_counter schedule.
- Sample-rate audit: server meta sample_rate comes from CONFIG
  output_sample_rate (default 32000); adapter resamples tgt_sr ->
  out_rate. Core already read meta but resample_int16 only accepted
  32k->48k and raised on other rates. Now generic + stateful
  (phase-continuous across chunks) resampling honours meta rate
  for 32k/40k/48k; stats.output_sample_rate records it.
- Gain staging: upstream gain 0.7 -> 0.5 (recording peak ~0.9,
  RMS ~0.3, hot/clipped); downstream soft-limit threshold
  0.8 -> 0.7 plus gentle one-pole lowpass.
- 检索特征占比 (index_rate) removed from direct basic params only.
- Unverified: live latency/distortion after fix; if queue still
  pins at 30 with drops, production rate > realtime (check
  output_sample_rate stat and sample_length sync).

## 2027-01-01 cloud-layout regression + mic pickup round
- Cloud params 基础 overlap root cause: direct single-page code
  called setVisible() on QTabWidget pages, un-stacking all tab
  pages so RVC参数/流式高级 painted over 基础. Fixed: only
  setTabVisible, never page setVisible; reparent restore now
  invalidates/activates both grids + updateGeometry.
- Offscreen smoke cloud->direct->cloud->bridge->cloud: params
  rows 9 visible, zero rect overlaps, tabs/fx/preset restored.
- Pickup: gate open -42 -> -50 dBFS, close -48 -> -56, hold
  150 -> 300 ms, release slower; slow AGC toward -20 dBFS RMS
  while gate open (cap 4x, floor 0.3x) for distant speech.
- Unverified: live pickup distance/noise tradeoff (lower gate
  may admit more room noise), choppiness on real machine.

## 2027-01-01 mic sensitivity + clarity round
- 麦克风灵敏度 slider (direct basic params, 0-100, default 50,
  persisted `direct_mic_sensitivity` in config/adapter state/
  gather/apply; cloud/bridge never show or send it). Mapping
  (`mic_sensitivity_settings`): gate open -38 dBFS @0 .. -58 @100
  (close = open-6), AGC target -26 .. -16 dBFS RMS, AGC max gain
  1.5x .. 3x. Default 50 = -48/-54 dBFS, -21 dBFS, 2.25x.
  Live-applies to running core via `set_mic_sensitivity`;
  feedback shows name/value/time; core creation uses persisted
  value; config-load syncs the slider.
- Clarity audit: DC highpass ~90 Hz fine. FIR decimation cutoff
  7.0 -> 7.4 kHz: measured 6.5 kHz -1.8 -> -0.4 dB, 7 kHz
  -6.0 -> -2.4 dB (presence was being dulled), 9 kHz alias
  still -54 dB, 12 kHz -58 dB. Downstream one-pole lowpass
  alpha 0.85 -> 0.96 (was -0.65 dB @7 kHz / -1.8 @14 kHz,
  now -0.15/-0.45; comment corrected, it was never ~7 kHz).
- Noise: gate is now an expander below close threshold
  (3:1 slope, 0.03 floor, no hard mute -> tails fade, edges
  stop pumping); AGC slower (coef 0.02 -> 0.008/packet,
  ~1.25 s tau), cap 4x -> 3x, and only adapts on packets
  at/above open threshold (hold tail no longer pumps room
  noise between words).
- Verified: py_compile; test_direct_mode + test_local_mode
  54 pass (sensitivity mapping/endpoints/clamp, gate reach at
  0 vs 100, live setter + reset survival, expander floor,
  FIR presence preserved + hiss rejected); offscreen Qt smoke
  (minimal platform + stub EGL/GL) cloud->direct->cloud->
  bridge->cloud: mic slider only in direct, live-apply +
  persisted 75 roundtrip, cloud basic rows restored no overlap.
- Unverified: live noise/clarity balance and best sensitivity
  value on Td's INMP441/room; if still muffled next variable
  is server deesser / extra_inference_time, not more filtering.

## 2027-01-01 noise cleanup priority round
- Recording spectrum: 79.6% energy 100-300 Hz, ~5% above 1 kHz
  (boomy/muffled, peak 0.95). Upstream EQ chain (biquads):
  HP 120 Hz 2nd-order, low shelf 250 Hz -6 dB, peaking 4 kHz
  +3 dB. Measured combined: 60 Hz -18 dB, 150 Hz -6.8 dB,
  1 kHz +0.2 dB, 4 kHz +3 dB. Gate RMS now measured after EQ.
- Spectral suppression at 16 kHz after decimation: FFT 256 /
  hop 128 (16 ms window, ~16 ms added delay), minimum-statistics
  noise PSD, gain max(0.08, 1-3*noise/psd) smoothed per frame.
  Test: white noise RMS 800 -> ~670, 1 kHz sine+noise RMS
  preserved (~4295 vs 4243 sine-only). Modest broadband cut;
  main cleanup is EQ + gate, suppression is the hiss layer.
- Sensitivity widened (0 vs 50 was barely noticeable):
  0 = gate -32 dBFS, AGC max 1x, gain 0.3; 100 = gate -60,
  AGC max 4x, gain 0.8; default 50 = -46 / 2.5x / 0.55.
  Same quiet speech peak: 0 -> ~60, 50 -> ~410, 100 -> ~866.
- Downstream limiter: threshold 0.7 -> 0.55 FS, ceiling
  asymptote 0.85 FS (was 1.0; phone peaks hit 0.95).
  Server deesser/FX unchanged (FX default all-off).
- Verified: py_compile; direct+local+infer-signature 63 pass
  (EQ response, suppressor noise/sine, sensitivity spread).
- Unverified: live noise/clarity, suppressor musical noise on
  real speech, best sensitivity value.
