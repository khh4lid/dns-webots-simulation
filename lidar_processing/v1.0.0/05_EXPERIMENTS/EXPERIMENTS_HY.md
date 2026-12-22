# hy 的实验运行清单 (LiDAR Processing v1.0)

本目录是干净分支 `feature/hy-lidar-processing-v1`，基于最新 `origin/main` (`74ae915`)。
你的原 clone `D:\drone\dns-webots-simulation` 完全没动。

## 0. 在 VS Code 里打开这个目录

```powershell
code "D:\drone\dns-webots-simulation--hy-sensor"
```

或者 VS Code → File → Open Folder → 选这个路径。
**不要打开** `D:\drone\dns-webots-simulation`，那个里面有 54 个换行符脏文件。

---

## 1. 单元测试（17 个，全部通过，约 0.2 秒）

终端（PowerShell）里 `cd` 到本目录后：

```powershell
python -m unittest sensor.tests.test_lidar_processing sensor.tests.test_processing_v1 -v
```

预期：`Ran 17 tests ... OK (skipped=1)`。
skip 的那个是 live capture 文件不在本 worktree（在原 clone），正常。

---

## 2. 延迟测量（已测完，2026-12-09）

```powershell
python validation_latency.py
```

实测结果（60 runs, 2,624 frames）：

```text
runs=60 frames=2624 corrected_frames=1
latency_us mean=4.206 p50=3.700 p95=6.300 max=36.800
```

这是 hy 本人在 VS Code 里跑出的结果（已填进
`C:\Users\123\WorkBuddy AI\2026-11-24-04-09-59\Validation_Report_and_Integration.md`）。
数字与我之前的试跑略有差异是正常的（每次运行有微小波动）。
0.2 s 控制周期 = 200,000 µs，最坏 38.6 µs 只占 0.02%，完全实时。

---

## 3. 复现 0.0536 m 异常（纯 Python，不用 Webots）

```powershell
python -c "import numpy as np; d=np.load('results/v2_S6/runs/L00_B_reactive_v00/lidar.npz'); print('step38 sector10 =', float(d['sector_ranges_m'][38][10]))"
```

预期 `0.05356728285551071`。对照解析真值 3.9303 m（见
`LiDAR_Anomaly_Investigation_Report.md`）。

---

## 4. 采集客户端序列化缺陷 — 已修复（2026-12-09）

`tests/client_hy_capture.py` 的 `raw()` 现在输出 `raw_beam_encoding: v2-no-return-mask`：

- `distances_m` 只存有限值（严格 JSON，任何解析器可读）
- `no_return: bool[720]` 单独标记 Webots 的 `inf`（观察到 5 m 无遮挡）
- `valid=False` 表示 NaN 波束被丢弃

`sensor.handoff.decode_raw_beams()` 同时支持新 v2 格式和旧 v1 格式
（旧格式里 `valid=True` 且 `distance=0.0` 会被还原为 `inf`，因为 minRange=0.05 m）。

验证：4 个专门的序列化测试通过，全套 21 个测试 `OK (skipped=1)`，
修复后的客户端 `py_compile` 通过。Webots 可执行文件已找到：
`D:\Program Files\Webots\msys64\mingw64\bin\webots.exe`，但 3D 画面黑屏问题尚未
解决，所以没有生成新的 v2 采集 JSON；旧的两个 v1 JSON 仍可通过兼容解码使用。

---

## 5. 需要 Webots GUI 的实验（你之前黑屏，先别跑）

```powershell
python scripts/with_webots.py --boot-wait 25 --timeout 400 `
  --world worlds/DNS_L00_C.wbt tests/client_capture.py -- `
  --layout L00 --mode B --controller reactive --variant 0
```

这是 Khaled 指定用来复现异常的命令。等 GUI 显示问题解决后再跑。

---

## 交付物位置速查

| 内容 | 路径 |
|---|---|
| Phase 1 配置报告 | `C:\Users\123\WorkBuddy AI\2026-11-24-04-09-59\Sensor_Configuration_Report.md` |
| Phase 2 异常报告 | `C:\Users\123\WorkBuddy AI\2026-11-24-04-09-59\LiDAR_Anomaly_Investigation_Report.md` |
| Phase 4 验证报告 | `C:\Users\123\WorkBuddy AI\2026-11-24-04-09-59\Validation_Report_and_Integration.md` |
| v1.0 处理代码 | 本目录 `sensor/processing_v1.py` |
| 团队文档 | 本目录 `docs/team/SENSOR_PROCESSING_HY.md` |
| 延迟脚本 | 本目录 `validation_latency.py` |
