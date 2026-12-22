# LiDAR Processing v1.0 — 发给 Khaled 的交付包

**Owner:** hy · **Version:** 1.0.0 · **Date:** 2026-12-09

## 1. 你只需要发什么？

发 **这一整个 zip + 下面第 4 节的一段话**。不要只发一个 md 文件，也不要发 Word/PPT 给 Khaled。

Word 报告和 PowerPoint 是给老师汇报用的；Khaled 需要的是技术结果、代码和版本。

## 2. 结果在哪里？

| 内容 | 在 zip 里的位置 | 原始位置 |
|---|---|---|
| 主结果：验证 + 集成说明 | `01_MAIN_RESULT/Validation_Report_and_Integration.md` | `C:\Users\123\WorkBuddy AI\2026-11-24-04-09-59\Validation_Report_and_Integration.md` |
| Phase 1 配置证据 | `02_EVIDENCE/Sensor_Configuration_Report.md` | 同一 workspace |
| Phase 2 异常证据 | `02_EVIDENCE/LiDAR_Anomaly_Investigation_Report.md` | 同一 workspace |
| v1.0 代码 + 21 个测试 | `03_CODE/sensor/` | `D:\drone\dns-webots-simulation--hy-sensor\sensor\` |
| 修好的采集客户端 | `03_CODE/tests/client_hy_capture.py` | 干净分支同名文件 |
| 延迟脚本 | `03_CODE/validation_latency.py` | 干净分支同名文件 |
| 团队集成文档 | `04_TEAM_DOC/docs/team/SENSOR_PROCESSING_HY.md` | 干净分支同名文件 |
| 本地运行清单 | `05_EXPERIMENTS/EXPERIMENTS_HY.md` | 干净分支同名文件 |
| 两个旧版实时采集 JSON | `06_LIVE_CAPTURE/` | 原 clone `D:\drone\dns-webots-simulation\results\` |

## 3. 一句话结果

LiDAR Processing v1.0 用已有数据复现了 `0.0536 m` 假障碍：
`L00_B_reactive_v00`，step 38，sector 10，解析真值 `3.9303 m`。
v1.0 把这种读数标记为 unknown `(0.0, False)`，不编造距离，干净扇区逐位不变。

验证：21 个测试通过（1 skipped）；60 runs / 2624 frames 只改了 1 帧；
mean `4.206 µs`、p95 `6.300 µs` per frame，约为 0.2 s 控制周期的 0.02%。

同时修复了采集客户端把 Webots `inf` 写成 `0.0` 的序列化缺陷：
新版是 `v2-no-return-mask`，旧的两个 v1 JSON 仍可解码。

## 4. 发给 Khaled 的话（直接复制）

```text
Hi Khaled,

I've completed LiDAR Processing v1.0 and validated it against the archived runs.
The 0.0536 m false obstacle is a single-frame, single-sector spike
(L00_B_reactive_v00, step 38, sector 10); analytic truth is 3.9303 m. v1.0 marks
that reading as unknown (0.0, False) instead of inventing a distance.

Validation: 21 tests pass (1 skipped); 60 runs / 2624 frames, only 1 frame
corrected; latency mean 4.206 us, p95 6.300 us per frame (~0.02% of a 0.2 s step).

I also fixed the capture client's inf -> 0.0 serialization defect with a
v2-no-return-mask, and added a decoder that still reads the old JSON files.
No existing dns/, protos/, config/ or worlds/ files were changed; please pin
version 1.0.0 when you rerun the simulations.

Note: the archived lidar.npz has no raw per-beam images, so I cannot yet name
the exact beam that produced the spike. I can add raw-scan recording if useful.

Thanks,
hy
```

## 5. Khaled 如果要复跑命令

在干净分支根目录 `D:\drone\dns-webots-simulation--hy-sensor`：

```powershell
python -m unittest sensor.tests.test_lidar_processing sensor.tests.test_processing_v1 sensor.tests.test_capture_serialization -v
python validation_latency.py
```

预期：`Ran 21 tests ... OK (skipped=1)`，
`runs=60 frames=2624 corrected_frames=1`。
