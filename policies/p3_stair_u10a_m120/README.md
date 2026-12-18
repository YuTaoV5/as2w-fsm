# P3 楼梯专家 · 备选 fallback（U10a m120）—— 存档，未接入 FSM

- 来源：`/home/robot/as2w-handoff-20261209/deploy-package-p3-20261217/model/fallback/`（2026-12-17 候选版；未上真机）。
- `policy.onnx` SHA256 = `5a73c41d0ca78ffb8be5b8e14c5c3a38fcbe1fbe5ec2b6b97c2c7a43bdb97903`（与 `deploy.yaml`/`export.json` 一致）。
- 合同与主推相同（486 obs / 16 act；ONNX=最终动作；腿 STAND+0.25a kp55/kd2；轮 10a kp0/kd2；Option A；settle 30；vx 0.32）。
- 能力定位（交付包）：覆盖/滚转优先（覆盖 53/60=88%、侧倾 p95 17.2° 最佳、随机 19/20），但 real det 0/7、replay 未过、canonical 15/16、near 0.583 → 只作覆盖/滚转回滚，不作统一主候选。
- **当前 FSM 未接入**；仅存档。Fsm 集成实验（2026-12-17）中，备选 U10a 在台阶 B 上也可爬（探针/集成实验记录见 `docs/p3-stair-handoff-20261217/00-ARCHIVE-NOTE.md`）。
