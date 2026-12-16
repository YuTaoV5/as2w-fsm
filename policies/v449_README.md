# AS2W v449 (L28/D6 + 入口补丁 + 前轮减速宽松门控)

v449 = v448 + 给“前轮明显减速”新入口一套自己的可行域门控（原 hit434 路径、`possible/direct/level` 照旧不动）。

## 为什么（P3 GUI 日志 + diag_stair_fail.py 实测）
- 手柄前推时实际带 vy 0.04–0.18（偶尔 0.2）/ wz 0.1–0.2；`possible = level & direct`（|vy|<0.08, |wz|<0.12, |roll|<0.13, |pitch|<0.14）把这类接近全部挡掉 → 不触发。
- 0.85–1.2 m/s 短助跑撞第一级：机身 pitch 很快 >8°（`level` 失败），前轮只降到 0.27–0.35（未达 drop447 的 0.26 上限 / impact434 的 0.17）→ hit434=0、soft447=0；`level` 也挡。
- L2（vx≈0.44）时撞级轻、pitch 小、杆更直 → 能触发 → “只有 L2 稳”。

## v449 增量（14 节点 + 6 常量）
```
rel449 = avg434*0.60; cut449 = min(rel449, 0.40); drop449 = min(front) < cut449
softHit449 = (avg434>0.08) & (|vx-vx[t-5]|<0.04) & drop449        # steadyMoving447 & drop449
softOK449  = (|wz|<0.45 & |vy|<0.30) & (|roll|<0.30 & |pitch|<0.60)
softCand449 = softHit449 & ready(vx[t-5]>0.17, cool<1) & softOK449
cand = (beforeRear | softCand449) & rearOk
```
原 `hit434` 路径仍经 `eitherBlock → ready → possible → cand`；下游 alignFront/pivot/hold/resume/cool 不变；`steady` 仍挡刹车/加速瞬态，`ready` 挡静止/倒退，`rearOk` 仍在。
