# real_course 真实实验室楼梯场景（MuJoCo）

来源：P3 `/home/robot/as2w-evalmj-20261209/him/func_accept/as2w_real_course.xml`
（AS2-W 盲爬楼 / 楼梯评测用的真实实验室 4 级台阶场景）。

## 内容
- `as2w_real_course.xml`：机器人 + 4 级台阶 + 平台 + 3 m 下坡。
  - 台阶高度 **17 / 15 / 15 / 13 cm**，踏面 0.30 m，平台 0.60 m（x=2.4），
    随后 `real_ramp`（x=2.6→5.6 降 0.60 m）。
  - 机器人初始位姿 `(0, 0, 0.45)`，面向 +x；第一节台阶前缘 x=1.00。
  - 轮子碰撞体：`*_foot_wheel_cyl`（cylinder r=0.086, half-w 0.0259）+ foot mesh col；
    legs 为 mesh 凸包碰撞（contype 由 `Sim` 统一重写，见下）。
  - 物理：`timestep 0.0025`、`integrator implicitfast`、`cone elliptic`、`impratio 10`
    （原场景为 0.005；这里加密到 2.5 ms 以减小台阶冲击时的瞬时穿透，
    50 Hz 控制下 `decim=8`；原 0.005 也能爬，最深穿透 13.3 mm → 7.5 mm）。
- `assets/meshes/`：**不在仓库里重复存**（30 MB）。P3 上 `/home/robot/as2w_fsm/real_course/assets/meshes`
  是 `../../flat/meshes` 的符号链接（与官方 `as2w-eval-align-20261209/meshes` 逐字节一致，18 个 STL）。
  本地解压/拷贝时把 `flat/meshes` 放到 `real_course/assets/meshes` 即可。

## 相对原场景的改动（仅 2 处）
1. `base_link` 的 `<geom>` 去掉 `contype="0" conaffinity="0"` → 由 `Sim` 的碰撞掩码接管，
   让机身也参与碰撞（倒/摔时不会穿地；原场景机身是纯视觉件）。
2. `<option timestep>` 0.005 → **0.0025**（减小台阶冲击瞬时穿透；见上）。

其余 MDL/质量/惯量/关节/限位/摩擦/致动器与原始文件一致。

## 用法

```bash
cd /home/robot/as2w_fsm
# 图形界面：--scene stairs 直接进实验室楼梯；或默认场景里按 X 切换到楼梯
./run.sh --scene stairs
# 等价：./run.sh --model real_course/as2w_real_course.xml
# 按 2 进入平地模式（或直接按 W），y21 会自动爬 4 级台阶 → 平台 → 下坡；按 X 可在 平地↔楼梯 间切换
# 无界面回放
./run.sh --headless --model real_course/as2w_real_course.xml --script "FACTORY_STAND:1,FLATWALK:16"
```

## 实测（y21 flat 权重，vx=0.30，seed 固定，50 Hz）

| 指标 | 值 |
|---|---|
| 爬 4 级台阶（17/15/15/13 cm）| ✅ 通过（t≈8 s 时 base z≈0.90，t≈10 s 上平台 z≈0.97）|
| 平台 + 3 m 下坡 | ✅ 通过（t≈16 s 回到地面 z≈0.47，继续直行）|
| upright 最低 | 0.911（跨第 4 级台阶瞬间）|
| 最深机器人-地形穿透 | **7.5 mm**（轮-台阶棱冲击瞬时，非穿模）|
| 机器人自碰撞（腿-腿）| 关闭（与训练合同一致）；轮-腿接触已开启（实测 0 次）|
| 视频 | `as2w_fsm/videos/stairs_y21.mp4`（960×540, 50 fps, 18 s）|

⚠️ `DRY_RUN_ONLY`：这是 MuJoCo 仿真展示，不代表实机可跑；y21 是平地策略，能上这几级
是策略本身的鲁棒性，不是楼梯专用策略（楼梯专用 b22v3b2/stair20 权重在 y21 包里，未接入）。
