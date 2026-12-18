# AS2W 蓝牙接入与原厂优先启动候选

## 交付状态

2026-12-17。CPRO 的 Ubuntu 隔离目录 /root/as2w_boot_check_1217 有源码、测试与构建产物。未改系统启动目录、正式 SDK、原厂运控或 LowCmd 发布者。硬件检查时两个网口无载波，DualSense 不在，机器人不在现场。所有动作均为请求枚举，工程不含运动 RPC。不能作为可上电自动接管的发布包。

## 接入时序

1. HarmonyOS 启动只需监听蓝牙设备。无匹配手柄时不构造控制器，不启动 DDS 发布，不强行调用 SelectAI。默认原厂依赖机器人本身的启动行为，必须独立核实 CheckMode，空模式不可当 AI。
2. 首次启动已连接或稍后接入都走同一流程。只允许已绑定 DualSense，要求唯一设备、全键释放、摇杆与扳机中立、HID 报告活跃、合法的设备连接代次。sysfs 节点存在不能替代 HID 活性。
3. BootControl 在 50 Hz 读取 BootFacts。原厂占有、无竞争写者、发布者就绪但未发包、链路和状态数据正常、机器人静止且姿态合适，连续 1 秒后才请求一次 FactoryStandDown。原厂已趴稳时跳过重复请求。适配器只可在原厂已确认稳定站立、无其他任务时设置 stand_down_permitted。移动、斜坡、障碍、有人操作或状态不确定时不得放行。身份与许可都必须来自实际设备。
4. 动作请求后，需收到本次趴下成功回执。原厂阻尼、静止、水平、四个 calf 均在 (-3,-2.4) rad 内连续 1 秒才发 ReleaseAI 请求，禁止只靠延时。原厂释放后确认 Owner::None、无发布者、16 轴模式全零持续 2 秒再请求 StartPassive。实际 Low 持有、唯一写者存在且已确认被动后，pad_enabled 才为真。进入后不自动站起，不重放上次摇杆目标。
5. 保留已验证的 Create + Options 2 秒手动切换。手动交回原厂后同一连接不自动抢回。断开后重新连接才重新走自动路径。切换中断线、超时、异常、输入变化、回调过期均会锁定 Inhibit。已接管时断线必须由独立底层保护负责制动，不能靠退出进程、停发或直接切原厂。未实现实际制动器。每一轮 RPC 的请求 ID、结果和状态回读需在异步适配器中匹配，严禁阻塞定时线程。

## 文件及复验

- src/boot_control.hpp 为入口，复用 src/supervisor.hpp 等原始仲裁逻辑。单调毫秒，BootFacts 默认不放行。先预加载但不要启用写入。实机传感阈值、用户授权、外部任务检查、控制权 RPC 与 writer 均未连接。
- src/presence_host.sh 只读 /sys/class/input，每秒检查 0005/054c/0ce6，未绑定、设备不唯一及不可读均不放行。仅打印变化，不连接控制器。实际唯一标识未随包发布，候选绑定文件 /system/etc/as2w_dualsense.id。src/as2w_presence.cfg.example 是待审核的 HarmonyOS init 样例，仅调用低权限观察器，尚未安装、绑定或验证重启。运行测试时用 HDC shell 上下文，不代表启动服务上下文可用。不要把观察器输出直接接运动 RPC。
- src/presence.c 仅限 Ubuntu 隔离环境。直接在 HarmonyOS 宿主执行静态 glibc 程序出现 FATAL: kernel too old。宿主使用 presence_host.sh。
- Ubuntu 隔离环境中运行 sh test.sh 和 sh presence.sh。原 guard 14、pad 9、旧安全核心 1727 项、新启动 29 场景及 UBSan 均通过。tests/test_boot.cpp 覆盖两类连接时机、原厂已趴下、非中立、未确认模式、动作超时、提前有写者、断线及手动交回。
- 宿主用 sh /data/ubuntu_in_hm/ubuntu_rootfs/root/as2w_boot_check_1217/src/presence_host.sh --samples 3 实测 NO_PAD。tests/host_test.sh 做 6 个模拟 sysfs 检查。
- 正式接入还需要启动域与身份验证、设备重连、动作确认、writer 独占和停止回读、应用层断线与底层失联看门狗、带保护双向交接和冷启动验收。优先保持原厂，不以服务存在推断当前控制权。
