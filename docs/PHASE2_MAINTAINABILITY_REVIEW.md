# SENTRY 第二阶段人工可维护性审查

日期：2026-12-03（Asia/Shanghai）。审查基线：`codex/sentry-maintainability-refactor`，提交 `fbe222fd2022b95911e5f765cd27da241509f348`。

**状态：第二阶段审查已通过；B1 已获正式批准，以 `e1dbbad5a6f83482b299ca9363c0238ee19707b7` 为基线实施并完成本批必要验证。B7 已完成本地验证，见[统一报告 B7](REFACTOR_TEST_REPORT.md#b7)。本轮已授权顺序为 B7、B2、B3。B2 已完成本地验证，见[统一报告 B2](REFACTOR_TEST_REPORT.md#b2)。B3 已完成 14 个闭环相关方法的整理与本地验证，见[统一报告 B3](REFACTOR_TEST_REPORT.md#b3)。B4、B5 未实施，B6 暂缓。** 上一阶段完成了局部整理和已记录的软件验证；大型类的职责解耦、全局依赖显式化和模型来源闭环仍未完成。本文件不把文档交付计作这些代码工作完成。

## 1. 审查范围和交付物

已读取根目录 `AGENTS.md`、[原方案](SENTRY_ARCHITECTURE_REFACTOR_PLAN.md)、[维护索引](ARCHITECTURE.md)、[统一测试报告](REFACTOR_TEST_REPORT.md)及现行应用源码、工程引用和相关算法实现。算法库仅用于核对调用含义，未改写。`yaw_id` 和库内整定材料只作为来源线索，不作为现役整车参数的签收依据。

| 交付物 | 可解决的维护问题 |
| --- | --- |
| [完整职责地图](CONTROL_RESPONSIBILITY_MAP.md) | 五个应用类的入口、165 个方法定义（含内联和嵌套类型）、直接调用边、58 个顶层运行成员的读写、生命周期、外部依赖和文件归属候选 |
| [数据依赖与采样合同](CONTROL_DATA_DEPENDENCIES.md) | 各活动通道的生产者、消费者、上下文、失效语义、中途采样、跨周期关系，以及保持这些关系的参数化方案 |
| [控制模型与维护指南](CONTROL_MODEL_GUIDE.md) | 从实际实现复述的公式、单位、反馈轴、坐标映射、参数用途、来源缺口和人工确认清单 |
| 本文件 | 审查结论、拟实施边界、可独立验收批次及必要测试选择 |

审查轮写入范围只有上述四份文档及原方案、维护索引中的导航说明。生产代码、两板 `user/core`、参数、协议、任务、工程与测试文件均不修改。写入前记录了 HEAD、索引、文件指纹和现有工作区状态：549 项既有删除、2 份已修改 JLink 日志和 7 项未跟踪文件，均保留。

## 2. 主要发现与处理建议

以下优先级表示维护风险及方案先后，不能解读为已经确认的运行故障。

| 编号 | 发现、证据与维护影响 | 建议 |
| --- | --- | --- |
| F1，高 | 审查基线的 `GimbalCtrl` 有 2452 行实现，涵盖参考生成、常规闭环、视觉捕获/去抖/失锁、变形恢复、安全门、反馈发布和诊断。B2 集中了参考生成，B3 集中了常规闭环、配置和复位，主文件现为 1402 行。`reset_pids`、`reset_control_outputs`、`publish_stop` 还跨这些职责复位状态（`gimbal_loops.cpp:282,353`，`gimbal_control.cpp:1311`）。只提取短函数无法说明谁拥有历史状态。 | 先按职责组织同一类的实现文件，保留一个对象、既有成员和所有入口；用生命周期表约束拆分。是否拆成独立对象另行论证。 |
| F2，高 | `readInputs` 不是全部输入边界。底盘指令中途读裁判/里程计和条件性 yaw，执行层中途再读 yaw/里程计；云台先清理再读 `host_pose`；发射在后段读 `gimbalMotionStatus`。`Time::fresh` 本身再次读 HAL tick。 | 每个现有采样位置分别显式传值，保留数量、条件、顺序和取时；不构造一次性全局“大快照”，不统一所有新鲜度判断为入口 `now`。 |
| F3，高 | `publish_control` 不只是发送。云台发布后回写 `yaw_.auto_ctrl.set_applied_torque_nm`、`roll_.ctrl.set_applied_command`，再发布同周期视觉门；发射的发布函数还运行 PID 并推进 REINIT→WAIT_FEEDBACK（`gimbal_control.cpp:1145`，`shooter_control.cpp:188,674,724`）。 | 将职责命名为“输出计算、提交及回写”。文件移动可保留这些副作用；未来若拆计算和提交，必须独立验证回写顺序，不能先当作纯 I/O 包装。 |
| F4，高 | 发射复用 `visionTrackingStatus.vision`，使门控资格和目标来自同一轮云台计算（`shooter_control.cpp:759`）。若为减少头依赖而改成重新读取 `sentry_data.vision`，会破坏这一关系。 | 可以移动现有状态类型至板内状态头；仍复用原有快照，保留云台先、发射后的任务顺序。 |
| F5，中 | `host_pose` 是会话内锁存请求，不是 300 ms 速度请求（`shared/sentry_fsm.hpp:34`）。云台自动档进入/退出、本机 USB 会话失效和板间对端重启都可能清空它。 | 显式记录多写者的不同失效职责，不能统一为周期新鲜度过滤，也不能只保留通信层写者。 |
| F6，中 | `gimbal_tf_tuning` 的 PID/MIT/roll 参数逐字段在线读取，目标角在进入变形时锁存。它跨控制、输出、变形，不是可任意移入单一配置对象的常量。 | 迁移时保留现有类型、符号、布局及读取位置。禁止借文件整理增加事务锁存、版本号或新的在线可写安全参数。 |
| F7，中 | 当前 LQR 增益和 J/B 与库中 `yaw_auto_lqr_tune.m` 的示例值不同；现有代码能说明计算关系，不能证明当前增益的 CARE/Q/R 来源。几何、功率拟合和机械零点也缺少本次版本可核验的标定闭环。 | 记录实际公式与参数，来源标记待人工确认。保留辨识材料路径和版本差异，不把示例脚本当当前调参结论。 |
| F8，中 | 名称和注释有误导：云台配置 `Yaw` 注释写“大 yaw”，实际对应 CAN2 GM6020 小 yaw；`GimbalMotionStatus` 注释称供底盘，现役消费者是本板发射；惯性前馈注释称误差增大衰减，函数却在同号时按 `min(abs(error)/threshold,1)` 增强（`chassis_ff.hpp:9`）。 | 以实现为现状，在模型指南列明差异。修订源码注释可单独批准；若人工认为公式有问题，必须另立行为变更任务。 |
| F9，中 | 库 FSM 的编译期断言不能代替整套变形控制轨迹；VOFA 测试使用发射桩，不能当作真实 `ShooterCtrl` 回归。主机入口脚本显式枚举控制器主文件及该板的实现单元。 | 不增加通用测试框架。仅在批准触及对应逻辑时补一个生产入口夹具，并让现有脚本显式列出新增编译单元；不改旧期望。 |
| F10，低 | `GimbalCtrl::readInputs` 读取的 `in.host` 未被后续流程使用；`set_yaw_ref_from_offset` 未找到本类调用者；`vision_.alignment.offset_rad` 计算后未见控制消费（`gimbal_control.cpp:584`，`gimbal_reference.cpp:318,510`）。 | 仅列为候选，不能随文件拆分删除。删除采样会改变临界区/耗时分布，状态删减也需独立确认；不以“死代码”推断机械用途。 |

## 3. 拟采用的组织方式

默认选择“同一对象，按职责分文件，已有数据在原时点采样，核心计算按需要接收明确参数”。继续保留类声明和状态成员的位置，避免为了每个文件再建立一个类。文件组织与依赖显式化分批实施，不能一次同时改方法归属、状态布局和采样策略。

| 候选文件 | 职责与状态所有权 | 独立程度与限制 |
| --- | --- | --- |
| `CHASSIS/RtosTask/chassis_control_motion.cpp`（B1 已新增） | 现有轮目标、动力学前馈、电流/功率执行方法，仍访问 `ChassisCtrl` 成员 | 可先移动原方法；`wheel_` 的离线状态、PID、功率预算仍由同一对象管理。不是新的轮控制对象。 |
| [GIMBAL/RtosTask/gimbal_reference.cpp](../GIMBAL/RtosTask/gimbal_reference.cpp)（B2 已新增） | 手动/视觉/巡逻参考、角度映射、blend、视觉底座规划；状态仍为原有各组 | `vision_` 的锁定/模式状态也由主流程修改；文件职责独立，不代表 `vision_` 生命周期可独立。 |
| [GIMBAL/RtosTask/gimbal_loops.cpp](../GIMBAL/RtosTask/gimbal_loops.cpp)（B3 已新增） | 现有常规闭环、反馈换算辅助、配置和复位中适合归拢的部分 | 板内 Watch 和共享取值函数声明位于 gimbal_tuning.hpp。复位是跨组操作，主流程保留显式调用。 |
| `GIMBAL/RtosTask/gimbal_transform.cpp`（拟新增） | 现有变形状态推进、三轴路径、目标捕获、到位和故障处理 | 控制权与正常恢复、roll 和输出回写相交，只有具备针对性回归后才实施。 |
| `GIMBAL/RtosTask/shooter_permission.cpp`（拟新增） | 视觉发射许可、大 yaw 转速迟滞及相关既有辅助方法 | 仍由 `ShooterCtrl::Update` 决定调用顺序，短路求值条件原样保留；热量子批另定。 |
| `GIMBAL/RtosTask/shooter_dial.cpp`（候选，后置） | 拨盘参考和恢复相关方法 | 当前状态跨三个发布路径写入；先保留其原归属，不承诺直接移动即可实现独立模块。 |
| [GIMBAL/communication/control_status.hpp](../GIMBAL/communication/control_status.hpp)（B7 已新增） | 搬移已有本板 `GimbalMotionStatus`、`VisionTrackingStatus`、相关 enum 和 extern 声明 | 保留命名空间、布局、快照实现与定义位置；用途是让发射依赖状态合同，避免包含整个云台类。 |

`gimbal_control.cpp` 最终仍负责模式/保护/控制权和按原顺序调用各部分。`ChassisCmd` 和 `ChassisOdom` 现有边界相对集中，暂不增加更多实现文件。配置入口、任务目录和两份板级数据布局保留。

## 4. 独立实施批次

每批前保存当时源码和受影响入口的实际基线；现有 `fbe222f` 的测试结果用于参考，不替代经过后续批次后的新基线。一次只批准和验收一个边界；未批准的代码工作不自动顺延。

### B1：底盘运动执行按文件组织

已批准并完成本批实现与验证。27 个原有 cpp 定义的签名/正文保持一致且各定义一次，其中 12 个方法移动；`chassis_control.hpp` 未改。主文件 701→284 行，新运动执行单元 421 行。工程只新增一个 C++ 文件节点。测试、构建、资源/静态栈及回退集中在[统一报告 B1](REFACTOR_TEST_REPORT.md#b1)，不另建阶段报告。下列方法集合和边界仍为本批验收依据。

- 文件：`chassis_control.cpp/.hpp`、拟新增 `chassis_control_motion.cpp`、底盘 `.uvprojx`、`tools/check_controller.ps1`。
- 方法：移动 `run_motion_command`、`apply_manual_translation`、`calculate_wheel_targets`、`calculate_feedforward`、`run_wheel_speed_control`、`make_dynamics`、两项 planner 配置、前馈/功率配置校验、`torque_to_raw_unclamped`、`clamp_current`；按新单元所需原样带入 include。保留方法名、成员、调用和表达式。主文件保留输入、模式、功率预算刷新、轮在线更新和停止/复位入口。
- 收益：维护者能在一个文件跟踪“机体请求→轮速→力矩→电流”，在入口文件单独审查保护和采样。
- 风险：匿名辅助作用域、构造时 `make_dynamics` 解析、新文件漏链；不得顺便提前读取 yaw/里程计。
- 必要验收：现有 chassis 默认与正式两条入口轨迹前后相同；底盘默认目标一次全量重建，新方法只定义一次。仅移动实现时不重复构建正式目标或无关云台；若条件编译/配置路径变化，再补对应目标。

### B2：云台参考生成按文件组织

以 B7 提交 `8c66280a09d1fa99fd7302f683a3ce35f7b29c66` 为基线，已完成 19 个方法迁移和必要验证。方法索引见[职责地图](CONTROL_RESPONSIBILITY_MAP.md)，测试见[统一报告 B2](REFACTOR_TEST_REPORT.md#b2)。

- 文件为 `gimbal_control.cpp`、新增 `gimbal_reference.cpp`、云台 `.uvprojx` 和 `check_controller.ps1`。
- 方法：`set_ref` 及四种参考、blend 两方法、yaw 角度映射/同步方法、`update_vis_base_planner`、`record_vis_base_state_switch`、`reset_vis_base_planner`、`update_vis_yaw_alignment`、`begin_vis_init_lock_centering`。`kVisionInitialAcquireMaxMs` 随使用者搬移；`OnmiGimbalDetail` 现有内联工具保留。
- 边界：视觉去抖/失锁请求与 `update_mode_transition` 先留主流程；只移动方法，不把同一 `vision_` 拆成新对象。`set_yaw_ref_from_offset` 即使无调用，也随其职责移动而不删除。所有额外 `now_ms()` 保留原调用点。
- 收益：坐标换算、参考轨迹和视觉捕获可连续阅读；风险是隐式旧状态和角度源混用。
- 必要验收：现有 gimbal 轨迹及云台目标重建。检查新增单元使用现有脚本基线/改后双方都能链接；不重跑板间和底盘测试。

### B3：云台闭环、配置及输出边界

已从 B2 提交 `f2214188b9371909531f65dd2fcfe57f27c19da5` 完成 14 个方法的迁移。两份快照通过云台回归和目标构建。迁移清单与证据见[统一报告 B3](REFACTOR_TEST_REPORT.md#b3)。

- 文件为主实现、`gimbal_loops.cpp`、板内 `gimbal_tuning.hpp`、云台工程和控制器编译脚本。Watch 结构迁入板内头，主实现定义 `gimbal_tf_tuning` 与共享取值函数。
- 边界：`update_control`、控制器配置、roll 控制、输出清零/复位按职责归拢。现有 `valid_tuning_value` 同时被 roll 和输出使用，明确放入板内 detail 作用域供这几处引用；不复制取值策略，不缓存在线值。`publish_control` 及实际施加量回写先留原处。
- 收益：人工可对照模型指南检查闭环；风险是复位顺序和构造/配置生命周期。无需新类、虚接口或配置仓库。
- 必要验收：现有 gimbal 轨迹、云台重建及针对改动函数的链接器栈变化核对。若本批涉及实际施加量回写顺序或变形分支，则缩小边界，留待 B4，而不是默认加全量测试。

### B4：变形与恢复文件归属

- 文件：现有云台类、拟新增 `gimbal_transform.cpp`、必要的 B3 板内 Watch 声明、云台工程及现有控制器测试入口。
- 方法：`AlignPath`、`TransformAxis` 方法，`plan_tf_axis`，`update_tf_tuning/control/fsm`，三个 capture 方法、三个 reached 方法、`reset_tf_ctrls`、`publish_motion_gate`。保留 `shared/sentry_fsm.hpp` 和 `feeder_fsm/transform_fsm.hpp` 原样。
- 边界：PID/MIT 参数每次读取、变形目标捕获、导航恢复实际到位与手动恢复轨迹完成的差别、故障锁存、`external_pending` 和回到 IMU 参考的顺序均不变。
- 收益：把机械动作、到位判据、控制权与退出恢复放在可连续审查的位置。风险高于普通文件移动，不能只凭 FSM 断言签收。
- 开工缺口：现有真实云台夹具尚未覆盖完整生产变形路径。仅增加一组使用真实 `GimbalCtrl::Update` 的序列，覆盖进入变形→稳定/保持→正常恢复，并在同一夹具增加超时故障/重新使能分支；先在改前代码跑通。必要时临时在线参数取值只在夹具中设置，保留生产默认值。
- 必要验收：这一组序列、现有 gimbal 轨迹和云台重建；原 FSM 断言只在依赖头/编译面确实变化时复编。Watch 类型/符号变化须确认调试器可见性；未接硬件则不声称在线调参或机构动作验收完成。

### B5：发射职责归拢，按覆盖能力再分子批

- B5a 文件：`shooter_control.cpp/.hpp`、拟新增 `shooter_permission.cpp`、云台工程和一个最小生产发射入口夹具。移动视觉许可、转速门及其只用的辅助函数，保持 `Update` 短路求值和原帧复用。收益是发射许可可独立核对；风险是 HOLD/FIRE、锁定保持和转速门迟滞历史丢失。
- B5a 必要验收：一组真实 `ShooterCtrl` 顺序用例，覆盖禁用/在线摩擦轮制动、视觉资格被拒/恢复、大 yaw 超速关闭及持续降速放行；改前/改后同入口、同期望，再构建云台。VOFA 桩不能替代它。
- B5b（单独批准）：若需要移动拨盘恢复或热量方法，再限定 `shooter_dial.cpp`/`shooter_heat.cpp` 的具体方法集合。恢复状态不能仅按 `update_dial_recovery` 移动，必须连同三个发布路径的状态写入一起审查；轴换算助手不能复制。新增板内 helper 声明仅复用现有公式。
- 默认 `heat.enabled=false`、`dial.recovery.enabled=false`；若 B5b 涉及这些分支，只在隔离测试副本启用，并各补一条状态序列（恢复握手/超时重试，裁判热量有效/过期回退）。不以默认旁路运行当作覆盖，不改生产参数。暂不触及它们则不写这两项测试。

### B6：在原采样点显式传入数据

暂缓。

- 四个可分别批准的小边界：`ChassisCmd::update_match_task` 的 referee_match/odometry；`ChassisCtrl::update_power_budget` 的 referee；`ChassisCtrl::apply_manual_translation` 的 yaw/odometry；`ShooterCtrl::update_base_fire_gate` 的本轮 motion status。涉及相应 `.cpp/.hpp`，不触及 `RobotState`、Snapshot、协议或任务。
- 具体形式见[采样合同](CONTROL_DATA_DEPENDENCIES.md#5-显式依赖方案待批准)。原位置先执行原来的 `.read()`，只将值或 const 引用传给现有 helper；先后顺序、读取条件、新鲜度和短路表达式保持。不新增全局 DataProvider、不把所有字段扩充到一个入口结构。
- 收益：核心规则的输入在签名上可见；风险主要是意外移动采样、改时钟读取或加大栈副本。一次只做一个 helper，不能四项混合验收。
- 必要验收：底盘边界选已有 chassis 默认/正式轨迹，跟随 PID 涉及 reset 时再选 `check_chassis_command -ObserveFollowReset`；发射边界选 B5a 真实夹具。另构建受影响板一次。仅当原有时序记录无法识别所改采样点时，在原夹具增加一个定点注入观测，不另建全套并发测试。

### B7：板内状态合同解除头依赖

- B7 已在独立工作树完成。生产文件为 `gimbal_control.hpp`、`shooter_control.cpp` 和新增的 `GIMBAL/communication/control_status.hpp`。快照定义仍位于 `control_task.cpp:11–12`。主机脚本已对两个控制器要求完整快照。
- 原样迁移 `App::Onmi` 两个状态结构、原因枚举及 extern；保持符号、字段顺序、类型、对齐、快照定义和发布/读取位置。发射使用明确配置命名空间，不再为状态声明引入完整云台类。只在类型确实被多个生产单元消费时建立此头。
- 收益：发射的源码依赖直接表达为数据合同；风险是重复定义、隐含配置 alias 丢失。两板 `robot_data.hpp` 不合并，状态不迁入线上帧。
- 必要验收：类型大小/字段偏移与基线比较、云台重建和现有 gimbal 入口。若只搬声明且布局/执行不变，不为此单独新增运行测试；相关 VOFA 桩因包含变化需验证时才选 VOFA。

B1、B7、B2、B3 已完成本地验证。B4、B5 未实施，变形覆盖与发射维护范围待确认，B6 暂缓。

## 5. 必要测试选择

用户要求减少测试，本方案采用受影响路径选择，不删除历史测试、历史证据或原有期望，也不为每个辅助函数新建单元测试。

| 改动类型 | 保留的必要验证 | 不默认重复执行 |
| --- | --- | --- |
| 本轮纯文档审查 | 源码引用/链接核对、地图清单覆盖检查、文件指纹与 Git 范围检查 | 固件构建、主机运行、实机测试 |
| 同板方法分文件，规则不动 | 受影响生产入口轨迹一次前后比较；该板目标一次重建；显式编译单元核对 | 未改的另一板、通信固定帧、VOFA、全测试矩阵 |
| 原位置依赖参数化 | 受影响已有入口，必要时一个采样点注入；受影响板重建 | 无关控制器和协议 |
| 声明迁移 | 大小/偏移和编译引用核对；受影响入口/板构建 | 为字段复制另造行为测试 |
| 触及缺少覆盖的发射/变形部分 | 先补上述最小生产入口序列；改前后比较，受影响板构建 | 扩展成全模式组合、一般框架或大规模模拟 |
| 真正改变公共协议/Snapshot/共享 FSM | 超出这些批次，需要重新批准和针对性双角色验证 | 不能借本方案默认实施 |

新文件会使单 cpp 编译脚本失效。允许的脚本更新是显式列出相应生产单元，并兼容改前副本；不能用测试模型替代生产实现，不能修改原输出期望来迁就差异。二进制不相同并不自动代表失败；调用结构改变时，应核对可观察行为、内存、静态栈和目标诊断。出现新的资源或时序疑问才追加相应测量。

## 6. 人工确认内容与完成标准

B4/B5 的最小生产入口覆盖范围待定。模型来源与坐标标定确认项见[模型指南](CONTROL_MODEL_GUIDE.md#6-待人工确认清单)。不要求先补齐全部标定资料才能做不改变模型的 B1/B2 文件整理；涉及语义判断的工作保持待定。

每批完成的标准是：维护者能从入口定位本职责的计算、状态历史、数据来源及退出/复位路径；对照指纹与选定轨迹确认行为未变；能独立构建和按该批差异回退。文件变短、类数量增多或文档增多本身不构成通过。

审查轮未运行主机测试、Keil 或设备操作；该轮交付不代表代码架构重构完成。随后获批的 B1、B7、B2、B3 各自执行所在板的必要回归和目标构建，结果分别归入统一报告。实机验证待执行。

## 7. 审查轮检查记录（历史）

- 五类方法和运行成员按文本清单与源码核对，地图覆盖 165 个定义、58 个顶层运行成员；图为静态直接依赖索引，不是编译器的全程序调用图或实测执行轨迹。
- 六份变动文档检查 UTF-8、行尾空白、代码围栏、表格列数、本地链接及源码行号范围；202 处本地链接目标有效。
- 与写入前文件指纹和 Git 状态比对，仅四份新增审查文档及两处既有文档的导航说明改变；生产代码、库、参数、工程、原测试期望及既有未提交内容均保留。
- 本轮不新增/执行运行测试。后续只按批准批次选择必要验证，缺少生产路径覆盖的批次先补最小夹具，不扩展无关测试。
