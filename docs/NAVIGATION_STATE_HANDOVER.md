# SENTRY 导航上位机通讯协议交接文档（`A5 13` 纯语义版）

- **字节序与校验**：小端序（Little-Endian）；`A5` 系列帧使用 CRC-16/MODBUS（初值 `0xFFFF`，反射多项式 `0xA001`，不异或输出），低字节在前。
- **断开与联调口径**：建议上位机连续 **200 ms** 未收到有效 `A5 13` 时清目标并持续发零速度；无裁判调试模式下车端如实上报 `MatchPhase=0, LifeState=0` 并置 `nav_debug=1, nav_allowed=1`。
- **兼容说明**：现有 `A5 01 / A5 02 / A5 15` 及视觉 `52 4D` 协议保持不变；旧 `A5 12`（6 B）过渡期共存，上位机切完 `A5 13` 后通知车端关闭。

---

## 1. USB CDC 导航相关帧总表

| 帧头 | 方向 | 总长 | 频率 / 触发 | 说明 |
| --- | --- | ---: | --- | --- |
| `A5 01` | 车端 → 上位机 | 48 B | 100 Hz | 导航反馈（7 个 `f32` + 16 B 雷达），保持不变 |
| `A5 02` | 上位机 → 车端 | 16 B | ≥ 10 Hz（超时 300 ms） | 底盘速度 `vx / vy / wz`（`f32`），保持不变 |
| `A5 15` | 上位机 → 车端 | 5 B | 会话锁存（建议 20 Hz） | 变形请求 `0=NORMAL, 1=TRANSFORM`，保持不变 |
| `A5 12` | 车端 → 上位机 | 6 B | 变化即发 / 50 ms 保活 | 旧状态帧（过渡期共存，后续下线） |
| **`A5 13`** | **车端 → 上位机** | **11 B** | **变化即发 / 50 ms 保活** | **纯语义状态帧（含受击装甲板 ID，不含原始数值）** |

---

## 2. `A5 13`（11 B）字节格式

| 偏移 | 长度 | 字段名 | 位段 | 含义 |
| --- | ---: | --- | --- | --- |
| `0..1` | 2 B | `header` | 固定 | `0xA5, 0x13` |
| `2` | 1 B | `match_and_situation` | `[7:4]` / `[3:0]` | `MatchPhase` / `SituationState` |
| `3` | 1 B | `life_byte` | `[7:4]` / `[3:0]` | `LifeState` / `life_flags` |
| `4` | 1 B | `perf_byte` | `[7:4]` / `[3:0]` | `MobilityPerf` / `FirepowerPerf` |
| `5` | 1 B | `pose_and_stance` | `[7:4]` / `bit3` / `bit2` / `[1:0]` | `StanceState` / `nav_debug` / `nav_allowed` / `pose_state` |
| `6` | 1 B | `action_hints` | `bit 0..7` | 行动导向标志位 |
| `7` | 1 B | `zone_hint` | `[7:6]` / `[5:4]` / `[3:2]` / `[1:0]` | `comeback_tier` / `ally_zone_cnt` / `zone_action` / `manpower` |
| `8` | 1 B | `hurt_info` | `[7:6]` / `[5:4]` / `[3:0]` | `hurt_seq` / `hurt_type` / `hurt_armor_id` |
| `9..10` | 2 B | `crc16` | `uint16_t` LE | CRC-16/MODBUS（覆盖偏移 `0..8`） |

---

## 3. 字段语义与判定条件说明

> 以下判定条件对齐当前 `shared/decision/decision_config.hpp`、`shared/decision/state_evaluator.cpp`、`CHASSIS/communication/referee_protocol.cpp` 与 `MC_02/communication/host_communication.cpp`。所有周期时间戳新鲜度统一按 `stamp != 0 && (now_ms - stamp) < timeout_ms` 判定；括号内标出对应配置项（`P01~P35`）。

### 3.1 `MatchPhase`（`byte[2]` 高 4 位：比赛阶段）

| 值 | 名称 | 语义 | 判定条件 |
| ---: | --- | --- | --- |
| `0` | `NOT_STARTED` | 未开始或裁判赛况超时（若 `nav_debug=1 && nav_allowed=1` 为联调态） | `0x0001` 超时（`≥ 2500 ms`，`P01`）、`game_progress == 0` 或非 `0..5`；板间断联（`A5 32 ≥ 100 ms`，`P06`）时云台强制置 `0` |
| `1` | `PREP` | 准备或自检阶段 | `0x0001` 新鲜且 `game_progress` 为 `1`（准备）或 `2`（自检） |
| `2` | `COUNTDOWN` | 5 s 倒计时 | `0x0001` 新鲜且 `game_progress == 3` |
| `3` | `OPENING` | 比赛中开局抢点期 | `game_progress == 4`、`stage_remain_s != 0xFFFF`、不满足 `ENDGAME` 条件，且已过时间 `300 - stage_remain_s < 45 s`（`P10`、`P11`） |
| `4` | `MIDGAME` | 比赛中常规拉锯期 | `game_progress == 4`，不满足 `ENDGAME` 与 `OPENING` 条件（含 `stage_remain_s == 0xFFFF` 或 `> 300 s`） |
| `5` | `ENDGAME` | 比赛中残局决胜期 | `game_progress == 4`、`stage_remain_s != 0xFFFF` 且 `stage_remain_s ≤ 60 s`（`P12`；优先于 `OPENING` 判断） |
| `6` | `ENDED` | 比赛结束结算 | `0x0001` 新鲜且 `game_progress == 5` |

### 3.2 `SituationState`（`byte[2]` 低 4 位：局势优势）

> 前置门控：仅在 `MatchPhase` 为 `OPENING` / `MIDGAME` / `ENDGAME` 且局势数据（`0x0003` 或 `0x0101`）新鲜（`< 2500 ms`，`P01`）时评估；板间断联时云台强制置 `0`。

| 值 | 名称 | 语义 | 判定条件（优先用控制度差，当前 2026 回退总血量比） |
| ---: | --- | --- | --- |
| `0` | `UNKNOWN` | 非比赛阶段或局势数据无效 | 不满足前置门控；或控制度差无效且（总血量摘要无效或敌方总血量 `== 0`） |
| `1` | `AHEAD` | 己方占优 | 控制度差 `diff ≥ +30`（`P31`）；无控制度时 `hp_ratio_pct = 己方总血量 × 100 / 敌方总血量 ≥ 115%`（`P34`） |
| `2` | `EVEN` | 均势胶着 | 控制度差 `-30 < diff < +30`；无控制度时 `85% ≤ hp_ratio_pct < 115%` |
| `3` | `BEHIND` | 己方劣势 | 控制度差 `-200 < diff ≤ -30`（`P32`）；无控制度时 `hp_ratio_pct < 85%`（`P35`） |
| `4` | `CRITICAL_DEFENSE` | 严重劣势/危急 | 控制度差 `diff ≤ -200`（`P33`）；当前 2026 无控制度字段时不触发 |

*(注：`0x0003` 需先收到 `0x0201` 获取本机 `robot_id` 后才区分红蓝阵营；双方总血量汇总 1/2/3/4/7 号机器人，不含前哨站与基地。)*

### 3.3 `LifeState`（`byte[3]` 高 4 位：生命状态）

> 按表中顺序优先裁决（高优先级命中即返回）。百分比 `hp_pct = floor(hp × 100 / max_hp)`（钳位 `0..100`）。赛前（`NOT_STARTED` / `PREP`）清除 `EJECTED` 与 `REVIVE_WEAKENED` 锁存。

| 优先级 | 值 | 名称 | 语义 | 判定条件（含滞回与锁存） |
| :---: | ---: | --- | --- | --- |
| 1 | `6` | `EJECTED` | 红牌罚下/判负，本局不再参与 | 收到本机 `0x0104` 且 `level == 3`（红牌）或 `4`（判负）后锁存至赛前/新局清除（即使 `0x0201` 超时仍保持） |
| 2 | `0` | `UNKNOWN` | 裁判状态超时或板间断联 | 板间断联（`≥ 100 ms`，`P06`）；或非 `EJECTED` 且（`0x0201` 超时 `≥ 500 ms` `P02` 或 `max_hp == 0`） |
| 3 | `5` | `DEAD` | 比赛中阵亡，等待复活 | 比赛中（`OPENING` / `MIDGAME` / `ENDGAME`）且绝对血量 `hp == 0` |
| 4 | `4` | `REVIVE_WEAKENED` | 复活后虚弱，优先回补给区解除 | **进入**：比赛中发生 `prev_hp == 0 → hp > 0`，且（`hp_pct ≤ 30%` `P17` 或发射电源关闭）<br>**退出**：离开比赛阶段、进入己方补给区 RFID、发射电源持续开启 `≥ 200 ms`（`P18`），或锁存超时 `≥ 30000 ms`（`P19`） |
| 5 | `3` | `CRITICAL` | 濒死，建议撤退回血 | 非 `CRITICAL` 态：`hp_pct ≤ 25%`（`P15`）进入<br>已在 `CRITICAL` 态：`hp_pct < 45%`（`P16`）保持；`≥ 45%` 升至 `INJURED`，`≥ 85%`（`P14`）直升 `HEALTHY` |
| 6 | `2` | `INJURED` | 中低血量，可保守作战或择机补给 | `HEALTHY` 态：`hp_pct < 65%`（`P13`）跌入<br>`INJURED` 态：`hp_pct < 85%`（`P14`）保持（若 `≤ 25%` 转 `CRITICAL`）<br>冷启动/从 `UNKNOWN`/`DEAD`/`REVIVE_WEAKENED` 退出：`hp_pct < 65%` 落入 |
| 7 | `1` | `HEALTHY` | 健康，可正常进攻 | `HEALTHY` 态：`hp_pct ≥ 65%`（`P13`）保持<br>`INJURED` / `CRITICAL` 态：`hp_pct ≥ 85%`（`P14`）恢复<br>冷启动/从 `UNKNOWN`/`DEAD`/`REVIVE_WEAKENED` 退出：`hp_pct ≥ 65%` 落入 |

### 3.4 `life_flags`（`byte[3]` 低 4 位：生存并发标志）

| 位 | 掩码 | 名称 | 为 1 的语义 | 判定条件 |
| :---: | :---: | --- | --- | --- |
| `bit 0` | `0x01` | `REF_ONLINE` | 裁判核心状态在线 | 板间在线且 `0x0201` 新鲜（`< 500 ms`，`P02`）且 `max_hp > 0` |
| `bit 1` | `0x02` | `IN_SUPPLY` | 当前处于己方补给区 RFID 内 | 板间在线且 `0x0209` 有效并新鲜（`< 500 ms`，`P04`）且第一段 `bit 19`（`payload[2] bit 3`）为 `1`（`0x0201` 超时时仍单独生效） |
| `bit 2` | `0x04` | `UNDER_FIRE` | 近期受击或非补给区掉血 | `REF_ONLINE` 且满足任一：<br>① 距最近 `0x0206` 伤害事件（仅原因 `0` 装甲板受击或 `5` 撞击）`< 1500 ms`（`P08`）<br>② 距最近一次非补给区掉血（`hp < prev_hp && !in_supply`）`< 1500 ms`（`P08`） |
| `bit 3` | `0x08` | `HEALING` | 位于补给区或近期检测到涨血 | `REF_ONLINE` 且满足任一：<br>① `IN_SUPPLY == 1`<br>② 距最近一次血量上升（`hp > prev_hp`）`< 1500 ms`（`P20`） |

### 3.5 `MobilityPerf`（`byte[4]` 高 4 位：机动性能）

> 按表中顺序优先裁决（高优先级命中即返回）。

| 优先级 | 值 | 名称 | 语义 | 判定条件（含滞回） |
| :---: | ---: | --- | --- | --- |
| 1 | `0` | `UNKNOWN` | 裁判状态超时或板间断联 | 板间断联（`≥ 100 ms`，`P06`）或 `0x0201` 超时（`≥ 500 ms`，`P02`）；同时清除低缓冲能量滞回 |
| 2 | `1` | `LOCKED` | 不可移动 | 满足任一：① `power_chassis_on == 0`；② 本机黄牌窗口内（`0x0104` `level == 1/2` 后 `< 2500 ms`，`P09`）；③ 硬离线轮数 `≥ 2`（单轮反馈超时 `≥ 250 ms`，`P30`，底盘未就绪计 `4` 轮）；④ 未获自动授权（`!drive_initialized` 或遥控非自动档/离线） |
| 3 | `2` | `DEGRADED` | 机动受限 | 满足任一：① 硬离线轮数 `== 1`；② 低缓冲能量滞回锁存（`0x0202` 新鲜 `< 500 ms` `P03` 时：`< 20 J` `P21` 置位，`≥ 30 J` `P22` 清除；`0x0202` 超时清锁存）；③ 底盘功率上限 `≤ 65 W`（`P23`） |
| 4 | `4` | `BOOSTED` | 高机动能力（预留 RMUC） | 底盘功率上限 `≥ 115 W`（`P24`） |
| 5 | `3` | `NORMAL` | 正常机动能力 | 以上均不满足（即 `65 W < power_limit < 115 W` 且无断电/黄牌/轮离线/低缓冲） |

### 3.6 `FirepowerPerf`（`byte[4]` 低 4 位：火力性能）

> 由云台侧融合底盘桥接摘要与本地发射/云台健康得出；按表中顺序优先裁决。

| 优先级 | 值 | 名称 | 语义 | 判定条件（含滞回） |
| :---: | ---: | --- | --- | --- |
| 1 | `0` | `UNKNOWN` | 板间链路超时 | 板间链路超时（`≥ 100 ms`，`P06`）；同时清除弹热滞回锁存 |
| 2 | `1` | `UNAVAILABLE` | 不可发射 | **规则阻塞**（满足任一）：`LifeState` 为 `REVIVE_WEAKENED` / `DEAD` / `EJECTED`、`STATUS_VALID && !SHOOTER_POWER_ON`、`AMMO_VALID && ammo_17mm == 0`<br>**硬件/机构阻塞**（满足任一）：三摩擦轮任一离线、拨盘离线或反馈无效、拨盘堵转反转恢复中、云台 `motion_gate` 非 `NORMAL`/`TRANSFORM` |
| 3 | `2` | `CONSERVE` | 弹热紧张，建议控频/省打 | 满足任一：<br>① 热量余量滞回（优先裁判 `0x0202/0x0201`，缺失回退本地限频器估算值）：`< 25%`（`P25`）置位，`≥ 35%`（`P26`）清除<br>② 本地热量限频器阻止击发（`heat_limiter_blocking`）<br>③ 有效允许发弹量滞回：`≤ 30 发`（`P27`）置位，`> 50 发`（`P28`）清除 |
| 4 | `3` | `READY` | 正常可战火力 | 以上均不满足 |
| — | `4` | `OVERDRIVE` | 高持续火力（预留 RMUC） | 当前 RMUL 逻辑未输出 |

### 3.7 `pose_and_stance`（`byte[5]`）

| 位段 | 字段名 | 取值 / 语义 | 判定条件 |
| --- | --- | --- | --- |
| `[7:4]` | `StanceState` | 哨兵规则姿态；RMUL 固定 `0`（`UNSUPPORTED`） | 预留 RMUC 2027，当前固定写 `0` |
| `bit 3` | `nav_debug` | `1` = 无裁判导航调试模式 | 板间在线且底盘编译期配置 `navigation_debug_mode == true`；板间断联时强制置 `0` |
| `bit 2` | `nav_allowed` | `1` = 允许执行 `A5 02` 速度；`0` = 底盘忽略非零速度 | 板间在线且底盘 `MatchTaskFSM::navigation_allowed()` 为 `true`（调试模式=`drive_ready`；比赛模式需 `ALIVE && phase_fresh && hp_fresh && drive_ready && power_chassis_on && (ROUTINE \|\| HOME)`）；板间断联时强制置 `0` |
| `[1:0]` | `pose_state` | `0 = NORMAL`，`1 = 切换中/FAULT`，`2 = TRANSFORM` | 由云台本地 `motion_gate` 状态映射：`NORMAL → 0`，`TRANSFORM → 2`，其余 → `1`（板间断联时仍如实上报） |

### 3.8 `action_hints`（`byte[6]`：行动提示位）

| 位 | 掩码 | 名称 | 为 1 的语义 | 置位条件 |
| :---: | :---: | --- | --- | --- |
| `bit 0` | `0x01` | `CHASSIS_LOCKED` | 底盘锁死/断电，原地等待 | 板间在线且 `MobilityPerf == LOCKED` |
| `bit 1` | `0x02` | `CHASSIS_DEGRADED` | 底盘受限，降速并关小陀螺 | 板间在线且 `MobilityPerf == DEGRADED` |
| `bit 2` | `0x04` | `FIRE_RULE_BLOCKED` | 规则禁火 | 板间在线且命中 3.6 中“规则阻塞”任一条件（可与 `bit 4` 同时置位） |
| `bit 3` | `0x08` | `FIRE_RESOURCE_LOW` | 弹热资源紧张 | 板间在线、未进入 `UNAVAILABLE`，且 `FirepowerPerf == CONSERVE` |
| `bit 4` | `0x10` | `FIRE_HW_FAULT` | 发射硬件故障或云台切换阻塞 | 板间在线且命中 3.6 中“硬件/机构阻塞”任一条件（可与 `bit 2` 同时置位） |
| `bit 5` | `0x20` | `VISION_LOCKED` | 视觉在线且已锁定目标 | 独立于板间链路；视觉下行在线（`< 100 ms`）且 `vision.has_ref()` 为 `true` |
| `bit 6` | `0x40` | `CHASSIS_LINK_OK` | `1` = 板间链路正常；**`0` = 断联，须立即停车** | `bridge.timestamp != 0` 且 `now_ms - bridge.timestamp < 100 ms`（`P06`） |
| `bit 7` | `0x80` | `RESERVED` | 保留 | 固定为 `0` |

### 3.9 `zone_hint`（`byte[7]`：场地与态势提示）

> 前置门控：非比赛阶段（非 `OPENING`/`MIDGAME`/`ENDGAME`）、局势数据超时（`≥ 2500 ms`，`P01`）或板间断联（`≥ 100 ms`，`P06`）时整字节固定为 `0x00`。

| 位段 | 字段名 | 取值 | 判定条件 |
| --- | --- | --- | --- |
| `[7:6]` | `comeback_tier` | `0`=无，`1`=落后档1，`2`=落后档2 | 仅控制度差有效时判定：`diff ≤ -400` → `2`，`diff ≤ -200` → `1`，否则 `0`（当前 2026 固定 `0`） |
| `[5:4]` | `ally_zone_cnt` | 己方占领控制区数 `0..3` | 仅控制区信息有效时取 `ally_zone_count & 0x03`（当前 2026 固定 `0`） |
| `[3:2]` | `zone_action` | `0`=无/未知，`1`=抢点，`2`=守点，`3`=补防 | 按优先级：<br>① `SituationState == CRITICAL_DEFENSE` → `3`（补防）<br>② `AHEAD && zones_valid && ally_zone_cnt ≥ 2` → `2`（守点）<br>③ `OPENING` 或（`BEHIND && (!zones_valid \|\| ally_zone_cnt < 2)`）→ `1`（抢点）<br>④ 其余 → `0` |
| `[1:0]` | `manpower` | `0`=未知，`1`=多打少，`2`=均势，`3`=少打多 | `hp_summary_valid`（已收 `0x0003` 且有 `robot_id`）时比较双方存活数（1/2/3/4/7 号）：`ally > enemy` → `1`，`==` → `2`，`<` → `3`；否则 `0` |

### 3.10 `hurt_info`（`byte[8]`：受击装甲板与伤害类型）

> 数据来自裁判 `0x0206`（仅处理 `reason = 0` 弹丸击打与 `reason = 5` 撞击）。无近期受击、距离最近一次受击 `≥ 1500 ms`（`P08`）或板间断联（`≥ 100 ms`，`P06`）时整字节固定为 **`0x0F`**。每次有效受击都会刷新 `1500 ms` 计时并递增 `hurt_seq`，即使连续击打同一块装甲板也会因字节变化触发 `A5 13` 立即发送。

| 位段 | 字段名 | 取值 / 语义 | 说明 |
| --- | --- | --- | --- |
| `[7:6]` | `hurt_seq` | `0..3` | 受击事件滚动序号低 2 位（每发生一次有效受击自增 1，过期/断联置 `0`） |
| `[5:4]` | `hurt_type` | `0`=无/过期，`1`=弹丸击打装甲板，`2`=装甲板撞击，`3`=预留 | 由 `0x0206` 的 `HP_deduction_reason` 映射（`0 → 1`，`5 → 2`） |
| `[3:0]` | `hurt_armor_id` | `0..14`=受击装甲板 ID，`0xF`=无/过期 | 取自 `0x0206` 的 `armor_id` 字段（哨兵常见 `0..3`） |

---

## 4. 测试向量

```text
# 无近期受击（hurt_info = 0x0F, CRC16 = 0x6D9A）
A5 13 41 13 33 04 40 01 0F 9A 6D

# 装甲板 2 被弹丸击中（seq=1, type=1, armor_id=2 -> hurt_info = 0x52, UNDER_FIRE=1, CRC16 = 0xF25B）
A5 13 41 15 33 04 40 01 52 5B F2
```
*(其余字段含义：`MIDGAME + AHEAD`、`HEALTHY + REF_ONLINE|IN_SUPPLY`（受击示例含 `UNDER_FIRE`）、`NORMAL + READY`、`nav_allowed=1 + pose=NORMAL`、`CHASSIS_LINK_OK=1`、`manpower=多打少`)*

---

## 5. 后续改进预留（暂未执行）

- **净化 `UNDER_FIRE` 判定**：当前 `life_flags.UNDER_FIRE` 仍保留 `!in_supply && hp < prev_hp` 掉血兜底；后续如需彻底避免黄牌/超功率等自身扣血误报受击，可改为仅依据裁判 `0x0206` 伤害原因字段（`hurt_info` 已严格仅来自 `0x0206`）。
- **已落地说明**：受击装甲板 ID 上报（`A5 13` 由 `10 B` 扩为 `11 B`，板间 `A5 32` 复用原 2 B `reserved` 保持 `98 B raw` 不变）已实现，上位机需按 `11 B` 新格式同步升级。
