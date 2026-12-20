# SENTRY 导航与行为树状态通讯交接文档（RMUL 2027 3V3 · `A5 13` 纯语义版）

> **代码基线**：`main@bee04773143c0910108bc79dbbf397fda96ebc95` → 分支 `codex/feat-rmul-decision-system`
>
> **适用硬件**：`CHASSIS`（STM32F407，`Board_C_F407`）+ `MC_02`（STM32H723，`tank_gimbal`）；**不含 `GIMBAL/`（F427）适配**
>
> **裁判协议基线**：2026 V1.1.0（已做三层解耦，后续升级 2027 仅就地替换 `CHASSIS/communication/referee_protocol.cpp`，**本文档 USB `A5 13` 与板间 `A5 32` 协议无需变更**）
>
> **定位**：面向导航 / 行为树（BT）上位机开发者的对接与联调交接文档

---

## 1. 本次变更速览（上位机需要知道的 4 件事）

1. **新增 `A5 13`（10 B 纯语义状态帧）**：车端 → 上位机，状态变化立即发送、稳态 **20 Hz（50 ms）** 保活。**帧内不含任何血量/热量/缓冲/发弹量等原始数值**，全部为下位机翻译好的枚举与布尔标志，上位机 BT 直接消费即可。
2. **保留原有导航与视觉帧完全不变**：`A5 01`（48 B 里程计/雷达）、`A5 02`（16 B 速度下行）、`A5 15`（5 B 机构变形请求），以及 `main@bee0477` 的新 RM 视觉 `52 4D`（A/B 200 Hz 上行 + 29 B 下行）。
3. **旧 `A5 12`（6 B）暂默认共存过渡**：开关位于 [host_communication.cpp](file:///D:/RMCODE/SENTRY-worktrees/feat-rmul-decision-system/MC_02/communication/host_communication.cpp) 中的 `constexpr bool kEnableLegacyA512 = true;`。上位机完全切到 `A5 13` 后改为 `false` 即可一键移除。
4. **`navigation_debug_mode = true`（无裁判实车联调）如实上报**：不伪造 `MIDGAME / HEALTHY`，而是上报 `MatchPhase = NOT_STARTED (0)`、`LifeState = UNKNOWN (0)`，并置位 `nav_debug = 1`、`nav_allowed = 1`。上位机 BT 看到 `nav_debug == 1 && nav_allowed == 1` 即可放行导航调试。

---

## 2. USB CDC 全量帧总表

| 帧头 | 方向 | 总长 | 频率 / 触发 | 校验多项式 | 说明 |
| --- | --- | ---: | --- | --- | --- |
| `A5 01` | 车端 → 上位机 | 48 B | 100 Hz（10 ms） | `0xA001`（MODBUS） | 导航反馈（7 个 `f32` + 16 B 雷达），原样保持 |
| `A5 02` | 上位机 → 车端 | 16 B | ≥ 10 Hz（超时 300 ms） | `0xA001`（MODBUS） | 底盘速度 `vx / vy / wz`，原样保持 |
| `A5 15` | 上位机 → 车端 | 5 B | 会话锁存（建议 20 Hz 重发） | `0xA001`（MODBUS） | 机构变形请求 `0=NORMAL, 1=TRANSFORM`，原样保持 |
| `A5 12` | 车端 → 上位机 | 6 B | 变化即发 / 50 ms 保活 | `0xA001`（MODBUS） | **旧状态帧（过渡期共存，待退场）** |
| **`A5 13`** | **车端 → 上位机** | **10 B** | **变化即发 / 50 ms 保活** | **`0xA001`（MODBUS）** | **新增：行为树纯语义状态帧（本文主角）** |
| `52 4D 01` | 车端 → 视觉 | 47 B | 200 Hz | `0x8408` | RM 视觉 A 包（小云台姿态 + 弹速），原样保持 |
| `52 4D 02` | 车端 → 视觉 | 58 B | 200 Hz（与 A 错相） | `0x8408` | RM 视觉 B 包（大 Yaw HI12 + 编码器），原样保持 |
| `52 4D` | 视觉 → 车端 | 29 B | 按视觉帧率 | `0x8408` | RM 视觉控制下行，原样保持 |

- 字节序：全部为**小端序（Little-Endian）**。
- `A5 13` 校验：CRC-16/MODBUS（初值 `0xFFFF`，反射多项式 `0xA001`，不异或输出），覆盖偏移 `0..7`，低字节在前写入偏移 `8..9`。
- 建议上位机接收超时：连续 **200 ms** 未收到有效 `A5 13` 视为状态断链，清导航目标并持续发零速度。

---

## 3. `A5 13`（10 B 纯语义状态帧）逐字节格式

| 偏移 | 大小 | 字段名 | 位段拆分 | 编码含义 |
| --- | ---: | --- | --- | --- |
| `0..1` | 2 B | `header` | 固定 | `0xA5, 0x13` |
| `2` | 1 B | `match_and_situation` | `[7:4]` `MatchPhase`<br>`[3:0]` `SituationState` | 比赛阶段（0..6）<br>局势优势（0..4） |
| `3` | 1 B | `life_byte` | `[7:4]` `LifeState`<br>`[3:0]` `life_flags` | 生命状态（0..6）<br>4 bit 并发存活简标 |
| `4` | 1 B | `perf_byte` | `[7:4]` `MobilityPerf`<br>`[3:0]` `FirepowerPerf` | 机动性能（0..4）<br>火力性能（0..4） |
| `5` | 1 B | `pose_and_stance` | `[7:4]` `StanceState`<br>`bit 3` `nav_debug`<br>`bit 2` `nav_allowed`<br>`[1:0]` `pose_state` | RMUL 固定 `0`（预留 RMUC）<br>底盘导航调试模式标志<br>底盘导航许可（为 0 时发速度无效）<br>云台机构状态（`0=NORMAL, 1=SWITCH/FAULT, 2=TRANSFORM`） |
| `6` | 1 B | `action_hints` | `bit 0..7` | 8 个行动导向标志位（见 4.6 节） |
| `7` | 1 B | `zone_hint` | `[7:6]` `comeback_tier`<br>`[5:4]` `ally_zone_cnt`<br>`[3:2]` `zone_action`<br>`[1:0]` `manpower` | 逆风档（0/1/2）<br>己方占领控制区数（0..3）<br>场地动作提示（0..3）<br>存活人数态势（0..3） |
| `8..9` | 2 B | `crc16` | `uint16_t` LE | CRC-16/MODBUS（覆盖偏移 `0..7`） |

---

## 4. 各个状态完整说明

### 4.1 `MatchPhase`（`byte[2]` 高 4 位，比赛阶段）

| 值 | 名称 | 触发条件（底盘侧） | 上位机 BT 建议动作 |
| ---: | --- | --- | --- |
| `0` | `NOT_STARTED` | 裁判 `0x0001` 超时（> 2500 ms）或 `game_progress == 0` | 若 `nav_debug == 1 && nav_allowed == 1` 则进入联调；否则原地待机 |
| `1` | `PREP` | `game_progress == 1`（准备）或 `2`（自检） | 原地待机，初始化地图/黑板 |
| `2` | `COUNTDOWN` | `game_progress == 3`（5 s 倒计时） | 零速度准备出发 |
| `3` | `OPENING` | 比赛中且已进行时间 `< 45 s`（基于总时长 `300 s`） | 开局抢点期，优先抢控制区 |
| `4` | `MIDGAME` | 比赛中且不处于 `OPENING` / `ENDGAME` | 常规拉锯/作战 |
| `5` | `ENDGAME` | 比赛中且剩余时间 `<= 60 s` | 残局决胜期（守优势或激进反抢） |
| `6` | `ENDED` | `game_progress == 5`（结算） | 立刻停车，结束任务 |

> 注：若 `0x0001` 中 `stage_remain_s == 0xFFFF`（无效），比赛中跳过 `OPENING/ENDGAME` 直接报 `MIDGAME`。

### 4.2 `SituationState`（`byte[2]` 低 4 位，局势状态）

| 值 | 名称 | 触发条件（底盘侧） | 说明 |
| ---: | --- | --- | --- |
| `0` | `UNKNOWN` | 非比赛阶段，或 `0x0003/0x0101` 无效/过期 | 2026 协议无控制度差，未收到有效 `0x0003` 时默认此值 |
| `1` | `AHEAD` | 控制度差 `>= +30`，或无控制度时己方/敌方有效总血量比 `>= 115%` | 优势，可稳健控场 |
| `2` | `EVEN` | 有效局势下的中间胶着区间 | 均势拉锯 |
| `3` | `BEHIND` | 控制度差 `<= -30`，或无控制度时血量比 `< 85%` | 劣势，建议积极抢点/反扑 |
| `4` | `CRITICAL_DEFENSE` | 控制度差 `<= -200`（预留 RMUL 2027 逆风 1 档线） | 严重劣势/危急 |

### 4.3 `LifeState`（`byte[3]` 高 4 位，生命状态）

| 值 | 名称 | 进入 / 滞回退出条件 | 上位机 BT 建议动作 |
| ---: | --- | --- | --- |
| `0` | `UNKNOWN` | 裁判 `0x0201` 超时（> 500 ms）或板间断联（> 100 ms） | 除非 `nav_debug == 1`，否则停车待机 |
| `1` | `HEALTHY` | 血量 `>= 65%`（从 `INJURED` 恢复需 `>= 75%`） | 正常积极作战 |
| `2` | `INJURED` | `31% ~ 64%`（滞回区 `65% ~ 74%` 保持） | 保守作战，视局势择机补给 |
| `3` | `CRITICAL` | 血量 `<= 30%`（回升需 `>= 45%` 离开） | 强建议撤退到己方补给区回血 |
| `4` | `REVIVE_WEAKENED` | 比赛中 `DEAD → HP > 0` 且 `(hp_pct <= 30% \|\| 发射口断电)` 进入；**踩到己方补给区 RFID / 发射口通电满 200 ms / 锁存满 30 s** 任一即解除 | **优先去己方补给区解虚弱，避免纠缠与抢控制区** |
| `5` | `DEAD` | 比赛中 `hp == 0`（绝对值严格判定） | 原地等待复活，清目标点 |
| `6` | `EJECTED` | 收到自身红牌/判负（`0x0104 level=3/4`），本局锁存至新比赛清零 | 彻底停机 |

### 4.4 `life_flags`（`byte[3]` 低 4 位，生存并发简标）

| 位 | 掩码 | 名称 | 为 1 的含义 | 置位 / 清除规则 |
| :---: | :---: | --- | --- | --- |
| `bit 0` | `0x01` | `REF_ONLINE` | 底盘裁判 `0x0201` 在线 | `vitals` 年龄 `< 500 ms` 置 1，否则 0 |
| `bit 1` | `0x02` | `IN_SUPPLY` | 正处于己方补给区 RFID | 2026 `0x0209 bit 19` 新鲜有效时置 1 |
| `bit 2` | `0x04` | `UNDER_FIRE` | 近期正挨打 / 掉血 | `0x0206` 装甲受击/撞击，或非补给区掉血，保持 `1500 ms` |
| `bit 3` | `0x08` | `HEALING` | 正在回血或位于补给区 | `IN_SUPPLY == 1`，或检测到涨血，保持 `1500 ms` |

### 4.5 `MobilityPerf`（`byte[4]` 高 4 位）与 `FirepowerPerf`（`byte[4]` 低 4 位）

**机动性能 `MobilityPerf`（底盘评估）**：

| 值 | 名称 | 进入 / 退出条件 |
| ---: | --- | --- |
| `0` | `UNKNOWN` | 裁判 `0x0201` 超时或板间断联 |
| `1` | `LOCKED` | 底盘断电 / 黄牌后 `2500 ms` 内 / 硬离线轮数 `>= 2` / 遥控未授权自动 |
| `2` | `DEGRADED` | 离线轮数 `== 1` / 缓冲 `< 20 J`（`>= 30 J` 恢复）/ 功率上限 `<= 65 W` |
| `3` | `NORMAL` | 供电正常、四轮在线、缓冲健康、功率在 `(65 W, 115 W)` |
| `4` | `BOOSTED` | 功率上限 `>= 115 W`（预留 RMUC 移动姿态） |

**火力性能 `FirepowerPerf`（`MC_02` 发上行帧前就地融合）**：

> 注：按定稿已去除 `PERM_LOCKED`，2026 协议下发射口断电统一归入 `UNAVAILABLE`。

| 值 | 名称 | 进入 / 退出条件 |
| ---: | --- | --- |
| `0` | `UNKNOWN` | 底盘 → `MC_02` 板间链路超时（`> 100 ms`） |
| `1` | `UNAVAILABLE` | `LifeState ∈ {REVIVE_WEAKENED, DEAD, EJECTED}` / 发射口断电 / **允许发弹量有效且为 0** / 任一摩擦轮离线 / 拨盘离线或卡弹恢复中 / 云台 `PoseFSM` 切换中或 `FAULT` |
| `2` | `CONSERVE` | 热量余量 `< 25%`（`>= 35%` 恢复）/ 本地 `ShooterHeatLimiter` 已限停 / 允许发弹量 `<= 50` 发（`> 80` 发恢复） |
| `3` | `READY` | 机构在线、无规则禁火、弹热余量健康 |
| `4` | `OVERDRIVE` | 预留 RMUC 进攻/强化进攻姿态（RMUL 当前恒不进入） |

### 4.6 `pose_and_stance`（`byte[5]`）、`action_hints`（`byte[6]`）与 `zone_hint`（`byte[7]`）

**`pose_and_stance`（`byte[5]`）**：
- `[7:4]` `StanceState`：RMUL 2027 固定为 `0`（`UNSUPPORTED`），预留给 RMUC 2027。
- `bit 3` `nav_debug`：`1` = 底盘处于 `navigation_debug_mode`（无裁判联调）。
- `bit 2` `nav_allowed`：`1` = 底盘允许执行上位机 `A5 02` 速度请求；`0` 时下发非零速度会被底盘忽略并置零。
- `[1:0]` `pose_state`：`0 = NORMAL`、`1 = SWITCHING/FAULT`、`2 = TRANSFORM`。

**`action_hints`（`byte[6]`，行动导向位）**：

| 位 | 掩码 | 名称 | 为 1 的含义与 BT 处理建议 |
| :---: | :---: | --- | --- |
| `bit 0` | `0x01` | `CHASSIS_LOCKED` | 底盘锁死/断电，原地等待勿强行规划路径 |
| `bit 1` | `0x02` | `CHASSIS_DEGRADED` | 底盘受限（单轮离线/低缓冲/低功率），降速、关小陀螺 |
| `bit 2` | `0x04` | `FIRE_RULE_BLOCKED` | 规则禁火（虚弱/阵亡/罚下/发射断电/允许发弹量=0） |
| `bit 3` | `0x08` | `FIRE_RESOURCE_LOW` | 弹热紧张（热量或允许发弹量进入 `CONSERVE`） |
| `bit 4` | `0x10` | `FIRE_HW_FAULT` | 发射硬件或机构故障（摩擦轮离线/拨盘离线或卡弹/云台切换中） |
| `bit 5` | `0x20` | `VISION_LOCKED` | 视觉当前在线且已锁到目标 |
| `bit 6` | `0x40` | `CHASSIS_LINK_OK` | **为 0 表示底盘 ↔ 云台板间串口断联（> 100 ms），立即停车！** |
| `bit 7` | `0x80` | `RESERVED` | 固定为 0 |

**`zone_hint`（`byte[7]`，场地与态势提示）**：
- `[7:6]` `comeback_tier`：`0`=无、`1`=控制度落后 ≥ 200、`2`=落后 ≥ 400（2026 无控制度时固定 0）。
- `[5:4]` `ally_zone_cnt`：己方占领控制区数 `0..3`（2026 无控制区编码时固定 0）。
- `[3:2]` `zone_action`：`0`=无/未知、`1`=抢点、`2`=守点、`3`=补防。
- `[1:0]` `manpower`：`0`=未知、`1`=己方多打少、`2`=均势、`3`=己方少打多（来自 2026 `0x0003`）。

---

## 5. 报文向量与行为树典型决策树

### 5.1 实测 Golden 向量
主机单测 `tests/decision_test.cpp` 输出的标准合法 `A5 13` 帧：
```text
MIDGAME + AHEAD + HEALTHY(REF_ONLINE|IN_SUPPLY) + NORMAL + READY + nav_allowed + NORMAL pose + CHASSIS_LINK_OK + manpower_ahead:
A5 13 41 13 33 04 40 01 9C DA
```
*(偏移拆解：`A5 13` 头、`41` 阶段4/局势1、`13` 生命1/简标0x3、`33` 机动3/火力3、`04` 姿态0/nav_allowed=1/pose=0、`40` CHASSIS_LINK_OK=1、`01` manpower=1、`9C DA` MODBUS CRC16 低字节在前)*

### 5.2 推荐行为树（BT）优先级

```text
Root (Selector)
├─ [!CHASSIS_LINK_OK] ─────────────────────────────────────────────────────▶ StopAndAlert (板间断联)
├─ [nav_debug && nav_allowed] ─────────────────────────────────────────────▶ DebugNavigation (无裁判联调放行)
├─ [!nav_allowed 或 MatchPhase ∈ {NOT_STARTED,PREP,COUNTDOWN,ENDED}
│   或 LifeState ∈ {UNKNOWN,DEAD,EJECTED}] ────────────────────────────────▶ IdleStop
├─ [LifeState == REVIVE_WEAKENED] ─────────────────────────────────────────▶ GoAllySupplyZone (踩 RFID 解虚弱)
├─ [LifeState == CRITICAL] ────────────────────────────────────────────────▶ RetreatToSupplyZone (撤退回血)
├─ [MobilityPerf == LOCKED] ───────────────────────────────────────────────▶ HoldPosition (等断电结束)
├─ [FirepowerPerf == UNAVAILABLE]
│   ├─ [action_hints.FIRE_HW_FAULT] ───────────────────────────────────────▶ PureZoneCaptureAndScout
│   └─ 否则 (规则禁火/无弹) ───────────────────────────────────────────────▶ TacticalCoverAndWait
├─ [FirepowerPerf == CONSERVE 或 MobilityPerf == DEGRADED] ────────────────▶ DefensiveHold (保守架点/降速)
└─ [HEALTHY/INJURED && READY && NORMAL]
    ├─ [MatchPhase == OPENING] ────────────────────────────────────────────▶ RushPrimaryControlZone
    ├─ [SituationState ∈ {BEHIND,CRITICAL_DEFENSE} 或 MatchPhase==ENDGAME] ▶ AggressiveContestZone
    └─ 否则 ───────────────────────────────────────────────────────────────▶ PatrolAndEngage
```

---

## 6. Python 上位机解析参考代码

```python
import struct

def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc

def decode_a513(frame: bytes) -> dict | None:
    if len(frame) != 10 or frame[0] != 0xA5 or frame[1] != 0x13:
        return None
    recv_crc, = struct.unpack_from("<H", frame, 8)
    if recv_crc != crc16_modbus(frame[:8]):
        return None

    ms, life, perf, ps, hints, zone = frame[2:8]
    return {
        "match_phase": (ms >> 4) & 0x0F,
        "situation": ms & 0x0F,
        "life_state": (life >> 4) & 0x0F,
        "ref_online": bool(life & 0x01),
        "in_supply": bool(life & 0x02),
        "under_fire": bool(life & 0x04),
        "healing": bool(life & 0x08),
        "mobility": (perf >> 4) & 0x0F,
        "firepower": perf & 0x0F,
        "stance": (ps >> 4) & 0x0F,
        "nav_debug": bool(ps & 0x08),
        "nav_allowed": bool(ps & 0x04),
        "pose_state": ps & 0x03,
        "chassis_locked": bool(hints & 0x01),
        "chassis_degraded": bool(hints & 0x02),
        "fire_rule_blocked": bool(hints & 0x04),
        "fire_resource_low": bool(hints & 0x08),
        "fire_hw_fault": bool(hints & 0x10),
        "vision_locked": bool(hints & 0x20),
        "chassis_link_ok": bool(hints & 0x40),
        "comeback_tier": (zone >> 6) & 0x03,
        "ally_zone_cnt": (zone >> 4) & 0x03,
        "zone_action": (zone >> 2) & 0x03,
        "manpower": zone & 0x03,
    }
```

---

## 7. 车端联调速查（板间 `A5 32` 与判断参数 `P01~P35`）

### 7.1 板间串口变更摘要（`CHASSIS USART6` ↔ `MC_02 USART1`）
- **波特率**：统一提速至 **`460800 baud`**（8 ms 周期下 `A5 32` 占 2.17 ms / 27.1%，`A5 31` 占 1.78 ms / 22.2%）。
- **`A5 32` 长度**：`134 B raw` 压缩为 **`98 B raw / 100 B wire`**（原 48 B `RefereeData` + 8 B `TaskStatus` 替换为 **20 B `ChassisDecisionBridge`**）。
- **云台透明回填**：`MC_02` 收到 `ChassisDecisionBridge` 后自动回填 `sentry_data.referee`（供 `ShooterCtrl` 原有热量限频零改动消费），并发布 `sentry_data.shooter_ammo`（**仅新增 `ammo_valid && ammo_17mm == 0` 禁止拨弹**）。
- **`A5 31`（云台 → 底盘）**：保持 **80 B raw / 82 B wire** 零增长。

### 7.2 当前 2026 V1.1.0 协议覆盖与已知限制
- 已接入 `0x0001`、`0x0003`、`0x0101`、`0x0104`、`0x0201`、`0x0202`、`0x0206`、`0x0207`、`0x0208`、`0x0209` 及既有 `0x0301/0x02A0`。
- **已知限制**：
  - 2026 `0x0003` 不含控制度差，因此 `SituationState` 暂按全队血量比（`P34/P35`）评估；
  - 2026 `0x0101` 不含 RMUL 3 控制区编码，`ally_zone_cnt` 暂为 `0`；
  - 2026 `0x0104` 判罚 `level` 语义（`1=双方黄牌, 2=黄牌, 3=红牌, 4=判负`）待实机裁判系统核实；
  - 未来切换 2027 裁判协议时，**只需就地替换 `CHASSIS/communication/referee_protocol.cpp`**，本文档中 `A5 13` 与 `A5 32` 保持 0 改动。

### 7.3 判断参数速查表（位于 `shared/decision/decision_config.hpp`）

| 编号 | 字段名 | 默认值 | 说明 |
| :---: | --- | ---: | --- |
| `P01~P05` | `match / vitals / power_heat / rfid / ammo` 超时 | `2500 / 500 / 500 / 500 / 500 ms` | 各裁判字段独立新鲜度 |
| `P06 / P07` | `chassis_link / host_vel` 超时 | `100 / 300 ms` | 板间断联 / 上位机速度超时 |
| `P08 / P09` | `under_fire / yellow_card` 保持 | `1500 / 2500 ms` | 受击与黄牌断电保持窗口 |
| `P10~P12` | `rmul_match_total / opening / endgame` | `300 / 45 / 60 s` | 比赛阶段划分 |
| `P13~P16` | `hp_injured_enter / healthy_recover / critical_enter / injured_recover` | `65 / 75 / 30 / 45 %` | 生命状态双阈值滞回 |
| `P17~P20` | `revive_weak_hp_max / shooter_on_confirm / timeout / healing_window` | `30% / 200 ms / 30000 ms / 1500 ms` | 极简虚弱锁存与回血窗口 |
| `P21~P24` | `buffer_low_enter / recover / power_degraded / boosted` | `20 / 30 J / 65 / 115 W` | 机动性能阈值 |
| `P25~P28` | `heat_conserve / ready / ammo_low / ready` | `25 / 35 % / 50 / 80 发` | 火力资源滞回阈值（`P29` 已随 `PERM_LOCKED` 移除） |
| `P30` | `wheel_hard_offline_ms` | `250 ms` | 轮电机硬离线阈值 |
| `P31~P35` | `ctrl_diff_ahead / behind / critical / hp_ratio_ahead / behind` | `30 / -30 / -200 / 115% / 85%` | 局势判定阈值 |
