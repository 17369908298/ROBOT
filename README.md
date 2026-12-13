# SENTRY

基于 STM32 与 FreeRTOS 的嵌入式机器人软件仓库。

[工程概览](#工程概览) · [软件组织](#软件组织) · [目录导航](#目录导航) · [技术栈](#技术栈) · [代码约定](#代码约定) · [文档索引](#文档索引)

## 工程概览

仓库中有三个主要 Keil 工程。CHASSIS 和 GIMBAL 分别集成各自的板级库，MC_02 延续 GIMBAL 的应用组织，使用独立的平台工程。

| 工程 | Keil Target | 平台系列 | 应用角色宏 | 阅读入口 |
| --- | --- | --- | --- | --- |
| [CHASSIS](CHASSIS/) | `Board_C_F407` | STM32F4 | `SENTRY_CHASSIS` | [工程清单](CHASSIS/MDK-ARM/Board_C_F407.uvprojx) · [板级库](CHASSIS/user/core/README.md) |
| [GIMBAL](GIMBAL/README.md) | `Hero_gimbal` | STM32F4 | `SENTRY_GIMBAL` | [工程清单](GIMBAL/MDK-ARM/Hero_gimbal.uvprojx) · [板级库](GIMBAL/user/core/README.md) |
| [MC_02](MC_02/README.md) | `tank_gimbal` | STM32H7 | `SENTRY_GIMBAL` | [工程清单](MC_02/MDK-ARM/tank_gimbal.uvprojx) · [板级库](MC_02/user/core/README.md) |

[shared](shared/README.md) 保存多工程引用的公共应用源码，由各 Target 分别编译。

> [!NOTE]
> GIMBAL 和 MC_02 具有相同的应用角色宏。引用某份源码时，请同时给出仓库相对路径与 Target 名称，便于区分两个平台。

### 从哪里读起

| 想了解的内容 | 建议阅读顺序 |
| --- | --- |
| 仓库各目录的职责 | [软件组织](#软件组织) → [目录导航](#目录导航) |
| 两个平台的关系 | [GIMBAL](GIMBAL/README.md) → [MC_02](MC_02/README.md) → [迁移记录](docs/MC_02_GIMBAL_MIGRATION_PLAN.md) |
| 公共定义的归属 | [公共代码](shared/README.md) → 对应工程的 `communication/` 和 `user/core/` 说明 |
| 板级库原有的分层 | [CHASSIS 库](CHASSIS/user/core/README.md) · [GIMBAL 库](GIMBAL/user/core/README.md) · [MC_02 库](MC_02/user/core/README.md) |

## 软件组织

图中的箭头表示源码归属或工程引用。三个 Target 各自形成编译上下文，公共源码在该上下文中解析头文件和条件编译宏。

```mermaid
flowchart TB
    C["CHASSIS"] --> CA["CHASSIS 应用目录"]
    G["GIMBAL"] --> GA["GIMBAL 应用目录"]
    M["MC_02"] --> MA["MC_02 应用目录"]
    C --> S["根目录 shared"]
    G --> S
    M --> S
    C --> CL["CHASSIS/user/core"]
    G --> GL["GIMBAL/user/core"]
    M --> ML["MC_02/user/core"]
    G -.->|部分源文件| CL
```

下表按源码的归属范围列出主要职责。

| 范围 | 主要职责 | 代码归属 |
| --- | --- | --- |
| 工程应用 | 声明本工程的应用入口、数据类型和配置 | 各工程的 `RtosTask/`、`communication/` 等目录 |
| 公共应用 | 表达不同工程共同使用的定义和实现 | 根目录 [shared/](shared/README.md) |
| 板级集成 | 整合本工程的封装库、生成代码、驱动和中间件 | 各工程的 `user/core/`、`Core/`、`Drivers/`、`Middlewares/` 等目录 |

图中虚线表示一处跨目录引用。GIMBAL 的工程清单中有部分板级源文件来自 CHASSIS，两个目录仍分别保留各自的库。详见 [GIMBAL 的软件架构](GIMBAL/README.md#软件架构)。

### 区分三个常见名称

- `Core/` 是 CubeMX 工程中的源码与头文件目录。
- `user/core/` 是工程内的 MechaCore 库，包含 `Alg`、`BSP`、`HAL`、`APP` 等子目录。
- `shared/` 位于仓库根目录，由多个工程显式引用。

## 目录导航

```text
SENTRY/
├── CHASSIS/                独立板级工程
├── GIMBAL/                 原平台应用工程
├── MC_02/                  新平台迁移工程
├── shared/                 公共应用源码
├── docs/                   架构资料与迁移记录
├── tools/                  开发辅助脚本
├── tests/                  主机侧代码与夹具
├── yaw_id/                 独立实验工程
├── gimbal-lqr-eso-main/    专项研究资料
└── AGENTS.md               仓库维护约定
```

### 工程目录中的文件

| 文件或目录 | 提供的信息 |
| --- | --- |
| `*.ioc` | STM32CubeMX 工程元数据、生成工具记录 |
| `MDK-ARM/*.uvprojx` | Keil Target、源文件路径、编译器选择、宏和头文件搜索路径 |
| `Core/Inc/`、`Core/Src/` | 生成框架的声明、实现以及用户代码区域 |
| `Drivers/`、`Middlewares/` | 供应商驱动及中间件源码 |
| `USB_DEVICE/` | USB Device 的应用和平台集成目录 |
| `user/core/README.md` | 板级库自己的目录说明与接口背景 |

### 独立资料

`yaw_id/` 和 `gimbal-lqr-eso-main/` 各自保留独立的资料。本文的工程对照表只覆盖 CHASSIS、GIMBAL 和 MC_02。

## 技术栈

| 范围 | 仓库中的技术与记录 |
| --- | --- |
| 语言 | C 与 C++，迁移记录中注明 C++17 |
| 平台支持 | STM32 HAL、CMSIS |
| 实时系统 | FreeRTOS、CMSIS-RTOS2 |
| 工程描述 | STM32CubeMX、Keil MDK |
| 编译器 | 三份主要工程的 `pCCUsed` 字段均记录 Arm Compiler 6.21 |

上述版本来自已提交的工程描述和迁移记录。工作站实际安装的工具版本可能不同。

## 代码约定

- **明确归属。** 工程局部类型和硬件实现留在所属工程。跨工程共用的应用定义放在 [shared/](shared/README.md)。
- **保留板级差异。** 各 `user/core/` 独立集成。相同的文件名或相同的源码内容只能说明当前相似，不能说明两者共用同一份实现。
- **写清语义。** 名称体现状态和物理量，单位、坐标系、采样点及复位条件随所属定义说明。缺乏依据时标注待核实。
- **区分配置和状态。** 源码中的默认值、工作区的本地取值与运行时状态各有来源，引用时注明上下文。
- **区分生成区和手写区。** CubeMX 文件可能保留用户代码段。文件所在目录只说明来源范围，具体内容以源码为准。

## 文档索引

| 文档 | 适用范围 |
| --- | --- |
| [GIMBAL 工程说明](GIMBAL/README.md) | 原平台工程组织与跨目录引用 |
| [MC_02 工程说明](MC_02/README.md) | 迁移后的工程组织与平台差异 |
| [公共代码说明](shared/README.md) | 多 Target 共享源码及依赖边界 |
| [双板架构索引](docs/ARCHITECTURE.md) | CHASSIS 与 GIMBAL 的历史架构记录，包含当时的工程状态 |
| [MC_02 迁移记录](docs/MC_02_GIMBAL_MIGRATION_PLAN.md) | 按阶段记录迁移过程，后续进展见文档中的 M5 章节 |
| [仓库维护规则](AGENTS.md) | 代码归属、表述与协作约定 |
| [Git 工作流](docs/GIT_WORKFLOW.md) · [脚本说明](tools/git/README.md) | 分支、工作区与本地环境约定 |

> [!IMPORTANT]
> 历史文档对应各自标注的版本。当前工程实际列入哪些文件，以对应版本的 `.uvprojx` 和源码引用为准。
