# GIMBAL

[仓库首页](../README.md) · [软件架构](#软件架构) · [源码目录](#源码目录) · [设计约定](#设计约定) · [平台对照](#平台对照) · [相关文档](#相关文档)

GIMBAL 是 SENTRY 的原平台应用工程。它与 CHASSIS 共享部分应用源码，也是 [MC_02](../MC_02/README.md) 迁移记录中的应用基线。

## 工程定位

| 项目 | 记录 |
| --- | --- |
| 工程目录 | `GIMBAL/` |
| Keil 工程 | [MDK-ARM/Hero_gimbal.uvprojx](MDK-ARM/Hero_gimbal.uvprojx) |
| Target | `Hero_gimbal` |
| CubeMX 工程 | [Hero_gimbal.ioc](Hero_gimbal.ioc) |
| 平台系列 | STM32F4 |
| 应用角色宏 | `SENTRY_GIMBAL` |
| 工程记录的编译器 | Arm Compiler 6.21 |

`GIMBAL` 是仓库目录名，`Hero_gimbal` 是工程中的 Target 名。`SENTRY_GIMBAL` 表达应用角色，MC_02 也使用这个宏。讨论某份实现时，完整路径比单独给出宏名更明确。

## 软件架构

### 工程分组与文件归属

本工程在 Keil 中采用较扁平的分组。`RtosTask` 和 `Communication` 与 `BSP`、`HAL` 并列显示。分组名描述工程中的浏览位置，`FilePath` 记录实际源码路径。

| Keil 分组 | 主要文件来源 | 阅读提示 |
| --- | --- | --- |
| `RtosTask` | [RtosTask/](RtosTask/) | 工程树只单列了部分头文件 |
| `Communication` | [communication/](communication/) 和 [../shared/](../shared/README.md) | 一个分组对应两个源码目录 |
| `BSP`、`HAL` | 板级库 | 部分源文件来自另一工程目录 |
| `Application/User/Core` | [Core/](Core/) | CubeMX 工程框架 |
| `Drivers/*`、`Middlewares/*` | [Drivers/](Drivers/) 和 [Middlewares/](Middlewares/) | 供应商代码及中间件 |

### 跨目录引用

本工程有两类容易混淆的引用。

- **公共应用源码。** `Communication` 分组中的 `boards_communication.cpp` 来自仓库根目录 `shared/`。CHASSIS 和 MC_02 的 Target 同样列入这份源码。
- **特定的板级源文件。** `BSP` 分组有两项、`HAL` 分组有一项指向 `../CHASSIS/user/core/`。这三项属于当前工程清单中的具体引用，两个板级库仍有各自的目录和版本背景。

> [!NOTE]
> 看到两个目录里存在同名文件，只能说明仓库中有两份文件。Keil 工程清单中的相对路径以 `GIMBAL/MDK-ARM/` 为起点，本文链接则以 `GIMBAL/` 为起点。

## 源码目录

### 应用目录

| 目录 | 主要内容 |
| --- | --- |
| [RtosTask/](RtosTask/) | C++ 应用入口、应用类声明与实现、工程配置头文件 |
| [communication/](communication/) | 本工程的数据类型、接口声明、状态定义与通信实现 |
| [../shared/](../shared/README.md) | 多个 Target 共同引用的应用定义与实现 |

`RtosTask/` 中同时存在声明、实现和配置。`communication/` 中也有定义在头文件内的实现。理解应用层的代码范围时，目录和头文件引用都值得关注。

### 板级库

[本工程的 MechaCore 说明](user/core/README.md) 介绍封装库内部的分层。

| 子目录 | 归属 |
| --- | --- |
| [user/core/Alg/](user/core/Alg/) | 库内算法与通用计算 |
| [user/core/BSP/](user/core/BSP/) | 板级支持组件 |
| [user/core/HAL/](user/core/HAL/) | 库提供的硬件抽象与封装 |
| [user/core/APP/](user/core/APP/) | 库内组织的应用组件 |

`user/core/APP/` 只表示库中的一个分区。本工程应用代码另有上表所列的独立目录。库说明覆盖的组件范围可能大于当前 Target 选用的范围。

### 生成框架与外部代码

- [Core/Inc/](Core/Inc/) 和 [Core/Src/](Core/Src/) 分别保存生成框架中的头文件与源文件，文件内可能包含用户代码区域。
- [Drivers/](Drivers/) 包含 CMSIS 和 STM32F4 系列 HAL。库中的 `user/core/HAL/` 与此处的供应商 HAL 属于不同来源。
- [Middlewares/](Middlewares/) 包含 FreeRTOS 和 ST 中间件。
- [USB_DEVICE/](USB_DEVICE/) 以 `App/`、`Target/` 区分应用与平台集成代码。

## 设计约定

### 数据和配置

| 概念 | 含义 |
| --- | --- |
| 类型声明 | 表达工程使用的数据结构和可见接口 |
| 配置默认值 | 当前源码版本提供的初始取值 |
| 运行时状态 | 具有具体对象归属和生命周期的数据 |
| 公共定义 | 由多个工程引用，含义需结合所属类型和编译上下文理解 |

声明出现在某个头文件中，并不能说明对象也在该文件中创建。描述对象时，应区分类型所在位置、实例归属和对象生命周期。

### 代码表达

- 物理量注明单位和坐标系，参考点、采样点及复位条件跟随对应定义。
- 同名类型的比较需带上工程路径和命名空间，避免将工程局部定义误作全仓库公共类型。
- 路径、角色宏、Target 名分别描述源码位置、应用角色和编译上下文，三者各有用途。

## 平台对照

| 视角 | GIMBAL | [MC_02](../MC_02/README.md) |
| --- | --- | --- |
| 平台系列 | STM32F4 | STM32H7 |
| 应用分组 | `RtosTask`、`Communication` | `Application/RtosTask`、`Application/communication` |
| 板级分组 | `BSP`、`HAL` | 按 `User/core/…` 细分 |
| 公共源码 | 根目录 `shared/` | 同一目录 |
| 工程局部源码 | `GIMBAL/` 下的独立文件 | `MC_02/` 下的独立文件 |

两个工程有共同的应用历史。同名的本地目录各自保存源码，只有引用同一路径时才共用同一份文件。

## 相关文档

- [仓库总览](../README.md) · [公共代码与依赖边界](../shared/README.md)
- [原双板架构索引](../docs/ARCHITECTURE.md) 记录较早版本的工程组织。
- [MC_02 迁移记录](../docs/MC_02_GIMBAL_MIGRATION_PLAN.md) 说明两个平台的历史关系。
- [仓库维护约定](../AGENTS.md) 说明板级库的归属和代码表述要求。
