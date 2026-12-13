# MC_02

[仓库首页](../README.md) · [软件架构](#软件架构) · [源码目录](#源码目录) · [设计约定](#设计约定) · [平台对照](#平台对照) · [相关文档](#相关文档)

MC_02 是 SENTRY 的 STM32H7 平台工程，沿用了 [GIMBAL](../GIMBAL/README.md) 的应用目录组织。两个工程分别保存本地应用源码，并引用同一个 [shared 目录](../shared/README.md)。

## 工程定位

| 项目 | 记录 |
| --- | --- |
| 工程目录 | `MC_02/` |
| Keil 工程 | [MDK-ARM/tank_gimbal.uvprojx](MDK-ARM/tank_gimbal.uvprojx) |
| Target | `tank_gimbal` |
| CubeMX 工程 | [tank_gimbal.ioc](tank_gimbal.ioc) |
| 平台系列 | STM32H7 |
| 应用角色宏 | `SENTRY_GIMBAL` |
| 工程记录的编译器 | Arm Compiler 6.21 |

### 迁移记录的时间范围

[迁移文档](../docs/MC_02_GIMBAL_MIGRATION_PLAN.md) 保留了多个阶段的记录。开头描述迁移开始时的工程状态，M0 至 M4 记录早期板级工作，M5 记录应用层迁移。

当前 `tank_gimbal` 的工程清单已经列入 `MC_02/RtosTask/`、`MC_02/communication/` 和仓库根目录的公共源码。文档中的早期描述需结合对应阶段阅读。

## 软件架构

### 目录、分组和源文件

Keil 工程树以 `Application/` 和 `User/core/` 等前缀组织文件。分组名中的斜杠是显示名称的一部分，实际目录以 `FilePath` 为准。

| Keil 分组 | 源码位置 | 说明 |
| --- | --- | --- |
| `Application/RtosTask` | [RtosTask/](RtosTask/) | 应用声明和实现 |
| `Application/communication` | [communication/](communication/) 和 [../shared/](../shared/README.md) | 混合列出本工程与根目录的源码 |
| `User/core/Alg/…` | [user/core/Alg/](user/core/Alg/) | 库内算法与计算组件 |
| `User/core/BSP/…` | [user/core/BSP/](user/core/BSP/) | 本工程的板级支持组件 |
| `User/core/HAL/…` | [user/core/HAL/](user/core/HAL/) | 本工程的封装层 |
| `Application/User/Core` | [Core/](Core/) | CubeMX 生成框架 |

### 相同的文件名，不同的归属

当前工程有两种复用形式。

| 形式 | 工程中的例子 | 含义 |
| --- | --- | --- |
| 同源的独立文件 | `MC_02/communication/` 与 `GIMBAL/communication/` | 两个目录分别保存本地文件，后续版本可以不同 |
| 指向同一份源文件 | 各 Target 列入的 `shared/boards_communication.cpp` | 仓库中共用一份源码，由各工程在自身上下文中编译 |

`tank_gimbal` 的头文件搜索目录也包含根目录 `shared/`。搜索目录决定头文件如何查找，源文件清单则描述哪些实现文件属于 Target。

## 源码目录

### 应用目录

- [RtosTask/](RtosTask/) 保存 C++ 应用入口、类声明与实现，以及部分工程配置。Keil 在该分组同时展示源文件和头文件。
- [communication/](communication/) 保存本工程数据类型、接口声明、状态定义和通信实现。部分公共代码引用这里的声明。
- [../shared/](../shared/README.md) 说明公共定义的依赖来源。它位于仓库根目录，与 `MC_02/` 同级。

### 板级库

[MC_02 的 MechaCore 库](user/core/README.md) 有独立的 `Alg`、`BSP`、`HAL`、`APP` 等子目录。当前目标按组件细分工程分组，库 README 覆盖的范围比工程树更广。

> [!NOTE]
> 工程组名前缀写作 `User/core`，仓库路径实际写作 `user/core/`。文档链接使用仓库中的大小写。

### 生成框架与外部代码

| 目录 | 内容 |
| --- | --- |
| [Core/Inc/](Core/Inc/) 与 [Core/Src/](Core/Src/) | 生成框架的声明、实现及文件内的用户代码区域 |
| [Drivers/](Drivers/) | CMSIS、STM32H7 系列 HAL |
| [Middlewares/](Middlewares/) | FreeRTOS、ST 中间件 |
| [USB_DEVICE/](USB_DEVICE/) | `App/` 和 `Target/` 两部分集成代码 |
| [MDK-ARM/](MDK-ARM/) | Keil 工程文件及相关工程资料 |

[tests/](tests/) 保留 MC_02 独有的板级资料，与仓库根目录 [tests/](../tests/) 的主机侧资料分开。

## 设计约定

### 类型与配置

工程本地类型由各自目录中的头文件声明。公共源码可在不同 Target 的头文件搜索范围内解析同名引用。判断类型归属时，应用角色宏与头文件的实际来源都需要考虑。

| 内容 | 归属依据 |
| --- | --- |
| 公共源码 | 多个 Target 指向相同的仓库路径 |
| 工程默认配置 | 对应版本的本地源码定义 |
| 运行时对象 | 该工程中的实例定义与生命周期 |
| 平台相关类型 | 本工程的生成框架、供应商库及板级封装 |

### 代码表达

- 同名概念沿用清楚的单位和坐标系说明，避免仅凭变量名称推定数值语义。
- 配置默认值和运行状态分别描述。历史迁移记录中的取值以记录所属版本为限。
- 工程间比较采用相对路径和 Target 名。名称相同的局部类型仍需结合所属工程理解。

## 平台对照

| 视角 | [GIMBAL](../GIMBAL/README.md) | MC_02 |
| --- | --- | --- |
| Keil Target | `Hero_gimbal` | `tank_gimbal` |
| 供应商 HAL 目录 | `STM32F4xx_HAL_Driver` | `STM32H7xx_HAL_Driver` |
| 应用分组 | `RtosTask`、`Communication` | `Application/RtosTask`、`Application/communication` |
| 工程树中的头文件 | 部分单独列出 | 应用分组中同时列出更多头文件 |
| 板级库来源 | 工程内的库，另有部分跨目录引用 | 本工程的 `user/core/` |

两者使用相同的应用角色宏。头文件在工程树中的可见程度只反映分组方式，实际编译依赖还受源码引用和条件编译影响。

## 相关文档

- [仓库总览](../README.md) · [GIMBAL 原平台说明](../GIMBAL/README.md)
- [共享源码的编译上下文](../shared/README.md) 说明公共文件与本地类型的关系。
- [迁移记录](../docs/MC_02_GIMBAL_MIGRATION_PLAN.md) 说明中间阶段与应用迁移的历史背景。
- [仓库维护约定](../AGENTS.md) 说明板级库的归属和代码表述要求。
