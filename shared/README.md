# shared

[仓库首页](../README.md) · [文件分类](#文件分类) · [编译上下文](#编译上下文) · [依赖边界](#依赖边界) · [公共数据约定](#公共数据约定)

`shared/` 位于仓库根目录，保存多个工程共用的应用定义和实现。各工程将公共源码纳入自己的 Target，编译时分别提供角色宏、头文件搜索目录和板级类型。

## 目录定位

| 位置 | 归属 |
| --- | --- |
| 根目录 `shared/` | 多个 Target 引用的同一份应用源码 |
| 各工程的 `communication/` | 本工程的接口、数据类型及实例定义 |
| 各工程的 `user/core/` | 分别集成的库和板级实现 |
| 各工程的 `Core/`、`Drivers/` | 与平台有关的生成框架及外部源码 |

“公共”描述源码的复用范围。目录内各文件对外部类型的依赖程度不同。

## 文件分类

| 文件 | 组织形式 | 依赖范围 |
| --- | --- | --- |
| `boards_communication.cpp` | 公共 C++ 实现单元 | 同目录头文件、工程局部声明和中间件 |
| `board_wire.hpp` | 公共数据布局定义 | 标准类型及工程中的通信声明 |
| `sentry_fsm.hpp` | 公共状态类型和定义 | 直接包含标准类型头文件 |
| `dt7_snapshot.hpp` | 数据快照辅助声明与实现 | 公共定义、工程局部类型及板级头文件 |
| `uart_support.hpp` | 应用层适配辅助代码 | 所属工程的 HAL 封装接口 |
| `dual_yaw_transport.hpp` | 双 Yaw 应用传输适配 | CAN/MIT 打包、提交结果与时效、实验遥测 CRC |

文件表列出目录中的源码，具体 Target 受条件编译和头文件引用影响。头文件出现在目录中，不代表每个 Target 都展开其中的所有声明。

## 编译上下文

三个主要工程都列入 `shared/boards_communication.cpp`。工程清单中的路径以各自 `MDK-ARM/` 为起点，解析后落在相同文件上。

| Keil Target | 应用角色宏 | 公共源文件所在分组 |
| --- | --- | --- |
| [Board_C_F407](../CHASSIS/MDK-ARM/Board_C_F407.uvprojx) | `SENTRY_CHASSIS` | `Communication` |
| [Hero_gimbal](../GIMBAL/MDK-ARM/Hero_gimbal.uvprojx) | `SENTRY_GIMBAL` | `Communication` |
| [tank_gimbal](../MC_02/MDK-ARM/tank_gimbal.uvprojx) | `SENTRY_GIMBAL` | `Application/communication` |

### 为什么同一个引用能来自不同工程

公共文件中存在以 `communication/` 开头的头文件引用。三个工程分别把自身的工程目录列入搜索范围，因此相同的引用文本可以在不同工程中找到各自的声明。

| 当前 Target | 工程局部目录 |
| --- | --- |
| `Board_C_F407` | [CHASSIS/communication/](../CHASSIS/communication/) |
| `Hero_gimbal` | [GIMBAL/communication/](../GIMBAL/communication/) |
| `tank_gimbal` | [MC_02/communication/](../MC_02/communication/) |

应用角色宏相同的两个工程也各有本地目录。单看宏名无法确认某个头文件的实际来源。

## 依赖边界

阅读公共代码时，有三种关系需要区分。

1. **源码位置。** 多个 Target 的源文件路径可以指向同一个 `.cpp`。
2. **类型来源。** 同一个 `.cpp` 所引用的类型可以由当前工程的头文件提供。
3. **对象归属。** 每个 Target 各自编译和链接。源码共用并不表示各工程共用同一运行时对象。

> [!NOTE]
> 公共目录内既有只依赖标准类型的头文件，也有引用板级接口或工程局部声明的文件。将整个目录理解为可单独编译的平台无关库，会遗漏这些依赖。

## 公共数据约定

| 需要说明的内容 | 表达方式 |
| --- | --- |
| 数据含义 | 使用明确的状态名和物理量名 |
| 单位与坐标系 | 随相应定义注明，来源待确认时明确标注 |
| 取值上下文 | 区分源码默认值、运行时对象和某个时点的值 |
| 数据布局 | 区分公共表示和各工程局部类型 |
| 时间含义 | 标明采样点和复位条件，分别描述单项数据与多项数据的时间关系 |

## 代码归属原则

- 多个工程共同使用的应用层定义与实现归入 `shared/`。
- 平台专属类型、硬件实现及板级变体保留在各工程所属目录。
- 同名、同内容和同路径是三个不同概念。只有解析到同一文件的引用才代表共享该份源码。
- 历史记录中的目录和依赖关系以对应版本为限。当前工程分组与本地库说明见 [GIMBAL](../GIMBAL/README.md) 和 [MC_02](../MC_02/README.md)。

[返回仓库首页](../README.md) · [仓库维护约定](../AGENTS.md)
