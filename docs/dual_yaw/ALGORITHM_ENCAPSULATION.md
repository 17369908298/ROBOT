# 双 Yaw 算法归属与验证

本轮从已推送的任务分支基线 5912c5f7a3b29b6e7b4effbf49e3c723a01a694b 开始，索引和工作区无改动。工作区备份位于 D:/RMCODE/SENTRY-backups/20261215-014646-791663_5912c5f7_be5423b4。恢复验证通过，保护 10 个原始文件。恢复探针的 gimbal_config.hpp 仅出现 porcelain 统计标记差异，文件原始字节、索引和补丁一致。

## 归属

- [GIMBAL 算法头文件](../../GIMBAL/user/core/Alg/Omni/dual_yaw_algorithm.hpp)和 [MC_02 算法头文件](../../MC_02/user/core/Alg/Omni/dual_yaw_algorithm.hpp)分别定义和编译本板的 ALG::Omni::DualYawAlgorithm。类负责反作用估算及校准门、延迟选择、限幅和变化率、复位、相对状态校验、回中权重及软件机械边界方向判定。
- [共享传输头文件](../../shared/dual_yaw_transport.hpp)负责 CAN/MIT 打包与发送适配、提交记录、6 ms 时效与会话检查、原码冲量和遥测 CRC。47 float 的实验帧和既有 VOFA 0–4 档沿用原协议。
- 应用在原位置读取提交快照、采样时间，传入 Small 原码、无符号毫秒年龄和经会话及提交检查的有效性。算法头文件依赖 C++ 标准库。前馈默认关闭，已确认延迟范围仍为 0–3 ms。两套工程均为现有应用编译单元包含本板头文件，Keil 工程与 Target 配置保持原样。

## 可重跑命令

日志和隔离源码在 D:/RMCODE/SENTRY-backups/dual-yaw-alg-encapsulation-verification。基线用 git archive 导出原提交，使用 Python tarfile 解包。改后副本从同一归档叠加本轮源码。MSVC 19.44.35217.0 由 Visual Studio 2022 x64 vcvars64.bat 初始化，PowerShell 7 执行下列命令。

    .\tools\check_dual_yaw.ps1 -OutputDirectory <独立输出目录>
    .\tools\check_dual_yaw.ps1 -Board GIMBAL -OutputDirectory <独立输出目录>
    .\tools\check_dual_yaw.ps1 -Board MC_02 -OutputDirectory <独立输出目录>
    .\tools\check_controller.ps1 -Controller gimbal -OutputDirectory <独立输出目录>
    .\tools\check_vofa.ps1 -OutputDirectory <独立输出目录>
    python -B -m unittest discover -s tests -p 'test_*.py' -v

不指定 Board 时，测试为 GIMBAL、MC_02 和 transport 各写一份编译、运行及退出码日志。首个位置参数仍为输出目录，该入口复验通过。两个算法夹具分别只加本板的 include 根。transport 夹具用固定字节向量验证 MIT/GM6020 打包、故障及过期、冲量回绕和 CRC。旧基线的同名入口运行原合并夹具，对应数值及字节期望一致。

Keil MDK 5.39 / Arm Compiler 6.21 对隔离副本中的 Hero_gimbal.uvprojx 和 tank_gimbal.uvprojx 分别使用 UV4.exe -r <工程> -t <Target> -o <日志>。编译前命令为空，GIMBAL 的后置命令未启用，MC_02 的第二后置开关已设但命令为空。运行使用隐藏窗口及副本各自的输出目录。

## 结果

| 入口 | 基线 → 改后 | 对照 |
| --- | --- | --- |
| check_dual_yaw.ps1 | 0 → 0 | 两套算法夹具和独立传输夹具均通过编译与实际执行。 |
| check_controller.ps1 -Controller gimbal | 0 → 0 | 两份 run.log 逐字节一致，SHA-256 为 2c5185ea60833367048ed0d44036e07b86031e6b54d772071f63bfebed251151。包括原命令、模式、反馈保护和快照/时钟调用轨迹。 |
| check_vofa.ps1 | 0 → 0 | 两份 run.log 逐字节一致，SHA-256 为 061a532bda4824cc021bc88dcf6a32b85ff2d108e96b7b7be96a9d33298745a8。包括默认档、各档帧长度、间隔、DMA 正常与退避行为。 |
| Python 3.13.13 / NumPy 2.5.1 | 0 → 0 | 两次各实际执行 7 项。覆盖既有 V1 帧、CRC、离线数据完整性和拟合测试。 |
| Hero_gimbal | 0 → 0 | 前后均 0 错误、0 警告。Code/RO/RW/ZI 分别为 179576/3808/552/61488 B。 |
| tank_gimbal | 0 → 0 | 前后均 0 错误、0 警告。Code/RO/RW/ZI 分别为 152704/2648/568/257408 B，HEX 逐字节一致。 |

额外对照的固定输入程序保存在外部验证目录 reaction_equivalence.cpp。MSVC 一次编译同时包含 5912 基线的原 shared 头和本轮单板 Alg，分别从该目录执行 run-oracle.cmd GIMBAL 或 run-oracle.cmd MC_02。两板各比较 600 次连续调用，每次匹配有效性及 Small 力矩估算、Base 前馈输出两项浮点位值，退出 0。输入覆盖 0–3 ms 及超范围延迟、正负原码、拒收、禁用、过期、会话变化、毫秒回绕、标定关或非法、前馈关、饱和、非有限输入和状态复位。

Hero_gimbal 的 HEX SHA-256 发生变化。链接 map 显示符号移动，例如相对状态校验从 0x08021BEC 移到 0x08018CDC。目标大小一致，行为对照依据主机逐位结果和运行轨迹。本轮验收覆盖主机执行与两板编译链接，板上执行耗时、机械和执行器响应留待实机测量。
