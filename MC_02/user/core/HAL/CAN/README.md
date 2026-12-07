# MC_02 CAN 兼容接口

电机 BSP 通过 `HAL::CAN::get_can_bus_instance()` 取逻辑总线，再调用 `get_device(id).send(frame)`。`get_can1()` 和 `get_can2()` 保留原逻辑编号。接线确认后，用户初始化依次调用以下接口。

1. 在 CubeMX 初始化外设之后调用 `HAL::CAN::bind_fdcan(logical, physical)`，检查返回值。每个物理口只能分配给一条逻辑总线。
2. 在该逻辑总线上注册接收回调。现有接口使用函数指针，最多四项，重复注册会忽略。
3. 调用该设备的 `init()` 和 `start()`，检查 `start()` 的返回值。注册应在首次启动请求前完成。

默认没有逻辑映射。无效或未绑定的逻辑总线发送、接收和启动返回失败。`send` 的成功值表示 HAL 接受报文进入 TX FIFO。`mailbox` 保留旧帧布局，发送时没有对应的 FDCAN 选择操作，接收时返回零。

FIFO0 中断是运行时的接收者。`receive` 保留单次非阻塞读取及回调行为。如需维护调试轮询，应先保证与 IRQ 处理互斥。原 bxCAN 原生句柄和头解析只适用于 bxCAN，这个板级接口已经移除两项未使用入口。

见 [迁移与验证报告](../../../../docs/FDCAN_MIGRATION_REPORT.md)。
