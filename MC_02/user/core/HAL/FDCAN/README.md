# MC_02 FDCAN 驱动

CubeMX 原入口初始化外设。获取 FDCAN 总线单例不会启动硬件。用户层通过 [逻辑 CAN 接口](../CAN/README.md) 绑定经核实的物理口并单独启动，当前没有默认映射。无效物理 ID 对应空设备，访问它不会操作任何有效外设。

驱动发送 Classic CAN，返回值表示 TX FIFO 接收结果。驱动接收先用 64 字节缓冲区履行 H7 HAL 的原始 DLC 写入契约，再验证 Classic CAN 格式、帧类型、ID 和 DLC。其接收方法会分发已接受的帧。

`user/fdcan_rx.cpp` 提供 FIFO0 的唯一用户回调。每次入口最多读取配置的 FIFO0 深度，已拒绝的帧也计入预算。保留 CubeMX 的 IRQHandler、优先级、物理设置和 FIFO 布局。接收回调只做数据处理和分发。

见 [迁移与验证报告](../../../../docs/FDCAN_MIGRATION_REPORT.md)。
