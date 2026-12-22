# VLA-DataCenter

按变更内容同步维护中文文档。业务功能、流程与状态语义写入 `docs/design/`，模块职责、接口契约与实现细节写入 `docs/implement/`。明确区分已实现的接口和待接入的旧系统功能。

采用 `src/vla_datacenter/` 包布局。CLI 和 HTTP 只做入口，运行流程放在 `runtime/`。驱动交互在 `src/` 内封装，相机通过 `inputs/cameras/` 的统一接口和工厂创建。导入模块、启动 API 和健康检查时不自动连接设备。测试位于 `test/`，使用模拟驱动或内存虚拟 CAN。
