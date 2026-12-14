# 项目协作规则

- 修改或新建文本文件时统一使用 UTF-8 编码，禁止写入 UTF-8 BOM。
- 保留现有文件的换行风格，新增文件默认以 LF 结尾。
- 使用脚本写文件时显式选择无 BOM 的 UTF-8 编码。
- 每次修改代码后，必须调用 D:\Desktop\Keil uVision5.1.LNK 启动 Keil，对 Master\MDK-ARM\H723VGT6.uvprojx 执行 Rebuild，并检查编译日志。
- 出现编译错误时必须继续定位和修复，不能以未编译结束。最终报告错误、警告以及是否生成 AXF。
