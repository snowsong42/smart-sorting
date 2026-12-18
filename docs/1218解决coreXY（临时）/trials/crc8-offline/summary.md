# CRC8 离线验证（ZDT X42S 手册 7.1）

## 手册表与算法

- table_entries: 256
- permutation: True
- manual_example_01_06_45: 17
- manual_example_01_06_45_table_steps: table[table[0x01^0x06]^0x45] = table[83 ^ 0x45] = 17
- independent_crc8_variant: poly=0x8C refin=True
- bitwise_matches_table_on_all_vectors: True

- 算法：首字节作为初值，从第二字节开始 `crc8 = table[crc8 ^ byte]`，覆盖地址至最后一个数据字节，不含帧尾。
- 对照：`crc8-bitwise` 用独立逐位实现（参数见上）算同一批向量，与查表法逐向量一致。

## 向量

见 `crc8-vectors.csv`（输入十六进制、查表值、独立实算值、固定尾帧、CRC8 帧、依据）。

## 逐位/双位错误（同长度、同功能码；接收端=固件过滤器模型）

见 `crc8-errors.csv`。固定尾下除合理性过滤外，载荷位翻转不会被校验拦截；CRC8 下拦截情况见表。

## 截断/丢字节/插入/连续帧（流式解析模型）

见 `crc8-streams.csv`。

> 离线通过只证实算法与测试向量一致，不等于已解决堵转或已实机验证 CRC8。

## 关键数字（答复帧，同长度；固件接收过滤器模型）

- 单比特载荷翻转：fixed 0x6B 未拦 225/264；CRC8 未拦 0/264。
- 双比特载荷翻转：fixed 未拦 4007/5404；CRC8 未拦 56/5404（CRC8 的检错边界）。
- 帧尾单比特翻转：fixed 0/56，CRC8 0/56。
- CRC8 检测不到的单/双比特错误具体用例见 crc8-errors.csv（逐帧逐位）。
- 请求帧（主机→驱动器）只算 CRC8 值，不套接收过滤器模型。流式截断/丢字节/插字节/连续帧测试见 crc8-streams.csv
  （解析模型较简化，仅作参考）。
