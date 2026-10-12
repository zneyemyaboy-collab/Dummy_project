# 固件镜像说明

当前 K230 + Dummy USB Host 链路已验证使用：

`CanMV_K230_V3P0_dummy_dev0_host_uart3_fops_fix_nncase_v2.11.0.img`

该镜像包含当前工程依赖的关键配置：

- USB `dev0` 作为 Dummy 的 Host；
- UART3 用于 CanMV REPL 与用户日志；
- `/dev/dummyusb0` 的文件操作注册修复；
- nncase `v2.11.0` 兼容环境。

目录中的其他镜像用于历史回退或对照。除非已经确认用途，不要在真实测试中随意替换当前镜像。
