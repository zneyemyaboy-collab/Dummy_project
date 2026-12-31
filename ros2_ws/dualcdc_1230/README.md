# Dummy V2 双 USB 图传 · 2026 年 12 月 30 日

**12 月 31 日更新**　[俯视复位后双 USB 连续启停及三机自动休眠通过](restart_1231/README.md)。

[俯视板失联时间线与触发原因复盘](incident_20261230/README.md)

[最新俯视板故障排查与超时保护](recovery/README.md)

## 实机结论

**腕部刷写与 USB 单路图传通过，双路同时采集尚未通过。** 腕部实测 COM18，俯视 COM15。两块板均完成了独立芯片身份复核。自动重启后，腕部专用标记与时钟管理读取成功。主控保持失能，未发解锁、回位、夹爪或使能命令。

| 腕部单路 | 640×480 解码张数 | 平均 FPS | 估计发送到收齐中位数 | P95 | 最大到帧间隔 |
|---|---:|---:|---:|---:|---:|
| [首次 8 秒](wrist_only.json) | 237 | 29.63 | 3.24 ms | 4.80 ms | 105.90 ms |
| [重复 20 秒](wrist_repeat.json) | 599 | 29.95 | 1.44 ms | 2.82 ms | 66.94 ms |

[实测汇总](wrist_summary.json)。两次进一步的 60 秒测试因主控反馈年龄加 USB 往返超过 25 ms 中止，未将部分数据算作通过。单路结果不能外推成整条 ROS 2 链路的延时。实机最后一次独立主控检查为失能、无故障，J1 约 −3.6°，与先前 Resting 有偏差。保持托架支撑，勿据此直接使能。

[双路启动记录](smoke.json)显示启动失败。俯视板 COM15 仍枚举，但 Windows 打开端口时阻塞在串口配置，COM10 调试口未应答。待只短按俯视 K230 的 RESET 后，重新核对两路身份与相机，运行 60 秒双路检测，再验证三机休眠和唤醒。腕部固件无需重刷。已恢复空闲守护并识别到两个 CDC，未确认故障状态下能进入休眠。若俯视刚冷启动、没有相机释放标志，先在清醒且失能时完成一次预览和正常退出。

[AGY 会话](agy_sessions.json)完成实现。验收覆盖角色绑定、双路采集保护、俯视安全刷新、无线兼容、自动休眠和只读权限。[200 项测试与 97 项子测试通过](tests.txt)。

## 接线与入口

腕部 K230 V3.0 已改为专用 USB Device，OTG 用于向电脑传输硬件 JPEG，POWER 保持供电并提供 CH342 身份。原来的腕部 USB Host、独立控制器和开机运动脚本不会启动。机械臂主控由 Windows 直连。俯视板保留现有固件。两条数据流不需要网线。两块板均保留 POWER 与 OTG，未测试单线供电。

两块板均为 1209:ABD1。实测[端口绑定](roles.json)，俯视 COM15，腕部 COM18。程序通过 machine.chipid() 的摘要复核角色，拒绝枚举顺序猜测和未知板。设备重插后 COM 编号可以变化。USB 方式需显式选用 `--wrist-transport usb`，不传 Wi-Fi 参数或 `--wrist-quality`。进入低功耗后先[唤醒三机](../../手动唤醒三机（不使能）.cmd)，确认机械臂保持失能，其他程序没有占用相机。启动 ROS 端前应保证本机虚拟机就绪、Windows 保留 USB 设备。以下命令从工程根目录运行。

~~~powershell
python -B -X utf8 ros2_ws/native_ref/live_bridge.py --wrist-transport usb
python -B -X utf8 ros2_ws/native_ref/live_bridge.py --live --wrist-transport usb --seconds 30
~~~

第一条只检查参数，第二条使用真实相机并通过原本机 SSH 桥发布到 ROS 2。相机源时刻是编码结束后、USB 发送前的校准估计值，不代表两个相机同步曝光。当前不批准机械臂运动，夹爪未参与此次操作。

## 备份与写入

- [腕部整卡副本](../../K230_Dummy_USB/build/dualcdc_1230/wrist_original_31273779200.img) 含 31,273,779,200 字节。板端重新读取全卡，按 128 MiB 分段，最后一段不足 128 MiB。共 234 段全部匹配。见[校验汇总](verified_card.json)与[各段证据](sectors.jsonl)。
- [文件备份](../../K230_Dummy_USB/build/dualcdc_1230/wrist_snapshot)中 1,245 个文件共 63,512,308 字节。每个文件与原卡清单及整卡副本中的应用分区再次比对。见[文件校验](file_backup.json)和[分区核验](volume_verified.json)。
- [刷写记录](flashed.json)与[专用镜像信息](image.json)。以已验证的 dev0 Device 模式 v1.8 本地构建为底版，应用分区增加 standby_power.py 和 dual_usb_wrist.marker，保留实际卡头及第三分区表项，关闭自动扩容。仅写前 650,117,120 字节。原第三分区起始于字节 1,073,741,824，未写入该区域。K230 官方工具完成写后 SHA-256 核验，成功自动重启。
- 完整回退需要重新进入腕部 BootROM，并核对目标卡容量与备份散列。原卡镜像为 USB Host 固件，恢复时禁止自动重启，复位前必须先断开与电脑相连的腕部 OTG，避免主机对接。不可将腕部镜像写到俯视板、REF 或系统盘。
