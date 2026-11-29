# STM32 双板四舵机机械臂

两块 STM32F103 分别控制底座、大臂、夹爪和小臂。可以用两个摇杆手动操作，通过 JDY-33 蓝牙串口发送角度，也可以按实体按钮自动搬运物品。本仓库对应实机保留的**双按钮版本**。

- [机械臂实机演示（一，约 84 MiB）](media/robot-arm-demo.mp4)
- [机械臂实机演示（二，约 2.46 MiB）](media/robot-arm-demo-2.mp4)

## 两套搬运动作

左右方向均从机械臂正后方观察。两侧取放位都是 `A110/S131`，运输姿势是 `A90/S150`。

| 按钮 | 主控输入 | 动作 |
| --- | --- | --- |
| 1 | PA4 | 从正右侧取物，夹紧后抬起、收臂，经正前方转向正左侧放物。回正后才闭合空爪。 |
| 2 | PA5 | 从正左侧取物，抬起并收臂，在正前方夹持展示约 2 秒，再送到正右侧，放下后回正闭爪。 |

按一下、松手即可执行一轮。运行时按任一按钮、拨动已接管的摇杆或发送有效的蓝牙舵机指令，都可以中止后续动作。两个按钮同时按下不会从空闲状态启动。

## 接线

| 信号 | 第一块 STM32（主控板） | 第二块 STM32（小臂板） |
| --- | --- | --- |
| 舵机 PWM | PB6 底座、PB8 大臂、PB9 夹爪 | PB7 小臂 |
| 摇杆模拟输入 | PA3 接摇杆 1 的 VRx，PA2 接 VRy | PA2 接摇杆 2 的 VRy |
| 摇杆按键 | PA1 接摇杆 1 的 SW | 未使用 |
| R1915 按钮 | 按钮 1 的 S 接 PA4，按钮 2 的 S 接 PA5 | 未使用 |
| JDY-33 | TXD 接 PA10，RXD 接 PA9 | 未使用 |
| 板间串口 | PB10（TX）接第二块 PB11；PB11（RX）接第二块 PB10 | PB11（RX）、PB10（TX） |

两块板、蓝牙模块、摇杆和舵机电源共地。实机使用 HW-131 的 3.3 V 输出给摇杆供电，避免向 PA2/PA3 输入 5 V 模拟信号。两个按钮模块的 V 接 3V3，G 接 GND，S 为低电平有效。裸 JDY-33 使用 3.3 V；带底板的模块按其额定输入供电。舵机使用符合其电压及总启动电流要求的电源。

## 编译与烧录

| 目标 | Keil 工程 | 已编译固件 |
| --- | --- | --- |
| 第一块主控板 | [MainBoard.uvprojx](firmware/MainBoard/MainBoard.uvprojx) | [MainBoard.hex](prebuilt/MainBoard.hex) |
| 第二块小臂板 | [SmallArmBoard.uvprojx](firmware/SmallArmBoard/SmallArmBoard.uvprojx) | [SmallArmBoard.hex](prebuilt/SmallArmBoard.hex) |

使用 Keil MDK 5、Arm Compiler 6.24 和 `Keil.STM32F1xx_DFP` 2.4.1。用 µVision 分别打开上表中的工程，执行 **Rebuild**。各工程用自己的链接脚本，生成对应的 `Objects/*.hex`。

烧录时支撑好机械臂，断开舵机电源，保留 STM32 供电。使用 ST-LINK/SWD 将各自的 HEX 写到对应板子并做校验。两板连接后，将摇杆居中约 1 秒完成上电校准。可以先在舵机断电时查询两块板，实机首次运行按钮动作时先空载核对落点。

## 蓝牙操作

Windows 配对 JDY-33 后，使用蓝牙的传出 COM 端口，串口参数为 **9600、8N1**。双击控制目录的 CMD 启动器，默认端口为 `COM3`。使用其他端口时，在仓库根目录执行：

```powershell
powershell.exe -NoProfile -File .\controller\Control-Arm.ps1 -Port COM7
```

| 指令 | 角度范围 | 方向 | 上电目标 |
| --- | --- | --- | --- |
| `B角度` | 0°～180° | 数值增大向左 | 90° |
| `A角度` | 20°～150° | 数值增大向前伸 | 90° |
| `S角度` | 0°～180° | 数值增大向上抬 | 150° |
| `C角度` | 10°～120° | 数值增大时夹爪张开 | 10° |

输入 `?` 查询两板，正常会依次收到 `MAIN OK` 和 `SMALL OK`。输入 `b95` 可从上电位小幅转动底座。电脑脚本支持大小写和同一行多个动作指令，以空格分隔。输入 `R` 重连串口，`Q` 退出程序。

蓝牙、摇杆和自动动作共用角度联锁。两块板协商 A 的上限和 S 的下限，使 S 的指令角度至少比 A 大 20°，对应最少 **223 µs** 的 PWM 脉宽差。触及联锁时，电脑会显示 `ARM LIMIT` 或 `SMALL LIMIT` 并停止发送本行余下的指令。先抬高 S 可以进一步前伸 A，先收回 A 可以进一步降低 S。普通舵机没有实际角度反馈，夹爪高度和连杆间隙仍需按实机装配核对。

## 离线测试

从项目根目录运行以下命令。Python 测试通过 Unicorn 执行两块板的预编译固件，PowerShell 测试通过模拟串口检查电脑控制脚本，两者都可以在不连接机械臂的情况下运行。

```powershell
python -m pip install -r tests/requirements.txt
python -m unittest discover -s tests -v
powershell.exe -NoProfile -NonInteractive -File .\controller\tests\Test-ControlArm.ps1
```

发布前已分别从两个 Keil 工程重新编译，并将程序镜像与实机读回记录逐字节对照。下表的 SHA-256 针对从 `0x08000000` 开始的程序字节；要对照 HEX 文件，需先解码 Intel HEX 记录。

| 程序 | 字节数 | 程序字节 SHA-256 |
| --- | ---: | --- |
| MainBoard | 6460 | `2433f00d70a14eb954dcd28de866f06a6ddc3fd5fb41e9b7acbf5ca91c940b56` |
| SmallArmBoard | 3612 | `c3efde32874d8d18f39a80bfab5969eccf777676d1381f3a4deecd125e425259` |
