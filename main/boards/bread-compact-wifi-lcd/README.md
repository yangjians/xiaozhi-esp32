# ESP32-S3 小车 · 中文唤醒与北京天气屏

本指南适用于 Windows PowerShell 和 VS Code，板型为 `bread-compact-wifi-lcd`。先核对 [引脚定义](config.h) 和 [构建配置](config.json)。同为 ESP32-S3 的其他板型可能使用不同的屏幕、引脚和分区。

| 项目 | 本板配置 |
| --- | --- |
| 芯片与存储 | ESP32-S3，16 MB Flash，八线 PSRAM |
| 屏幕 | ST7789，240 × 320 竖屏，微信聊天样式 |
| 语音 | 简体中文，AFE 唤醒，唤醒词“你好小智” |
| 待机页 | 设备本地时间、日期、星期、北京气温和天气动效 |
| 电机 | DRV8833，A 路（右履带）接 GPIO14 / GPIO13，B 路（左履带）接 GPIO12 / GPIO11 |

## 1. 准备环境

安装 Git、ESP-IDF 及 ESP32-S3 工具链。推荐 ESP-IDF `release/v6.1`，最低版本为 6.0.1。使用 VS Code 的 PowerShell 终端，打开工程根目录。首次下载可执行以下命令，已有仓库可跳过。

```powershell
git clone --recursive https://github.com/yangjians/xiaozhi-esp32.git
Set-Location .\xiaozhi-esp32
```

在同一个终端中加载环境。把示例 SDK 路径改成实际安装位置。已打开 ESP-IDF 终端的用户可直接检查版本。

```powershell
. D:\esp\esp-idf-v6.1\export.ps1
idf.py --version
python -m esptool version
```

若系统盘空间紧张，可在编译前将临时文件和缓存放到空间充足的磁盘。以下设置仅影响当前终端及其子进程。

```powershell
$env:TEMP = (New-Item -ItemType Directory -Force D:\esp\xiaozhi-temp).FullName
$env:TMP = $env:TEMP
$env:CCACHE_DIR = 'D:\esp\xiaozhi-ccache'
$env:PYTHONUTF8 = '1'
```

## 2. 编译中文唤醒固件

在工程根目录执行。脚本会重新生成本地构建配置，首次构建需要联网下载依赖。

```powershell
python scripts/build.py bread-compact-wifi-lcd --name bread-compact-wifi-lcd --language zh-CN --wake-word nihaoxiaozhi --zip
if ($LASTEXITCODE -ne 0) { throw '编译失败，请先检查日志' }
Get-Item .\build\merged-binary.bin
Get-FileHash .\build\merged-binary.bin -Algorithm SHA256
```

用下面的命令核对配置，六项都应以 `=y` 结尾。

```powershell
Select-String -Path sdkconfig -Pattern '^CONFIG_(BOARD_TYPE_BREAD_COMPACT_WIFI_LCD|LCD_ST7789_240X320|LANGUAGE_ZH_CN|USE_WECHAT_MESSAGE_STYLE|USE_AFE_WAKE_WORD|SR_WN_WN9_NIHAOXIAOZHI_TTS)=y$'
```

- 完整镜像为 `build/merged-binary.bin`，包含引导程序、分区表、OTA 初始数据、应用和语音资源。
- 带 `--zip` 的构建会在 `releases/` 生成版本压缩包。烧录前先解压。
- 仅修改源码且板型、配置未变时，可执行 `idf.py build merge-bin` 增量编译。此命令不更新旧 ZIP，请使用新生成的 BIN。

## 3. 连接与烧录

先将小车架空，确保车轮能自由转动。用 USB 数据线连接开发板，关闭其他串口监视器。执行以下命令查看端口，将示例中的 `COM4` 换成实际端口。

```powershell
python -m serial.tools.list_ports -v
$port = 'COM4'
python -m esptool --chip esp32s3 --port $port flash-id
```

确认芯片和 Flash 容量匹配后再继续。**完整镜像写入会覆盖镜像范围内的原有数据，包括可能保存配网和激活信息的 NVS。** 先备份需要保留的数据，准备好重新配网。使用 esptool 5.x 将完整镜像写到 `0x0`，不要将单独的 `xiaozhi.bin` 写到此地址。

```powershell
python -m esptool --chip esp32s3 --port $port --baud 460800 write-flash 0x0 .\build\merged-binary.bin
```

等待写入和校验成功。若未自动重启，按一下 RST。需要保留已有 NVS 且分区布局一致时，也可以在同一构建环境中使用 `idf.py -p $port flash` 按分区写入。两种方式选一种即可。

## 4. 启动与验收

```powershell
idf.py -p $port monitor
```

按 RST 查看启动日志，按 `Ctrl+]` 退出。根据屏幕提示完成 Wi-Fi 配网和设备激活。

1. 等待联网校时。待机页应显示本地时间、日期和星期。时间沿用设备的校时设置，天气地点固定为北京。
2. 检查北京气温和动效。设备通过 HTTPS 请求 [Open-Meteo](https://open-meteo.com/en/docs) 的北京坐标天气，无需填写密钥。待机时每 15 分钟更新，失败后显示“天气暂不可用”，约 1 分钟后重试。
3. 说“你好小智”，确认切换到对话界面。结束对话后应回到天气页。
4. 如装有电机，保持车轮悬空并清空车前障碍物。说“控制小车以百分之五十的速度前进一秒钟”，检查转向及自动停止。前方测距小于 15 厘米时会触发停车。确认功能后再落地测试。

### 定时行驶和自动巡航

| 语音指令 | 行为 |
| --- | --- |
| 往前走 | 默认 80% 速度，1 秒后停 |
| 持续前进十秒 / 前进一分钟 | 定时前进，遇障停车，不自行绕行 |
| 一直往前走 / 持续前进 / 开启自动巡航 | 调用 `self.car.cruise`，最多 60 秒，遇障尝试绕行 |
| 以 50% 速度一直往前走 | 巡航前进速度 50%，转向使用独立参数 |
| 停下 / 关闭巡航 | 退出巡航并停车，扫描或转向中同样有效 |

**定时手动前进保留测距故障告警后继续行驶的设置，故障期间可能撞车。自动巡航遇到测距错误会停车。** 先架空履带测试方向和停车键，再在远离台阶、人员和宠物的空旷平地有人看护下试车。单个前向探头不能覆盖履带侧面、后方和地面落差。

- 前进指令 `self.car.forward` 的 100–60000 ms 为定时模式，旧参数 0 转到巡航。倒车和原地转向最长 10 秒。巡航默认速度 80%，扫描、等待和转向计入同一 60 秒时限。重复巡航请求不会延长时间。
- 巡航先回正测距。前方有效距离小于 150 mm 时停车，用舵机依次查看 30°（左）和 150°（右），回正后再转车身。只选择有明确读数且至少 300 mm 的方向，较远者优先，相同选左。超量程不算已确认的侧向净空。两侧均不满足条件、测距故障或转向后仍有近障时结束巡航并显示原因。
- 转向采用 `car_controller.h` 的 `AUTO_TURN_SPEED=65` 和 `AUTO_TURN_MS=400`，不代表固定角度。转完后停稳并重新测距再前进。校准时先确认 30° 确实朝车身左侧、150° 朝右侧，再根据地面摩擦和电量调整转向时长。
- BOOT 键、语音停车、控制连接断开及手动驾驶接管都会取消巡航。激光扫描中途停车不会自动续跑。主动转头或手动扫描也退出巡航。语音和断线检测可能有延迟。
- 日志 `Cruise started` 表示进入巡航，`Cruise left_mm` 显示两侧距离，`Cruise turn` 显示选择方向，`Cruise forward remaining_ms` 表示剩余时间。若看到 `Drive ... (timed)`，则为普通定时行驶。

### 排查提前停车

架空履带，头部朝前，说“持续前进十秒”。检查串口：

- `Forward requested duration_ms=10000` 表示收到了十秒指令。若为 1000，检查云端工具参数。若为 60000，表示单次前进 60 秒。
- `Timed move completed` 表示正常到时。日志 `Obstacle at 20 mm` 表示测距完成且读数过近，立即停车，检查探头前方遮挡和安装角度。
- `Range fault` 表示测距不可用。对应 ToF 日志的 `raw_mm` 仅用于调试，不能作为实际距离。检查供电、线路及传感器状态。超量程查询仍返回 -1。

## 5. 常见问题

| 现象 | 检查方法 |
| --- | --- |
| `No space left on device` 或 `Failed to run kconfgen` | 打开 `build/log/` 下同编号的 stdout 和 stderr 文件，检查工程盘及临时目录所在磁盘的剩余空间。按第 1 节调整路径后重编。 |
| 一直显示 `Connecting...` | 按住 BOOT，短按 RST，松开 BOOT，重新检查串口号后重试。传输不稳定可降至 115200 波特率。 |
| 仍显示笑脸 | 确认设备处于待机状态，核对第 2 节配置、BIN 时间戳和烧录端口，排除误用旧 ZIP。 |
| 时钟正常但天气不可用 | 检查设备网络能否解析并访问 `api.open-meteo.com`。天气逻辑见 [beijing_display.h](beijing_display.h)。 |
| 小车回答了但电机不转 | 检查启动日志中的 `DRV8833 ready`、`self.car.forward` 注册信息以及 `Obstacle at` 停车提示。工具注册不代表已执行，另需核对电机供电、共地和 [驱动引脚](motor_driver.h)。 |

## 6. VL53L0X 串口检查

保持 SDA=GPIO17、SCL=GPIO2。启动时读取出厂 SPAD 位图、加载默认调参表，执行 VHV 和相位校准后进入连续测距。单次预算约 33 ms，控制器每轮等待 50 ms 后轮询（实际间隔另计任务调度及总线耗时），扫描期间由扫描任务读取。初始化失败会打印具体阶段。

架空履带并将头部回正，打开串口监视器，无需语音调用。正常时约每秒显示一次 ToF 日志。将平整纸板分别放在探头前 30 cm 和 50 cm 处，观察 mm 是否随距离变化。angle 是舵机指令角度，没有实际位置反馈。no_target 和 mm=-1 表示本次量程内未发现目标，故障日志里的 raw_mm 仅用于排查。有效读数小于 150 mm 仍立即触发停车，不等待多次确认。启动校准不包含外壳串扰或距离偏移标定。

### 手动前进保护

当前未安装循迹模块，`car_controller.h` 中 `ENABLE_LINE_FOLLOW=false`。不初始化循迹 GPIO8/9，不启动循迹任务，也不注册 `self.car.line_follow`。将来安装两路 TCRT5000 后可将该常量改为 true 并重新编译。

- 启动时电机保持停止，只采用新数据。遇到未更新或暂时的信号质量错误，间隔约 40 ms 再测，最多重试三次。有效近障拒绝启动。重测期间按 BOOT 或断开控制连接会取消启动。
- 沿用超量程判据，设备状态 4 或 11 且距离码为 8190 或 8191 时记录 no_target，允许启动。其他错误不作为道路畅通的依据。测距有盲区，未发现目标不能保证前方安全。
- 行驶时不等多次确认。有效近障触发保护停车，未更新时最多沿用 120 ms 内的读数。连续五次通信失败、未初始化或数据停更会尝试重新初始化，尝试间隔至少 5 秒。光学信号异常只继续采样。恢复后继续监测，不重新计时，不自行启动电机。
- 架空履带验证普通前进、持续前进十秒、障碍停车、断线停车和重连不自启。普通定时行驶从电机启动时开始计时，自动巡航从接受指令时开始计时。

初始化流程参考 [Pololu VL53L0X](https://github.com/pololu/vl53l0x-arduino) 和 ST API，分发固件时请一并附上 [许可声明](VL53L0X_LICENSE.txt)。

### 转向后重新测距

转向工具返回表示已开始转动。车身仍在转向或倒车时，距离查询会提示停稳后重测。停车查询、每次前进前和分方向扫描时，固件清除缓存和传感器中待取的结果，跳过过渡帧，再读取新数据。手动搬动车身后也请先放稳。前进期间的避障轮询不执行上述等待。

架空履带测试：用近处纸板触发停车，再转向并移开纸板，查询距离应对应新方向。反向测试时把纸板放在新方向 10 cm 处，确认前进被阻止。故障只告警的设置仍生效，无法获得可靠测距时请自行停车。
