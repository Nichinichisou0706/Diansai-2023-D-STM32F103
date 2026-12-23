# 2023 电赛 D 题：信号调制方式识别与参数估计装置（STM32F103RCT6）

2023 年全国大学生电子设计竞赛 D 题《信号调制方式识别与参数估计装置》的 **STM32F103RCT6 + AD9220** 独立实现与硬件实测验证工程。

- **演示视频（Bilibili）**：https://www.bilibili.com/video/BV1ov3v6xEHR
- **后续 F407 升级项目（2026 电赛 F 题 & G 题）**：https://github.com/Nichinichisou0706/Diansai-2026-F-G

---

## 一、 系统架构与硬件接线

- **主控 MCU**：`STM32F103RCT6`（Cortex-M3，72 MHz，标准外设库 StdPeriph）
- **高速并行 ADC**：`AD9220`（12 位并行，模块供电 5V，与主控共地）
  - `CLK` → `PB0`（`TIM3_CH3` 输出 1.6 MHz PWM2 采样时钟）
  - `D0–D7` → `PC0–PC7`，`D8–D11` → `PC10–PC13`（`TIM3_UP` 触发 `DMA1_Channel3` 块采 8192 点）
- **解调波形输出**：`PA4`（片内 `DAC_OUT1`，`TIM7_TRGO` 200 kHz + `DMA2_Channel3` 循环输出供示波器观测）
- **显示与交互**：1.44 寸 TFT LCD（变化重绘消闪）+ `PA0 (WK_UP)` 启动键（每 0.5s 自动检测，按键可立即触发下一轮）

---

## 二、 核心算法与已验证功能（CW / AM / FM / 2ASK / 2FSK / 2PSK 全 6 类）

1. **带通欠采样与无乘法正交解调（`iqdemod.c`）**：
   - `AD9220` 以 `Fs = 72 MHz / 45 = 1.6 MHz` 对 `2 MHz` 已调载波进行带通欠采样，载波精确折叠到 `f_IF = 400 kHz = Fs / 4`；
   - `Fs / 4` 下数字正交本振退化为 `{+1, 0, -1, 0}` / `{0, -1, 0, +1}`，无需浮点乘法即可在 Cortex-M3 上完成 8 点相干 I/Q 积分，得到 `200 kHz` 包络序列 `env_buf` 与瞬时相位差序列 `frq_buf`。
2. **分层调制方式识别与参数估计**：
   - **空载双判据**：原始去直流 RMS 门限 + 载波集中度（`conc`）拦截宽带噪声；
   - **模拟调制（CW / AM / FM）**：Hamming 窗 + 广义 **Goertzel 算法** 扫描 `{1, 2, 3, 4, 5} kHz` 候选频点并计算谱纯度；AM 调幅深度 `ma` 经 **EMA + 实测 9 点分段线性查表 `correct_ma` + 双层突变重置** 修正系统偏差；
   - **数字键控（2ASK / 2FSK / 2PSK）**：
     - **2FSK**：包络门控（只取有载波段）+ K-means 双电平分离度、中间带占比与电平平衡度 `bal` 联合判决，中位数分位估码速率 `Rc ∈ {6, 8, 10} kbps` 并计算移频系数 `h`；
     - **2PSK**：恒包络守卫（变异系数 `CV`）+ 去偏置 `±π` 相位跳变尖峰检测（带回落迟滞防重复计数）与码速率估计，并作 `!is_psk` 守卫防止凹坑误判为 2ASK；
     - **2ASK**：包络方波双电平 + 低/高电平熄灭比判决，叠加高纯度 AM 反向守卫防大调制度 AM 误判；
   - **DAC 解调复现（`dacout.c`）**：支持正弦 DDS 与二进制码元波形重建，以及真实解调缓冲 `iq_dac_buf` 直出切换。

---

## 三、 开发实录的典型底层排障记录

1. **AD9220 采样乱码（时钟沿与 DMA 触发撞车）**：原 `TIM3_CH3` 配成 PWM1 模式，时钟上升沿在 `CNT=0` 与 `TIM3_UP` 触发 DMA 同刻导致读到数据翻转沿；改为 **PWM2 模式（`ARR=44, CCR3=22`）**，让 DMA 读取滞后上升沿约 `305 ns`，彻底消除乱码（见 `ad9220.c`）。
2. **DAC 输出直线无触发**：库函数初始化 `DAC_Init` 误配 `TSEL1=7`（软件触发）忽略了 `TIM7_TRGO`；改为直接按位写 `DAC->CR = 0x1015`（`TSEL1=2`、保留输出缓冲 `BOFF1=0` 驱动后级 1k 跟随器），并在重载 DMA 前轮询 `CCR & 1` 确认通道关闭防止 `CNDTR` 写入丢失（见 `dacout.c`）。
3. **小频偏 FM / 2FSK 边界误判修复**：① FM 恒包络守卫改用未补偿 `ma_raw` 防止补偿量与门限相等导致 FM 永远落入 CW；② 撤销易对 CW 噪声误触发的绝对频偏门限；③ 码元宽度估计由 20% 分位改为 **50% 中位数分位** 提升小频偏 2FSK 抗抖动能力（见 `iqdemod.c`）。

---

## 四、 目录结构

```text
.
├── D_信号调制方式识别与参数估计装置.pdf      # 2023 国赛 D 题原题面
└── STM322023D/
    ├── CORE/                                 # Cortex-M3 启动与内核文件
    ├── HARDWARE/
    │   ├── AD9220/                           # TIM3 PWM2 + DMA1_Ch3 1.6MSPS 并口采集
    │   ├── DACOUT/                           # PA4 DAC1 + TIM7 + DMA2_Ch3 循环波形输出
    │   ├── IQDEMOD/                          # Fs/4 I/Q 正交解调、Goertzel 与 6 类调制判决
    │   ├── LCD/                              # 1.44 寸 TFT LCD 驱动
    │   └── LED/                              # 状态指示灯
    ├── OBJ/BKM32.hex                         # 已编译固件（已过滤中间 .o/.crf/.d 文件）
    ├── STM32F10x_FWLib/                      # STM32F10x 标准外设库
    ├── SYSTEM/                               # sys / delay / usart 基础模块
    └── USER/                                 # main.c、中断与 Keil MDK 工程（BKM32.uvprojx）
```
