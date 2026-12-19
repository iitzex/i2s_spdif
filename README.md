# I2S → PEQ → S/PDIF（Colorlight i5）

Open-source ECP5 FPGA audio pipeline for Colorlight i5: I2S capture, async
FIFO, per-channel parametric EQ, and IEC 60958 consumer S/PDIF output, with
self-checking simulations and JTAG diagnostics.

[![CI](https://github.com/iitzex/i2s-spdif/actions/workflows/ci.yml/badge.svg)](https://github.com/iitzex/i2s-spdif/actions/workflows/ci.yml)

**License:** [MIT](LICENSE)

標準 I2S（MSB delayed 1 bit、64fs）→ async FIFO → 立體聲參數等化器 →
IEC 60958 consumer / S/PDIF biphase-mark 單線輸出。包含板級音訊路徑、
self-checking testbench、verilator lint，以及 Colorlight i5
（LFE5U-25F-6BG381C）的板級設計。

- [架構總覽](#架構總覽)
- [目錄結構](#目錄結構)
- [檔案](#檔案)
- [板級音訊路徑介面與時序假設](#板級音訊路徑介面與時序假設)
- [板級設計](#板級設計)
- [I/O Pin Naming Convention](#io-pin-naming-convention)
- [建置與燒錄](#建置與燒錄)
- [JTAG debug](#jtag-debug)
- [Replay TB + VCD](#replay-tb--vcdi2s-debug-建議入口)
- [Runtime EQ 調校](#runtime-eq-調校)
- [驗證紀錄](#驗證紀錄2026-12-07)
- [已知限制](#已知限制)
- [附註](#附註)

## 架構總覽

```
外部音源（Colorlight i5 引腳）
  MCLK 22.4 MHz ──┬─ passthrough → MCLK_P (D1)
  BCLK 2.9 MHz ──┼─ passthrough → BCLK_P (C1)
  LRCK 44.1 kHz ─┼─ passthrough → LRCK_P (C2)
  DATA              ─┴─ passthrough → DIN_P (E3)
       │（同一組外部 I2S 也餵音訊路徑）
       ▼
i2s_rx（bclk 域，輸出 {wr_channel, sample}）
  └→ i2s_activity_led（樣本振幅 → core_clk PWM → U16）
  → fifo_async（BRAM 2048×25 = 24-bit sample + 1-bit channel，bclk → core_clk；
    讀端輸出 rd_level 佔用量）
  → fifo_read_ctrl（core_clk 域：level-based prefill gate + underrun 計數
    + level min/max telemetry）
  → peq_stereo（core_clk 域：以真實 channel bit 選 L/R 獨立狀態；每聲道
    N_BANDS=2 級聯 TDF2 biquad（Q8.15），由 peq_engine 以**單一共用 24×24
    乘法器分時復用**（每 band 7 cycles）；係數可由 JTAG runtime 載入
    （peq_coef_load，POR = 編譯常數）；sample_pop 是 88.2 kHz 的交錯 strobe）
  → spdif_tx（core_clk 域：BMC 編碼 + 音量；preamble/C-bit 跟隨樣本自己的
    channel bit，CHANNEL_FROM_SAMPLE=1）
  → 24→16 bit 截斷：round-to-nearest + 飽和 + **TPDF dither**（±1 LSB16，
    兩顆 LFSR；TPDF_DITHER 參數預設開）
  → spdif_out_ioff（IOLOGIC）→ SPDIF_OUT

觀測（與音訊路徑隔離）：
spdif_debug（snapshot-CDC 到 mclk）→ ecp5_jtagg_ila（ecp5-JTAGG，JTAGG
 hard primitive，12 probe channels + BRAM ILA ch12–14）→ host/ 腳本
```

三個時脈域，各自有獨立的 POR 計數器：

| 時脈 | 來源 | 頻率 | 用途 |
| --- | --- | --- | --- |
| `MCLK` | 外部 MCLK | 22.4 MHz | passthrough、全部觀測邏輯 |
| `bclk` | 外部 BCLK | 2.9 MHz（64·Fs） | `i2s_rx` 採樣、FIFO 寫入端 |
| `core_clk` | MCLK ÷ `CORE_CLK_DIV`（=4） | 5.6 MHz（128·Fs） | FIFO 讀取端、`spdif_tx`、SPDIF_OUT 輸出 retime |

關鍵設計約定：

- **不是 sample rate conversion**：FIFO 讀寫率必須長期相等才不漂移，
  靠 `wr_drop` / `rd_und` 飽和計數器（JTAG ch1）與 `level_min/max`
  （ch8）監測。
- **Channel-aware**：channel bit 由 `i2s_rx` 產生、隨樣本走完整條
  pipeline（FIFO 17-bit → `peq_stereo.sample_ch` → `spdif_tx.sample_ch`），
  不靠 strobe 奇偶推導；掉樣本不會交換 L/R。
- **FIFO trial**：板級 FIFO 擴為 2048 words，從 1024 words 中點啟動；
  啟動後不因低水位重新 prefill，直到真正空 FIFO 才產生 underrun。這避免
  8→32 words 的批次停讀，但不會修正持續的時鐘頻率差；中點只提供雙向
  buffer headroom，長期漂移仍需時鐘同步或 sample-rate correction。
- FIFO 空時 `spdif_tx` **重複上一個樣本**而非停線——停線會丟 S/PDIF
  framing、聽起來是 click；重複樣本不會。這個事件以 `underrun` 輸出
  計數進 `rd_und`（JTAG ch1）；`rd_und` 現在是真 underrun 計數
  （舊的 `sample_pop && empty` 條件在數學上不可能成立，已隨 dead-port
  移除）。
- **PEQ 量化**：Q8.15 TDF2、48-bit accumulator、**1st-order error
  feedback**（truncation 曾讓零輸入停在 -2 LSB、round-to-nearest 在
  -23 LSB，EF 停在 0 且 DC mean 精確；TB 量測並鎖住）。內部全程 24-bit；
  最終 24→16 截斷點加 TPDF dither（`TPDF_DITHER` 預設開）。
- **PEQ 多頻段 + runtime 係數**：`peq_engine` 每聲道 N_BANDS 級聯，共用一顆
  24×24 乘法器分時復用（DSP 18→12）；係數經 ER2 reserved indices
  （0x6B–0x6F，見下方 reserved indices 表）由 `host/peq_load.py` runtime
  載入，POR = 編譯常數，
  詳見 [Runtime EQ 調校](#runtime-eq-調校)。JTAGG 的 JUPDATE 是 LEVEL
  （fast path 可跨兩個 jtck edge），loader 內已 edge-detect——直餵 level
  會每寫入位移兩次（zero 影像碰巧活、真係數 self-oscillate，2026-12-19）。
- **Observation 跨域用 `cdc_snapshot`**（source 端 snapshot + toggle
  handshake），不是逐 bit 2FF：多 bit 匯流排不會撕裂。monotonic 計數器
  仍建議 JTAG 讀兩次比對。
- U16 音量燈從 I2S 接收樣本取絕對振幅，以平方律增加亮度對比；約 25% /
  50% / 100% 振幅分別對應 8% / 27% / 近全亮。有效樣本最低亮度為 4/256；
  沒新樣本則每約 2.9 ms 降一階，約 0.74 s 平滑熄滅。
  樣本跨到 `core_clk` 後才更新 PWM，不改動 FIFO 或音訊資料路徑。
- `SPDIF_OUT` 在 PIO 端 IOLOGIC retime（`syn_useioff` 只是 hint，以 build log
  的 `IOLOGIC component spdif_out_ioff...` 為準）。**IOFF 的 Q 不可回饋
  fabric**，否則 nextpnr packing 失敗，故觀測訊號取自 IOFF 之前的 net。
- `core_clk` 由 fabric 除頻產生，刻意不用 PLL：PLL 會改變相位，
  可能讓 I2S 取樣錯位。
- Verilator lint 由 `make lint` 執行（`-Wall -DSIM`）。

## 目錄結構

| 目錄 | 內容 |
| --- | --- |
| `rtl/` | 板級音訊路徑與共用 Verilog RTL |
| `tb/` | testbench、test-only decoder/checker、golden encoder |
| `host/` | JTAG 觀測 python 工具 |
| `out/` | 所有產生檔（TB 執行檔、VCD、json/config/bit）；`make clean` 會整個刪除 |
| （根目錄） | `Makefile`、`README.md`、`pins_i5.lpf` |
| `.github/workflows/` | GitHub Actions：執行 lint 與模擬 |

## 檔案

### rtl/（音訊路徑）

| 檔案 | 用途 |
| --- | --- |
| `spdif_tx.v` | 唯一的 BMC encoder；板級使用 `AUDIO_WIDTH=16`、`CHANNEL_FROM_SAMPLE=1`，preamble/C-bit channel 依據 sample 的 `sample_ch`。輸出 `underrun`（subframe 開始但無新樣本）。16-bit gain 在 `start_tx` 鎖存 sample 以切開 BRAM→gain 組合路徑 |
| `i2s_rx.v` | BCLK 取樣；輸出 `wr_data` + `wr_channel`（0=left, 1=right） |
| `fifo_async.v` | async BRAM FIFO；板級 **WIDTH=17（16-bit sample + channel bit）**、2048 深；讀端輸出 `rd_level` 佔用量（Gray→binary 同步寫指標） |
| `i2s_spdif_fifo.v` | 板級音訊路徑接線：`i2s_rx` → `fifo_async` → `peq_stereo` → `spdif_tx`，加上跨域統計、prefill、telemetry；不含演算法 |
| `i2s_input_mon.v` | BCLK 域輸入統計（peak / clip / drop / jump），飽和計數，只給 JTAG；取樣自進 FIFO 的 top-16（`fifo_wr16`） |
| `fifo_read_ctrl.v` | core 域 **level-based prefill gate**（`PREFILL_WORDS`/`UNDERFILL_WORDS`）+ 真 underrun 計數（`tx_underrun`）+ `level_min/level_max` telemetry |
| `peq_engine.v` | 多頻段 PEQ 核心：每聲道 N_BANDS 級聯 TDF2 biquad（Q8.15、48-bit accumulator、1st-order EF），**單一共用 24×24 乘法器分時復用**（每 band 7 cycles）；輸出 `busy` 與 TEMP `dbg`（FSM state） |
| `peq_coef_load.v` | runtime 係數載入：ER2 0x6B–0x6F 協定（count-based framing；load 中僅 0x6E 特殊 = restart，其餘皆為 data）、JTCK→core CDC（busy-gated atomic copy）、POR = 編譯常數、commit 可附 state clear |
| `peq_stereo.v` | 板級 PEQ 外殼：以**真實 channel bit** 選 L/R 獨立狀態；串接 `peq_coef_load`（runtime 係數）與 `peq_engine`（級聯濾波）；輸出 `sample_ch_out`（跟樣本同 pipeline）與 `dbg_peq_clip`（左右飽和取 max）。共用一組狀態會讓實際 Fs 變 88.2 kHz（+3 dB 跑到 2 kHz）並造成左右串音。編譯係數影像定義在單一 `COEF_COMPILED`（同時是 `coef_active` port default 與 `coef_defaults` output 的來源） |
| `fs_detect.v` | 以 CLK25 量 LRCK 週期分類 44.1/48 kHz，PEQ 係數 bank 選擇（偵測消失時保留 last bank） |
| `i2s_activity_led.v` | I2S 樣本振幅轉為 U16 active-low PWM 音量燈；無新樣本時平滑衰減 |
| `top_i2s_spdif.v` | 板級頂層：pass-through、clock、audio path、U16 音量燈、debug/JTAG 接線。**無外部 reset pin**（各域 POR 自動放行） |

### rtl/（觀測，不影響音訊）

| 檔案 | 用途 |
| --- | --- |
| `spdif_debug.v` | 所有 observation 集中於此：spdif_out 解碼比對、interval monitor、channel packing（**12 channels**）；跨域欄位經 `cdc_snapshot`（source 端 snapshot + toggle） |
| `cdc_snapshot.v` | 原子 multi-bit CDC：source 端 `if(din!=snap) snap<=din; toggle<=~toggle`，dst 端 2FF toggle 後取 snapshot；取代逐 bit 2FF |
| `spdif_rx_probe.v` | 獨立 BMC 接收解碼器（spdif_out，debug/reference 用）；`spdif_pre`（Z/X/Y）已解出但未上 JTAG，保留供 probing |
| `ecp5_jtagg_debug.v` / `ecp5_jtagg_ila.v` / `datapath_ila_bram.v` | ecp5-JTAGG：JTAGG ER1/ER2 debug port + BRAM ILA（512×32，trigger=underrun，burst 讀出），probe `CHANNELS=12` + ILA ch12–14；JTAGG 輸出在 JTCK negedge bank 進 fabric（ER2 placement-immune）；`er2_wdata` 在 commit edge latch（`wr_data` CDC 與 TCK rate 無關） |
| `jitter_mon.v` | spdif_out / b1 edge-interval 統計 |

（舊 `sync_2ff.v` 已刪除：最後四個實例被 `cdc_snapshot` 取代。）

### tb/

| 檔案 | 用途 |
| --- | --- |
| `bmc_check.v` | test-only 獨立 BMC decoder/checker；板級整合/replay TB 用 half-cell 取樣，encoder crosscheck 用 4x oversampling，不復用 DUT 編碼邏輯 |
| `i2s_to_spdif_golden.v` | test-only 舊版 I2S/SPDIF reference，供 `spdif_tx` encoder 交叉比對（不進板級 bitstream） |
| `tb_spdif_crosscheck.v` | 舊版 golden vs 共用 encoder：handoff 由 TB 自行產生（不參考 golden internals），逐 subframe 比對完整 28-bit payload、preamble、C bit、parity |
| `tb_i2s_spdif_fifo.v` | **板級路徑整合 TB**（`make sim_board`）：獨立 BCLK 域灌 16-bit I2S，經 FIFO/PEQ/SPDIF；驗 L/R 路由、聲道順序、BMC 邊界、preamble、parity、V/U 與 underrun 接線 |
| `tb_audio_passthrough.v` | **端到端音訊合約 TB**（`make sim_passthrough`）：X/Z 哨兵（critical 控制線不得為 unknown）、FIFO 讀指標必須前進、X/Y preamble 成對、decoded payload 不得為零、level 不得釘全滿。針對「合法但靜音 S/PDIF」bug class（2026-12-07） |
| `tb_cdc_snapshot.v` | `cdc_snapshot` 單元 TB（`make sim_cdc`）：多 bit 來回不撕裂 |
| `tb_p3_24bit_capture.v` | P3-2(A) 24-bit capture（`make sim_p3_2a`）：24-bit I2S → top-16 → PEQ → 輸出仍 16-bit + gain 224 |
| `tb_spdif_debug.v` | `spdif_debug` 的 self-check（channel layout + payload 比對） |
| `tb_jitter_mon.v` | `jitter_mon` 的仿真 testbench |
| `replay_tb.v` | 文字檔回放至板級音訊路徑並輸出 VCD，見 [Replay TB](#replay-tb--vcdi2s-debug-建議入口) |
| `tb_i2s_rx.v` | I2S 接收器已知樣本測試（`make sim_i2s_rx`） |
| `tb_spdif_tx.v` / `tb_fifo_async.v` | 單元 testbench（手動 iverilog 編譯，Makefile 未整合） |
| `tb_peq_engine.v` | `peq_engine` 單元自我檢查：impulse response（bit-exact vs Python 參考，級聯 == 舊單 biquad）、EF tail、DC mean、飽和、bank 切換；`make sim_peq` |
| `tb_peq_coef_load.v` | `peq_coef_load` 自我檢查：framing、commit/keep/clear、busy retry、**JUPDATE level-width**（2/3 cycles 各 shift 一次）；`make sim_coef` |
| `tb_peq_stereo.v` | `peq_stereo` 自我檢查：交錯 L/R 下 1 kHz +3 dB、2 kHz 近平坦、靜音聲道無串音；`make sim_peq` |
| `tb_i2s_input_mon.v` | `i2s_input_mon` 自我檢查：peak 只追正值、clip/jump 計數、drop 飽和；`make sim_path` |
| `tb_i2s_activity_led.v` | `i2s_activity_led` 自我檢查：正負振幅、靜音亮度底限、PWM 極性及無樣本衰減；`make sim_activity` |
| `tb_fifo_read_ctrl.v` | `fifo_read_ctrl` 自我檢查：level-prefill、underfill 重新等待、`rd_valid` gate、underrun 飽和、level min/max；`make sim_path` |

### host/ 與根目錄

| 檔案 | 用途 |
| --- | --- |
| `host/jtag_watch.py` | JTAGG 長時監控：`--mode payload / anomaly / interval` |
| `host/jtag_common.py` | ER1/ER2 讀取共用邏輯（legacy select+read 與 auto-rotate burst）、`write_er2`（reserved-index 控制寫入，含 verify=False 模式） |
| `host/peq_load.py` | **runtime EQ 調校**：`--set`/`--show`/`--save`/`--load`（JSON preset）/`--clear-state`/`--selfcheck`（打包黃金檢查） |
| `host/peq_response.py` | MEASURE build 掃頻量測：實測 PEQ 響應 vs 量化係數的解析 model（max delta 報表）；`--selfcheck` 檢查 signed LUT + cascade 黃金值，已併入 `make test` |
| `host/peq_verify.py` + `host/presets/` | PEQ cascade 板測驗收：依序載入 repo preset、掃頻、與 cascade model 比對，最後 clear-state 還原；`make verify-peq` 一條指令含兩次 flash |
| `host/ila_read.py` | BRAM ILA capture 讀出（fast 長 scan 與 `--slow` 逐字模式） |
| `host/ila_ctl.py` | ILA 觸發源選擇 / arm / 狀態（ER2 0x70–0x77 控制通道） |
| `host/jtag_er2_check.py` | ER2 板級自檢：全通道 select+readback 掃描（含 magic）、out-of-range clamp、N 筆 verified 寫入 stress、`--loader` 走一趟 defaults image commit（NORMAL build）；flash 後一條指令 |
| `Makefile` | `make lint`、仿真、板級 synth / build / flash / sram |
| `pins_i5.lpf` | i5 腳位約束（見下） |

## 板級音訊路徑介面與時序假設

| 訊號 | 定義 |
| --- | --- |
| `core_clk` | MCLK 除頻；板級為 128 × Fs，供 FIFO 讀端、PEQ、SPDIF encoder 使用 |
| `bclk` | 外部 64 × Fs；`i2s_rx` 直接在此 clock domain 擷取，與 `core_clk` 經 async FIFO 解耦 |
| `lrck` | 0 = 左聲道，1 = 右聲道；在 `bclk` 下降沿變化 |
| `i2s_data` | `bclk` 下降沿變化、上升沿取樣；板級標準 I2S，MSB 延後 LRCK 一個 BCLK（`I2S_DELAY=1`） |
| reset | `core_clk` 與 `bclk` 各自由 POR counter 放行 |
| `sample_ch` / `underrun` | `spdif_tx` 的樣本聲道標記與 underrun 事件 pulse |
| `spdif_out` | BMC 編碼後的 S/PDIF 輸出 |

### 單一 BMC encoder

`spdif_tx.v` 是唯一編碼器：板級用 `VOLUME_GAIN_Q8=224`（`224/256=0.875`）、
`C_FRAME_MODE=0`、`CHANNEL_FROM_SAMPLE=1`。`C_FRAME_MODE=1` 僅供測試時重現
舊版 golden 在 right subframe 提早一個 slot 計算 C bit 的行為。
`make -B sim_crosscheck` 以舊版 golden 與共用 encoder 比對 16/24-bit、
`I2S_DELAY=0/1` 的編碼；實際板級 I2S 擷取與後續處理則由 `sim_board` 驗證。

### S/PDIF 編碼（已證實）

- Subframe 32 bit：slot 0–3 preamble、4–7 AUX、8–27 audio（20 bit）、
  28 V、29 U、30 C、31 even parity。
- 16-bit audio 放在 slot 12–27，slot 8–11 與 AUX（slot 4–7）補 0；
  24-bit audio 放在 slot 4–27（AUX 承載低 4 bit）。
- Biphase-mark：每 bit 兩個 half-cell；第一 half-cell 與前一相反；
  bit=0 第二 half-cell 不變，bit=1 再跳變。
- Preamble（前級狀態=0）：Z `11101000`、X `11100010`、Y `11100100`；
  前級狀態=1 時取互補。三種 preamble 皆以 `111` 開頭（RTL 中
  `pre_start_msb=1'b1` 即此事实）。
- Channel status 與 DSPi 一致：byte0 = `0x04`（consumer / PCM / copy
  permitted）、byte4 = `0x0B`（word length 24-bit）；192-frame block 中
  只有 frame index 2 / 32 / 33 / 35 的 C bit 為 1，V/U 固定為 0。
  Parity 是對 slot 4–30（含 C bit）算偶同位。

此配置是 DAC 能正常出聲的關鍵：早期 V/U/C 全為 0（channel status 全 0）
時，BMC / preamble / audio 都正確、FPGA 端獨立解碼也 lock=1，但 DAC 沒聲音。

來源：

- IEC 60958-1:2021 preamble table（**已證實**）：
  https://cdn.standards.iteh.ai/samples/101994/f39cdfb50ebe4cb69ad91e0384bb90c0/IEC-60958-1-2021.pdf
- ST AN5073（**已證實**）：
  https://www.st.com/resource/en/application_note/an5073-receiving-spdif-audio-stream-with-the-stm32f4f7h7-series-stmicroelectronics.pdf
- DSPi `pico-extras/.../audio_spdif_multi/audio_spdif.c`、
  `audio_spdif_bmc.pio`、`sample_encoding.h`（**已證實**）：BMC half-cell
  順序、preamble 低準位 run count、sample 位元配置與 channel status 的參考。
- DSPi `firmware/DSPi/i2s_input.pio`（**已證實**）：標準 I2S 在 LRCK edge
  後延遲一個 BCLK 才是 MSB，因此板級用 `I2S_DELAY=1`。

舊版 reference 的時序組合由 encoder crosscheck 覆蓋；實際板級路徑固定使用
16-bit、標準 I2S（`I2S_DELAY=1`）。DAC 光纖輸入已實際出聲。

## 板級設計

外部 I2S 四條訊號同時直接導出，並餵給音訊路徑：

| 訊號 | 頂層 port | 輸入 pin | 直接輸出 | 實際頻率 |
| --- | --- | --- | --- | --- |
| MCLK | `MCLK` | **K18** | `MCLK_P` | 22.4 MHz = 512 × Fs |
| BCLK | `BCLK` | **R17** | `BCLK_P` | 2.9 MHz = 64 × Fs |
| LRCK | `LRCK` | **T18** | `LRCK_P` | 44.1 kHz = Fs |
| DATA | `DATA` | **M17** | `DIN_P` | 16-bit MSB first |
| S/PDIF out | — | — | `SPDIF_OUT` | BMC encoded，`DRIVE=4 SLEWRATE=SLOW`（見 `pins_i5.lpf`） |
| 音量 LED | `led_n` | — | **U16** | active-low open-drain；亮度依 I2S 樣本振幅 |

> **新 pinmap（K18/T18/R17/M17）的實體接線尚未在板上驗證**；P&R 已確認
> pin 合法、無 unconstrained。K18 現在只給 MCLK（文件不再聲稱與 reset
> button 共用）；**沒有外部 reset pin**（各域 POR 自動放行；曾評估
> reset→R7，但 `R7` 在 CABGA381 不存在，已還原）。

`AUDIO_WIDTH = 16` + `I2S_DELAY = 1`：標準 I2S 在 LRCK edge 後延遲一個 BCLK
才出現 MSB，取該 channel slot 的前 16 個資料 bit；S/PDIF slot 8–11 與 AUX 補 0。
`CORE_CLK_DIV = 4`：core clk = MCLK/4 ≈ 5.6 MHz = 128 × Fs，符合 IP 需求。
若 MCLK 不是 512 × Fs，修改 `rtl/top_i2s_spdif.v` 的 `CORE_CLK_DIV`（1 / 2 / 4）。

24-bit capture（P3-2A，選配）：`i2s_spdif_fifo` 支援 `AUDIO_WIDTH=24`
（top-16 進 PEQ，輸出仍 16-bit + gain 224；board 目前維持 16-bit，
`make sim_p3_2a` 驗證）。**不是 24-bit 輸出**；需真 24-bit 來源才可開。

> 曾有 `b1` / `d2` 對調的錯誤，導致 `lr_edge` 每週期成立、`SPDIF_OUT` 變成
> 0x5555/0xAAAA 交替波形；現已修正。


## I/O Pin Naming Convention

The I2S passthrough output ports use a `_P` suffix, matching the LPF
constraints (`pins_i5.lpf`):

| Port (RTL + LPF) | Site | Description |
|------------------|------|-------------|
| `MCLK_P`         | D1   | Master clock passthrough (22.4 MHz = 512×Fs) |
| `BCLK_P`         | C1   | Bit clock passthrough (2.9 MHz = 64×Fs) |
| `LRCK_P`         | C2   | Frame clock / LRCK passthrough (44.1 kHz = Fs) |
| `DIN_P`          | E3   | I2S data passthrough (DATA) |

> Passthrough 輸出腳位選在 D1/C1/C2/E3（排針易於示波器取樣）；SPDIF_OUT
> 仍在 site D20。實體腳位以 `pins_i5.lpf` 為準。

External I2S input ports remain `MCLK` (K18) / `BCLK` (R17) / `LRCK` (T18) /
`DATA` (M17); `_P` marks the passthrough outputs. Actual FPGA pin sites are
unchanged by this rename.

## 建置與燒錄

```sh
cd i2s_spdif
make lint           # verilator --lint-only -Wall -DSIM（non-fail，目前 0 warning）
make sim            # 主套件；失敗會非零 exit，勿用 pipe 吃掉 exit code
make sim_ila        # ILA sample 介面 + BRAM ILA（邊界/隨機/guard）
make sim_jtag       # ecp5_jtagg_debug + ecp5_jtagg_ila 整合 TB
make check-vendor   # 驗證 vendored ecp5-JTAGG 檔案與 ../ecp5-JTAGG 一致
make sim_board      # board-path 整合 TB（L/R、順序、rd_und）
make sim_passthrough # 端到端音訊合約：X/Z 哨兵、rd_ptr 前進、payload 不為零
make sim_i2s_rx     # I2S receiver 已知樣本測試
make sim_cdc        # cdc_snapshot 單元 TB
make sim_crosscheck # 原始 golden encoder vs 共用 spdif_tx（逐 bit 比對）
make sim_debug      # spdif_debug 仿真（channel packing + payload 比對）
make sim_jitter     # jitter_mon 仿真
make sim_peq        # peq_biquad + peq_stereo 單元測試
make sim_path       # i2s_input_mon + fifo_read_ctrl 單元測試
make sim_p3_2a      # 24-bit capture 單元 TB
make replay         # 文字檔回放 + VCD（見下節）
make synth          # board-level synthesis（等同 make synth-board）
make build          # 產生 out/top_i2s_spdif.bit
make flash          # 寫入 SPI flash 並讀回驗證 + Refresh 重新組態（可靠）
make reset          # = flash 路徑的完整重置（見下警告）
make sram           # 只載入 SRAM（重開機即消失；見下警告）
make clean          # 清除產生檔（整個 out/）
```

> **`make sram`（裸 SRAM 載入）在 dirtyJtag 這條線上不可靠**（2026-12-07 實測）：
> 偶發 `CRC ERR / EXEC Error`，更危險的是可能**回報 Done 但裝置停在空白狀態**
> （bitstream 沒在跑）。空白裝置的簽名：JTAGG ER1/ER2 讀回全 `0x00000000`。
> 要重置板子一律用 `make reset`（走 flash + verify + Refresh 路徑）或
> `make flash`；懷疑板子空白時也用 `make flash` 恢復。

改 RTL / LPF 後用 `make -B` 重跑，避免吃到舊 cache；每次 P&R 變更把 log
留檔，確認 clock promoting / IOLOGIC / critical path 三項再燒錄。
燒錄前順序：sim → synth → build → SRAM → JTAG → flash。

燒錄使用 `openFPGALoader -c dirtyJtag --freq=6000000`（`DIRTYJTAG_PATH`
指到 `../looptest`）；板載 flash 為 GigaDevice GD25Q16C（16 Mb）。
Bitstream 預設以 `ecppack --compress --freq 38.8` 打包：
壓縮可縮小檔案，38.8 MHz 配置時鐘用於加快 SPI flash 配置；
可用 `make build ECPPACK_OPTS="..."` 覆寫。此 sysCONFIG 選項須經板上冷開機
確認後才算驗證；一般 `make sram` 的 JTAG 載入不驗證 SPI flash 開機路徑。

CI（`.github/workflows/ci.yml`）：裝 iverilog + verilator，
先 `make lint`（non-fail，只報 warning 數，目前 0）再
`make -B sim sim_ila sim_peq sim_clkmon sim_jitter`（共 33 項 PASS）；
不含 synth/P&R，不碰 `pins_i5.lpf`。

**Vendored 檔案**：`rtl/ecp5_jtagg_*.v`、`rtl/datapath_ila_bram.v`、
`tb/tb_ecp5_jtagg_*.v`、`tb/tb_datapath_ila_bram_*.v`、
`tb/jtag_tap_model.vh`、`host/{dirtyjtag,jtag_common,ila_read}.py`
來自 ecp5-JTAGG repo（source of truth）。先在那邊改、再複製過來，
`make check-vendor` 驗證兩邊一致（sibling checkout 不存在時跳過）。

## JTAG debug

`rtl/ecp5_jtagg_ila.v`（ecp5-JTAGG）使用 ECP5 硬體 JTAGG（ER1 / ER2），不需佔用一般 IO，
probe `CHANNELS=14` + ILA 三個 channel（ER2 帶 7-bit index，硬體上限 128 ch）。所有 observation 集中在 `rtl/spdif_debug.v`；跨域欄位先經
`cdc_snapshot`（source 端 snapshot + toggle handshake）同步到 `mclk` 才打包，
多 bit channel 不會撕裂。**monotonic 計數器仍建議讀兩次比對**。
ER2 的 8-bit bit counter 修正後，`select_channel()` 可穩定選到 ch0–ch9；
ch0 仍是 TAP reset 後的 ER1 預設頻道。

**ER2 reserved indices**（寫入 7-bit payload 的特別語意，其餘 0x00–0x10 為
channel select）：

| index | 語意 |
| --- | --- |
| `0x6B` | PEQ 係數載入：**unlock**（後續命令需要它；防 config bitstream 的隨機 ER2 traffic 誤觸）。load 進行中時是資料 chunk |
| `0x6D` | PEQ 係數載入：commit（+ filter state clear） |
| `0x6E` | PEQ 係數載入：start；後續 69 個 ER2 寫入 = 7-bit 資料 chunk（count-based framing；load 中再寫 = restart framing，host 整串重試依賴它。資料 chunk 不得為 0x6E，`peq_load.py` 會預先拒絕） |
| `0x6F` | PEQ 係數載入：commit（filter state 保留） |
| `0x6F` | PEQ 係數載入：commit（filter state 保留） |
| `0x70`–`0x77` | ILA 控制：觸發源選擇 / arm（見 `host/ila_ctl.py`） |
| `0x7F` | auto-rotate 模式（channel 從 0 輪掃） |

| channel | 內容 |
| --- | --- |
| ch0 | `{A5, spdif_mismatch[7:0], spdif_unlock[7:0], spdif_bad_cnt[3:0], b1_bad_cnt[3:0]}`（ER1 預設） |
| ch1 | `{5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}` |
| ch2 | `{C2, spdif_min, spdif_max, spdif_anomaly_cnt}`：spdif_out both-edge interval |
| ch3 | `{C3, b1_min, b1_max, b1_anomaly_cnt}`：BCLK rising interval |
| ch4 | `{C4, spdif_last_bad, b1_last_bad, spdif_bad_cnt, b1_bad_cnt}` |
| ch5 | `{C5, 4'h0, peq_clip[3:0], 1'b0, spdif_pre[2:0], 4'h0}`：PEQ 飽和事件 + 解碼 preamble（Z=0/X=1/Y=2，可用左-only 音源驗 L/R） |
| ch6 | `{D2, spdif_sample[23:8], spdif_lock, ever_det, valid_cnt[3:0], 2'b00}`：**從 SPDIF_OUT pad（site D20）實際解調出的音訊** + 解碼器健康狀態（`ever_det` 為 POR 後「至少解出一個 subframe」的 sticky 旗標；`valid_cnt` 為自由跑的解碼計數） |
| ch7 | `{E5, tx_exp_sync, 8'h00}`：`spdif_tx` 實際打包的 payload（CDC 後的 `dbg_packed_sample`）。ch6 與 ch7 的 sample 應一致（`spdif_mismatch=0` 保證）；兩者皆 0 = pad 上是合法但靜音的串流 |
| ch8 | `{F1, fifo_level_min[11:0], fifo_level_max[11:0]}` |
| ch9 | `{F2, 4'h0, fifo_level[11:0], 8'h00}`：目前佔用量 |
| ch10 | `{F3, wr_gap_sat[7:0], wr_gap_max[15:0]}`：寫端 word gap（音源斷流偵測） |
| ch11 | `{F4, peq_clip_cnt[23:0]}`：自由跑的 PEQ clip 事件計數（不受 4-bit 飽和限制） |
| ch12 | `{F7, Fs detected, bank, LRCK period[19:0]}`：fs_detect 的取樣率分類（44.1/48 kHz、PEQ bank） |
| ch13 | normal build：`{F8, loader 狀態}`（runtime 係數載入的 commit 計數 + shift register 窗口）；**MEASURE build**：`{F8, freq_idx, peak[23:8]}` 掃頻峰值（`host/peq_response.py`） |
| ch14 | ILA_STATUS `{A6, frozen, triggered, 6'd0, capture_len[15:0]}`；讀取的 Capture-DR 邊緣 rewind ILA 讀指標 |
| ch15 | ILA_DATA：一次 ER1 長 scan 拉 `capture_len*32` bit（每 subframe 一筆 `{flags, sf_data_tx}`，trigger=underrun，pre 384 + post 128）；host 用 `host/ila_read.py`（fast 長 scan 或 `--slow` 逐字） |
| ch16 | ILA_STATUS2 `{A7, trig_offset[15:0], 8'd0}`：trigger 在視窗中的位置 |

Headroom 三個訊號互補：`in_clip`（ch1，輸入過載）、`peq_clip`（ch5，
PEQ 內部飽和）、`out_clip`（ch1，gain 後 full-scale；gain<1 時抓不到
PEQ 內部飽和，故需要 ch5）。

**讀速實測（2026-12-07）**：單 channel 連讀 ~80 reads/s、12-ch 全掃
~73 reads/s（ER2 select 約 8% 需 retry，jtag_common 已兜住）。瓶頸是
**USB round-trip（~12.5 ms/次）而非 JTAG 時脈**：6 MHz 與 12 MHz 的
reads/s 完全相同，故維持 6 MHz。**硬體自動輪掃已實作**（2026-12-07）：
ER2 寫 0x7F 進入 auto-rotate 模式（channel 從 0 重啟、每次 ER1 讀取的
Update-DR 後 +1、wrap 回 0；任何其他 ER2 寫入回到手動模式、TAP reset
自動關閉）。host 端免 ER2 select、純 ER1 每 packet 3 讀（`read32_burst`），
每個字仍帶唯一 tag 自識別。實測（同板同 session A/B，
`host/jtagg_bench.py --mode ab --seconds 60`）：333 → 993 sweeps/s
（2.98×，12 round trips/sweep → 4），正確性閘門（ch11 clip_cnt 單調、
ch8 min≤max、tag/簽名 miss 率）與 legacy 完全相同。RTL 行為由
`tb_ecp5_jtagg_debug` + `tb_ecp5_jtagg_ila`（行為級 TAP + JTAGG pin model，`make sim_jtag`）覆蓋：
手動選台、enable/wrap、TAP reset 回手動、`er2_in[7]` self-clear、ILA capture→burst 讀出。

`spdif_mismatch` 是「pad 解出的 audio ≠ `spdif_tx` 實際打包的 audio」的
8-bit saturating 計數；`spdif_unlock` 是 decoder lock 後再掉 lock 的次數。
ER2 讀值可用 `e.select_channel(n)` 驗證 readback 後再 `e.read_er1()`。

**線上驗證「S/PDIF 有沒有真的帶音訊」**（2026-12-07 加入的工作流程）：
讀 ch6（pad 解調 sample + lock/ever_det/valid_cnt）與 ch7（encoder 打包值）。
判讀：`lock=1, ever_det=1, valid_cnt` 持續跳動 + sample 非零 = 端到端有音訊；
`valid_cnt` 跳動但 sample 恆 0 = **合法但靜音的串流**（音源沒送資料或上游歸零，
不是解碼器問題——`ever_det=1` 表示解碼器一直在解）。注意 `spdif_mismatch` 只在
lock 之後計數，「mismatch=0」單獨不構成音訊存在的證據。ch6 的 `D2` tag 同時
取代了舊 ch6/ch7 簽名碼的 channel 對齊檢查功能。

長時間監控邏輯集中在 `host/jtag_watch.py`：

```sh
python3 host/jtag_watch.py --mode payload  --seconds 60 --log /tmp/payload.log
python3 host/jtag_watch.py --mode anomaly  --seconds 60 --log /tmp/anomaly.log
```

`payload` 模式讀 ch0/ch1/ch4 並給 `CLEAN/ANOMALY` 總結；`anomaly` 模式直接讀
ER1 預設 ch0（不碰不穩定的 ER2 mux），記錄相對 baseline 的變化與 heartbeat。
兩者共用 ch0 decoder、JTAG 連線與時間格式；`payload` 的 `select()` 會驗證
ER2 readback 並在 TAP/USB reset 重連後回傳新的 JTAG 物件。

## Replay TB + VCD（I2S debug 建議入口）

`tb/replay_tb.v` 把 I2S frame 從文字檔回放進實際的
`i2s_rx → FIFO → PEQ → spdif_tx` 板級路徑，並將刺激與完整 DUT hierarchy
dump 到 `out/replay.vcd`（可用 `+vcd=` 覆寫）。獨立 BMC checker 驗證
preamble、BMC transitions、parity、V/U 與聲道順序。因板級路徑會做 PEQ
與音量縮放，replay 不再拿輸出 payload 和原始 I2S 樣本做 bit-exact 比較。

向量格式：每行一個 audio frame，兩個 24-bit hex（左 / 右），不加 `0x`、不加註解。
板級 replay 固定以 16-bit I2S 接收，故每個值只使用低 16 位：

```
00001234 00005678
00002345 00006789
```

```sh
make -B replay    # 沒給向量時用內建 pattern，16-bit / I2S_DELAY=1
make -B replay REPLAY_ARGS='+vectors=/path/audio.hex +frames=200 +trigger=frame +trigger_frame=42 +post=4'
make -B replay REPLAY_ARGS='+vectors=/path/audio.hex +trigger=error +post=4'
```

常用 plusargs：

| plusarg | 意義 |
| --- | --- |
| `+vectors=<file>` | 向量檔；沒給則用內建 pattern |
| `+frames=N` | 輸入 frame 數（20 至 8192；default 200） |
| `+trigger=error\|frame\|none` | BMC 錯誤／輸出 frame／不觸發（default `error`） |
| `+trigger_frame=N` | `trigger=frame` 的 frame index |
| `+post=N` | 觸發後再跑幾個 frame（default 4） |

輸出：

- `out/replay.vcd`：stimulus + 完整 DUT hierarchy，可用 GTKWave 直接看。
- `replay_trigger.txt`：`trigger=<source> time=<ps> frame=<n>`；`time` 單位是
  1 ps（與 VCD timescale 相同），可直接拿去定位波形。

## 驗證紀錄（2026-12-19）

- **P3-2B 24-bit through-PEQ**：24-bit capture → 24-bit PEQ（EF）→ 24→16
  截斷 + TPDF dither → 16-bit S/PDIF。TB bit-exact 鎖住。
- **P5.1 多頻段 PEQ**：`peq_engine` 每聲道 2 級聯 TDF2，單一共用乘法器
  分時復用（DSP 18→12，core_clk fmax 24→38 MHz）；impulse response 與舊
  單 biquad bit-exact（bypass band 透明）。
- **P5.2 runtime 係數載入**：ER2 0x6C–0x6F 協定 + `peq_load.py`。板上除錯
  發現並修正兩個 bug（JUPDATE level 雙位移、framing pad 錯端），回歸測試
  鎖住（level-width TB、`--selfcheck` 手工 golden）。板上驗收：zero-B 載入
  → 輸出 = dither 噪音底（±1 LSB16）、clip 歸零；預設載回 → 音樂恢復。
- **P1 TPDF dither**：24→16 截斷點 ±1 LSB16 三角分佈；板上 zero-B 載入後
  ch6 = 0/±1 直接可見。
- **PEQ response model / cascade**：`peq_response.py` 曾把 signed 16-bit DDS
  LUT 當 unsigned 讀，input peak 翻倍而產生固定 -6 dB 偏移（形狀仍正確）。
  改為 sign extension 後，bypass / J-pop / stage2（jpop×peaking）/
  stage3（peaking×peaking）的板測 `max |delta|` 分別為
  `0.00 / 0.01 / 0.02 / 0.03 dB`。`--selfcheck` 已把
  signed LUT peak（`2097088` = `32767 << 6`）與 977.4 Hz cascade 黃金值
  （jpop `-2.48 dB`、jpop×peaking `+2.59 dB`、peaking×peaking `+10.13 dB`）
  加入 `make test`，防止同一 bug 復發。
- **ER2 / JTAGG 穩定性（commit `07bc0cb`）**：Lattice JTAGG 的
  `JTDI/JUPDATE/JCE1/JCE2` 是 JTCK posedge 推出的暫存器輸出；fabric FF 若在
  同一 posedge 取樣，就是只靠 clock skew 的 hold 路徑，而 nextpnr STA 不分析
  JTAGG 輸出 clock，結果隨 P&R placement 變。MEASURE=1 build 曾讓 ER2 select
  完全不 commit（`write_er2` readback `0x00`、所有通道讀回 ch0 / `A5000001`），
  正常 build 卻正常。修法：`rtl/ecp5_jtagg_debug.v` 在 JTCK negedge bank
  JTAGG 輸出（給半個 TCK 裕量），loader state 移到 `core_clk`、jtck 域只留
  2-FF toggle shim（`c3d437e`），並以 `0x6B` unlock 防止 config bitstream
  誤觸 loader（`deb6c13`）；JUPDATE level / stretched Update-DR 由 TB 鎖住。
  證據：`make -B test` exit 0、lint 0、`ALL SIMS PASS`（ER1 讀不翻 toggle、
  ER2 寫恰翻一次、stretched Update 仍恰翻一次）；MEASURE=1 flash 後
  `write_er2 ok: True`、`read32(ch3)=0xC3580001`（非 ch0）、ch12
  `Fs=44169.6 Hz bank=0`、ch13 sweep 可解碼，stage2/3 的 69-chunk load 也成功。
  回滾：`git revert 07bc0cb`（會回到 placement-sensitive 版本，不建議）。
- **Loader count-framing bug（decode 順序）**：command-first decode 會把
  載入中的資料 chunk `0x6B/0x6C` 吃成 unlock/abort——compiled-defaults
  image 恰好含一個 `0x6C` chunk，因此 bare `peq_load.py --clear-state`
  從未真正 commit（靜默 no-op；恰好在 POR 後執行才沒被發現）。修正後
  `in_load` 優先：僅 `0x6E` restart，其餘皆為 data；`0x6C` 的 abort 語意
  移除（host 從不送、load 外語意與 re-lock 相同），host 對含 `0x6E`
  chunk 的影像預先拒絕。TB 回歸：0x6B/0x6C 當 data、0x6E restart、
  tight-pair 完整影像 bit-exact。板上驗收：jpop 載入 → bare
  `--clear-state`（defaults image）→ `armed=1`，defaults image 真正
  commit，且冪等。
- **RTL review 精簡（行為不變）**：`er2_wdata` 在 commit edge latch
  （`wr_data` CDC 與 TCK rate 無關的 hardening；2 MHz TCK 下原本就安全）；
  `peq_stereo` 編譯係數影像收斂為單一 `COEF_COMPILED`；loader
  commit/commit+clear 分支合併；`i2s_spdif_fifo` port 宣告格式修正。
  `make -B test`/`build` 全綠，板上 jpop + bare `--clear-state` 序列通過。

## 驗證紀錄（2026-12-20）

- **ER2 板級自檢收斂成 `host/jtag_er2_check.py`**：全 15 通道 select+readback
  掃描（magic：ch0=0xA5、ch13=0xF8、ch14=0xA6）、out-of-range select
  （readback 回值、ER1 clamp 到 ch0）、N 筆 verified 寫入 stress、
  `--loader` 走一趟 defaults image commit（含 0x6C chunk，同時回歸
  count-framing 修正）。`make verify-peq` 尾端自動跑。
- **TCK rate 實驗**（`DIRTYJTAG_KHZ`）：6 / 24 / 48 MHz（8×）下各 100 筆
  verified 寫入 + loader round-trip 全數 PASS——`er2_wdata` latch 達成
  rate-independence 的目的實測確認。
- **ILA trigger source 板級驗證**：`ila_ctl.py` 選 full/peq/underrun，
  STATUS2 `ctl_src` 回讀 3/1/0 全對（0x70–0x77 decode 板上確認）。

## 驗證紀錄（2026-12-07）

本輪在板上抓到兩個让 S/PDIF 输出「合法但静音」的 RTL bug，均已修复并回归：

```
根因 1: fifo_read_ctrl.v 的 `assign ready = ...` 被前一轮注释整理吞进
        `//` 行内，ready 完全无驱动。仿真中 ready=z；综合器将其解为常数，
        板上 TX 以 sample_valid 恒真自走、payload 恒 0。
根因 2: i2s_spdif_fifo.v 接线错误——spdif_tx.sample_pop（output strobe）
        被接到 sample_pop_r 而非 sample_pop，FIFO 的 rd_en(sample_pop)
        成了无驱动孤儿线：读端从未 pop，rd_data 恒 0。
次要:   fifo_async.v rd_level 为 output wire 却用过程赋值（iverilog 拒编）；
        fifo_bypass/peq_bypass 输入依赖非标准的 port 默认值，未连接时为 z
        并毒化 ready——top 与 TB 已全部显式绑定 1'b0。
```

诊断路径（板级 JTAG 仪表化，见 ch5/ch6/ch7）：`spdif_pre` 恒 0（X/Y preamble
从未出现）→ 仪表化解码器内部状态后 `lock=1, ever_det=1, valid_cnt` 高速
跳动但 `sample=0` 且 `tx_packed=0` → 问题定位在「读端从未 pop」而非解码器。

```
make -B sim      -> 9/9 PASS（i2s_rx / board / passthrough / cdc /
                    crosscheck x4 / activity）；sim_board 修复前 FAIL，
                    修复后 PASS（channel routing / BMC / parity / VU）
make -B lint     -> 0 warnings
make -B build    -> IOLOGIC spdif_out_ioff connected (X72/Y14/PIOC)；core_clk
                    49.21 MHz (PASS @12 MHz)；MCLK_P/BCLK_P clock nets
                    promoted to global
make flash       -> verify + Refresh 完成
JTAG ch6/ch7     -> sample 019A/1D15/0C93/D847...（非零、正负交替）；
                    tx_packed 非零；lock=1 ever_det=1；fifo_level=1023
                    （中点锁定，修复前钉死 2048 全满）；wr_drop=0 rd_und=0
make reset       -> 改走 flash+verify+Refresh 路径；粘性 b1_bad_cnt 1->0
                    证实 fabric 完整重配置（旧 sram 路径不可靠，见上）
bit SHA-256      -> accfaded5d1e0f83483a16c25e48044fae87ede387165fd67996bb5ab8caa95f
```

新测试 `tb/tb_audio_passthrough.v`（`make sim_passthrough`，已并入
`make sim`）针对本 bug class 做双向验证：对修复后 RTL PASS；把两个根因
分别重灌回去，测试分别以 `x/z on critical nets: 528382 cycles` 与
`FIFO read pointer frozen: rd_ptr 0 -> 0 / level=2048 pegged / payload
1/8185` 精准抓出。

**后续修正（level watermark）**：`level_min/max` 追踪恢复 prefill gate
（H2 曾移除）： ungated tracking 会把 boot ramp 记进水位（板上一度解读为
min=4，实为观察脚本 ch8 位移错误——真值为 min=0）；gated 后板上面
`ch8 min=1023 / max=1024 / now=1023`，即真实稳态水位。`sim_path` 与
`sim_debug` 并入 `make sim`（两者都抓过套件外回归）。

**流程教训**：`make -B sim 2>&1 | grep RESULT` 会吃掉 make 的非零 exit
code——sim_board 在 elaboration 失败后其余目标静默未跑，「全部通过」是
假象。验证仿真一律看 `echo $?` 或直接看 make 的报错行。

## 驗證紀錄（2026-12-04）

```
make -B sim   -> PASS: i2s_rx, board-path (400 subframes; L/R isolated;
                 BMC/parity/V/U), CDC, encoder crosscheck x4
make -B replay -> PASS: board-path replay, 370 decoded subframes
make -B replay REPLAY_ARGS='+trigger=frame +trigger_frame=4 +post=2'
              -> PASS: trigger frame 4, 14 decoded subframes
make -B lint  -> 0 warnings
make -B build -> IOLOGIC spdif_out_ioff connected; core_clk promoted to global;
                 core_clk fmax 32.11 MHz (PASS @12 MHz, actual 5.6 MHz);
                 critical path is FIFO BRAM output -> PEQ state update
                 (31.14 ns total: 19.67 ns logic + 11.47 ns routing)
make sram     -> SRAM load completed
make flash    -> write verification and FPGA refresh completed
JTAG before/after flash -> IDCODE 0x41111043; 3-second payload check CLEAN,
                          all reported error counters 0
bit SHA-256   -> 7e321006d47d9b4fe3406a578ab0265befe108a771a75208f7010cc0b1983616
```

以上 JTAG 計數器為 0 不代表已量測外部訊號波形；此次未做示波器驗證。
以下為仍適用的 PEQ 量化與硬體量測記錄：

PEQ 量化（`tb_peq_biquad` + Python 模型）：truncation 的零輸入 tail 為
-2 LSB（-84 dBFS）；round-to-nearest 曾造成 -23 LSB（-63 dBFS），已回退。
以振幅 8192、含 224/256 音量的板級量測與 44.1 kHz 整數模型一致：
100 Hz 7207、500 Hz 7454、1 kHz 10153、2 kHz 7445、5 kHz 7219。

## Runtime EQ 調校

係數可經 JTAG runtime 載入（`peq_coef_load` + `host/peq_load.py`），不必重
build。所有指令需 MEASURE 無關、音樂播放中即可：

```sh
# 查看將 commit 的係數影像
PYTHONPATH=host python3 host/peq_load.py --show
# 覆寫單一係數（BANK,BAND,SEL=VALUE）並清濾波器狀態
PYTHONPATH=host python3 host/peq_load.py --set 0,0,B0=0x008000 --clear-state
# 存/載 preset（可讀 JSON；partial preset 回落編譯預設）
PYTHONPATH=host python3 host/peq_load.py --save my-eq.json
PYTHONPATH=host python3 host/peq_load.py --load my-eq.json --clear-state
# 回復編譯預設
PYTHONPATH=host python3 host/peq_load.py --clear-state
# 自我檢查（打包/框架黃金檢查，非循環）
PYTHONPATH=host python3 host/peq_load.py --selfcheck
# peq_response host model 自我檢查（signed LUT + cascade 黃金值）
PYTHONPATH=host python3 host/peq_response.py --selfcheck
```

`make test` 會同時跑 RTL/Lint 仿真與上述兩個 host selfcheck，不需 JTAG。

注意事項：

- commit 後 filter state 會清一次（會有一個樣本的靜音 + 濾波器重新收斂
  暫態）；`0x6F` commit 可保留狀態（微調用），`0x6D` 清狀態（大幅改動用）。
- 係數斷電即失（POR = 編譯常數）；要保存用 `--save`。
- `--load`/`--save` 的 JSON 同時是 `peq_response.py --coeffs` 的輸入格式
  （量測時對照用）。
- 逐 chunk 寫入不做 readback retry（count-based framing 下 retry 會二次
  位移）；host 端改為「整串重試 + ER2 readback 逐 byte 驗證」。

## PEQ cascade 板測驗收

`make verify-peq` 一條指令完成：flash `MEASURE=1` → 依序載入
`host/presets/` 的 4 個 preset（identity bypass / J-pop / 兩 band 乘積）
掃頻比對 cascade model → flash 回 `MEASURE=0` 正常音訊 → clear-state。
通過條件：每個 preset 的 `max |delta| <= 0.10 dB`（`--max-delta` 可調）。

```sh
make verify-peq                    # 全套（含 MEASURE=1 → MEASURE=0 兩次 flash
                                   #   + 尾端 ER2 板級自檢 jtag_er2_check.py --loader）
# 只跑量測（板子已在 MEASURE=1 build 時）：
PYTHONPATH=host python3 host/peq_verify.py
PYTHONPATH=host python3 host/peq_verify.py --verbose   # 顯示 64 點明細
PYTHONPATH=host python3 host/peq_verify.py --presets host/presets/jpop.json
```

2026-12-19 板測結果（`--sweeps 3`，bank=0）：
bypass `0.00`、jpop `0.01`、stage2 `0.02`、stage3 `0.03` dB，全部 PASS。

## 已知限制

- **ER2 寫入與 ER1 burst 並行未驗證**：讀 ILA window（長 ER1 scan）期間
  不應寫 ER2（host 讀取流程本來就不會）；屬 host 紀律設限，非已驗證行為。
- **ER2 錯誤注入路徑只有被動經歷**：`write_er2` 重試與 `peq_load` 整串
  重試在板上曾被歷史 USB hiccup 觸發過，但沒有可重現的注入測試
  （需要 probe 韌體配合）。
- PEQ 支援 44.1/48 kHz 兩組係數 bank（fs_detect 自動選擇，ch12 可觀察；
  P3-1 已完成）。其他取樣率（88.2/96k）需 clock divider 與新 bank。
- PEQ 內部全程 24-bit（P3-2B 完成：24-bit capture → 24-bit PEQ → 24→16
  截斷 + TPDF dither → 16-bit S/PDIF）。board 維持 `AUDIO_WIDTH=16` 輸入，
  24-bit 需真 24-bit 來源。
- runtime 係數載入的係數斷電即失（POR = 編譯預設）；preset 存/載見
  [Runtime EQ 調校](#runtime-eq-調校)。
- PEQ band 2+ 目前為 transparent bypass（b0=1.0）；填入真係數即啟用
  （runtime 或改 RTL 常數）。
- `CHANNEL_FROM_SAMPLE=1` 下，`spdif_tx` 的自由 `channel` 計數器只供舊版
  encoder crosscheck 的 `CHANNEL_FROM_SAMPLE=0` 參考模式使用。
- 新 pinmap（K18/T18/R17/M17）已完成 FPGA 建置、SRAM/flash 載入及 JTAG
  回應確認；2026-12-07 已用 JTAG ch6 線上確認 SPDIF_OUT 端點輸出真實音訊
  （sample 非零、lock 穩定）；仍需用示波器確認實際腳位的訊號、電位與邊緣。
- dirtyJtag 的裸 SRAM 載入（`make sram`）不可靠：偶發 CRC/EXEC 錯誤，且
  可能回報成功但裝置停在空白組態（ER1 全讀 0）。重置/載入一律走
  `make reset` / `make flash`（flash + verify + Refresh 路徑）。
- 板上組態為 **PEQ 啟用 + FIFO prefill 1024 正常啟動**（top 未接
  `FIFO_BYPASS`/`PEQ_BYPASS` 參數、debug bypass 輸入綁 0）；要 A/B bypass
  需把參數接出重燒。
- 單元 testbench（`tb_spdif_tx` / `tb_fifo_async`）尚未整合進 Makefile，
  需手動 `iverilog` 編譯；其餘皆有 make target。
- 2048-word FIFO midpoint trial 尚未進行長時間實機漂移/音訊量測；ch8/ch9
  現提供 12-bit level telemetry。
- CI 只跑 sim + lint（non-fail），不含 synth/P&R，不驗 LPF pin 合法性。

## 附註

- 檔案更名歷史：`top_i2s_test.v` → `top_i2s_spdif.v`、
  `pins_i2s_test.lpf` → `pins_i5.lpf`。舊的 `test-*` Makefile targets
  保留為別名（`test-synth` / `test-pnr` / `test-bit` / `test-flash` / `test-sram`）。
- 還原方式：`i2s_spdif/` 是獨立目錄，未修改 `looptest/` 或 `breathled/`。
  板上的 flash 可隨時用 `make flash` 重建；回退到任一 commit：
  `git checkout <sha> -- i2s_spdif/rtl i2s_spdif/pins_i5.lpf && make -B build && make flash`。
- Debug 碼清單（保留未刪，見 commit `928241a`）：`spdif_debug` /
  `ecp5_jtagg_debug` / `spdif_rx_probe` / `jitter_mon` / `i2s_input_mon` /
  `cdc_snapshot`、所有 `dbg_*` port、clip/underrun/level telemetry、
  `spdif_pre`、encoder crosscheck 使用的自由 `channel` 計數器。

## License

This project is distributed under the MIT License. See [LICENSE](LICENSE).
