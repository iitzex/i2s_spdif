# I2S → PEQ → S/PDIF（Colorlight i5）

標準 I2S（MSB delayed 1 bit、64fs）→ async FIFO → 立體聲參數等化器 →
IEC 60958 consumer / S/PDIF biphase-mark 單線輸出。包含可參數化 IP、
self-checking testbench、verilator lint（0 warning），以及 Colorlight i5
（LFE5U-25F-6BG381C）的板級設計。

- [架構總覽](#架構總覽)
- [目錄結構](#目錄結構)
- [檔案](#檔案)
- [IP 介面與時序假設](#ip-介面與時序假設)
- [板級設計](#板級設計)
- [建置與燒錄](#建置與燒錄)
- [JTAG debug](#jtag-debug)
- [Replay TB + VCD](#replay-tb--vcdi2s-debug-建議入口)
- [驗證證據](#驗證證據實際執行)
- [已知限制](#已知限制)
- [附註](#附註)

## 架構總覽

```
外部音源（Colorlight i5 引腳）
  MCLK 22.4 MHz ──┬─ passthrough → n18
  BCLK 2.9 MHz ──┼─ passthrough → k20
  LRCK 44.1 kHz ─┼─ passthrough → g20
  DOUT              ─┴─ passthrough → l20
       │（同一組外部 I2S 也餵音訊路徑）
       ▼
i2s_rx（bclk 域，輸出 {wr_channel, sample}）
  → fifo_async（BRAM 1024×17 = 16-bit sample + 1-bit channel，bclk → core_clk；
    讀端輸出 rd_level 佔用量）
  → fifo_read_ctrl（core_clk 域：level-based prefill gate + underrun 計數
    + level min/max telemetry）
  → peq_stereo（core_clk 域：以真實 channel bit 選 L/R 各一組 Q8.15 TDF2
    biquad，各以 44.1 kHz 更新；sample_pop 是 88.2 kHz 的交錯 strobe）
  → spdif_tx（core_clk 域：BMC 編碼 + 音量；preamble/C-bit 跟隨樣本自己的
    channel bit，CHANNEL_FROM_SAMPLE=1）→ d20_ioff（IOLOGIC）→ d20

觀測（與音訊路徑隔離）：
spdif_debug（snapshot-CDC 到 mclk）→ jtag_debug（JTAGG hard primitive，
10 channels）→ host/ 腳本
```

三個時脈域，各自有獨立的 POR 計數器：

| 時脈 | 來源 | 頻率 | 用途 |
| --- | --- | --- | --- |
| `MCLK` | 外部 MCLK | 22.4 MHz | passthrough、全部觀測邏輯 |
| `bclk` | 外部 BCLK | 2.9 MHz（64·Fs） | `i2s_rx` 採樣、FIFO 寫入端 |
| `core_clk` | MCLK ÷ `CORE_CLK_DIV`（=4） | 5.6 MHz（128·Fs） | FIFO 讀取端、`spdif_tx`、d20 輸出 retime |

關鍵設計約定：

- **不是 sample rate conversion**：FIFO 讀寫率必須長期相等才不漂移，
  靠 `wr_drop` / `rd_und` 飽和計數器（JTAG ch1）與 `level_min/max`
  （ch8）監測。
- **Channel-aware**：channel bit 由 `i2s_rx` 產生、隨樣本走完整條
  pipeline（FIFO 17-bit → `peq_stereo.sample_ch` → `spdif_tx.sample_ch`），
  不靠 strobe 奇偶推導；掉樣本不會交換 L/R。
- **Level-based prefill**：`rd_level ≥ PREFILL_WORDS(32)` 才放行、
  `< UNDERFILL_WORDS(8)` 重新等待；取代舊的 22050-cycle 時間窗
  （3.9 ms → 約 0.36 ms），source 晚啟動 / pause-resume 會重新 prefill。
- FIFO 空時 `spdif_tx` **重複上一個樣本**而非停線——停線會丟 S/PDIF
  framing、聽起來是 click；重複樣本不會。這個事件以 `underrun` 輸出
  計數進 `rd_und`（JTAG ch1）；`rd_und` 現在是真 underrun 計數
  （舊的 `sample_pop && empty` 條件在數學上不可能成立，已隨 dead-port
  移除）。
- **PEQ 量化**：Q15 TDF2、truncation。round-to-nearest 曾實作並回退：
  本組係數下它讓零輸入 limit cycle 停在 -23 LSB（-63 dBFS），
  truncation 是 -2 LSB（-84 dBFS）；`tb_peq_biquad` 量測並鎖住此行為。
- **Observation 跨域用 `cdc_snapshot`**（source 端 snapshot + toggle
  handshake），不是逐 bit 2FF：多 bit 匯流排不會撕裂。monotonic 計數器
  仍建議 JTAG 讀兩次比對。
- `d20` 在 PIO 端 IOLOGIC retime（`syn_useioff` 只是 hint，以 build log
  的 `IOLOGIC component d20_ioff...` 為準）。**IOFF 的 Q 不可回饋
  fabric**，否則 nextpnr packing 失敗，故觀測訊號取自 IOFF 之前的 net。
- `core_clk` 由 fabric 除頻產生，刻意不用 PLL：PLL 會改變相位，
  可能讓 I2S 取樣錯位。
- **Verilator lint = 0 warning**（`make lint`，`-Wall -DSIM`）。

## 目錄結構

| 目錄 | 內容 |
| --- | --- |
| `rtl/` | 板級 + IP core 的所有 Verilog RTL |
| `tb/` | testbench、test-only decoder/checker、golden encoder |
| `host/` | JTAG 觀測 python 工具 |
| `out/` | 所有產生檔（TB 執行檔、VCD、json/config/bit）；`make clean` 會整個刪除 |
| （根目錄） | `Makefile`、`README.md`、`pins_i5.lpf` |
| （repo 根） | `.github/workflows/i2s-spdif-sim.yml`：CI 跑 `make lint`（non-fail）+ `make -B sim` |

## 檔案

### rtl/（音訊路徑）

| 檔案 | 用途 |
| --- | --- |
| `spdif_tx.v` | 唯一的 BMC encoder；板級與 IP wrapper 共用，`AUDIO_WIDTH = 16 / 24`。板級 `CHANNEL_FROM_SAMPLE=1`：preamble/C-bit 跟隨 `sample_ch`（送出的樣本自己的 channel），IP wrapper 用預設 `0`（自由計數器，行為不變）。輸出 `underrun`（subframe 開始但無新樣本）。16-bit gain 在 `start_tx` 鎖存 sample 以切開 BRAM→gain 組合路徑 |
| `i2s_to_spdif.v` | I2S 取樣 front-end，薄殼包 `spdif_tx`；port / latency / bitstream 不變 |
| `i2s_rx.v` | BCLK 取樣；輸出 `wr_data` + `wr_channel`（0=left, 1=right） |
| `fifo_async.v` | async BRAM FIFO；板級 **WIDTH=17（16-bit sample + channel bit）**、1024 深；讀端輸出 `rd_level` 佔用量（Gray→binary 同步寫指標） |
| `i2s_spdif_fifo.v` | 板級音訊路徑接線：`i2s_rx` → `fifo_async` → `peq_stereo` → `spdif_tx`，加上跨域統計、prefill、telemetry；不含演算法 |
| `i2s_input_mon.v` | BCLK 域輸入統計（peak / clip / drop / jump），飽和計數，只給 JTAG；取樣自進 FIFO 的 top-16（`fifo_wr16`） |
| `fifo_read_ctrl.v` | core 域 **level-based prefill gate**（`PREFILL_WORDS`/`UNDERFILL_WORDS`）+ 真 underrun 計數（`tx_underrun`）+ `level_min/level_max` telemetry |
| `peq_biquad.v` | 單聲道 biquad：TDF2、Q8.15 係數、truncation、飽和；輸出 `clip_sat`（飽和事件計數）。預設 +3 dB @ 1 kHz / Q=2 / Fs≈44.1 kHz |
| `peq_stereo.v` | 板級 PEQ 外殼：以**真實 channel bit** 選 L/R 各一組獨立 `peq_biquad` 狀態；輸出 `sample_ch_out`（跟樣本同 pipeline）與 `dbg_peq_clip`（左右飽和取 max）。共用一組狀態會讓實際 Fs 變 88.2 kHz（+3 dB 跑到 2 kHz）並造成左右串音 |
| `top_i2s_spdif.v` | 板級頂層：pass-through、clock、audio path、debug/JTAG 接線。**無外部 reset pin**（各域 POR 自動放行） |

### rtl/（觀測，不影響音訊）

| 檔案 | 用途 |
| --- | --- |
| `spdif_debug.v` | 所有 observation 集中於此：d20 解碼比對、interval monitor、channel packing（**10 channels**）；跨域欄位經 `cdc_snapshot`（source 端 snapshot + toggle） |
| `cdc_snapshot.v` | 原子 multi-bit CDC：source 端 `if(din!=snap) snap<=din; toggle<=~toggle`，dst 端 2FF toggle 後取 snapshot；取代逐 bit 2FF |
| `spdif_rx_probe.v` | 獨立 BMC 接收解碼器（d20，debug/reference 用）；`d20_pre`（Z/X/Y）已解出但未上 JTAG，保留供 probing |
| `jtag_debug.v` | ECP5 JTAGG ER1/ER2 debug port，`CHANNELS=10` |
| `jitter_mon.v` | d20 / b1 edge-interval 統計 |

（舊 `sync_2ff.v` 已刪除：最後四個實例被 `cdc_snapshot` 取代。）

### tb/

| 檔案 | 用途 |
| --- | --- |
| `bmc_check.v` | test-only 共用 BMC decoder/checker；`tb.v` / `replay_tb.v` 用 1x，crosscheck 用 4x oversampling，不復用 DUT 編碼邏輯 |
| `i2s_to_spdif_golden.v` | test-only 原始獨立 encoder，供交叉比對參考（不進板級 bitstream） |
| `tb.v` | self-checking testbench：接 `bmc_check`，檢查 preamble / audio / parity / V/U |
| `tb_spdif_crosscheck.v` | 原始 golden vs 共用 encoder：handoff 由 TB 自行產生（不參考 golden internals），逐 subframe 比對完整 28-bit payload、preamble、C bit、parity |
| `tb_i2s_spdif_fifo.v` | **board-path 整合 TB**（`make sim_board`）：獨立 BCLK 域灌 16-bit I2S，`spdif_rx_probe` 解碼輸出，驗 L/R 路由（左-only 不漏右）、Z/X/Y 嚴格交替、`rd_und` 接線 |
| `tb_cdc_snapshot.v` | `cdc_snapshot` 單元 TB（`make sim_cdc`）：多 bit 來回不撕裂 |
| `tb_p3_24bit_capture.v` | P3-2(A) 24-bit capture（`make sim_p3_2a`）：24-bit I2S → top-16 → PEQ → 輸出仍 16-bit + gain 224 |
| `tb_spdif_debug.v` | `spdif_debug` 的 self-check（channel layout + payload 比對） |
| `tb_jitter_mon.v` | `jitter_mon` 的仿真 testbench |
| `replay_tb.v` | 文字檔回放 I2S frame + VCD，見 [Replay TB](#replay-tb--vcdi2s-debug-建議入口) |
| `tb_spdif_tx.v` / `tb_i2s_rx.v` / `tb_fifo_async.v` | 單元 testbench（手動 iverilog 編譯，Makefile 未整合） |
| `tb_peq_biquad.v` | `peq_biquad` 單元自我檢查：impulse response（bit-exact，含量化 tail 契約）、穩定性、飽和；`make sim_peq` |
| `tb_peq_stereo.v` | `peq_stereo` 自我檢查：交錯 L/R 下 1 kHz +3 dB、2 kHz 近平坦、靜音聲道無串音；`make sim_peq` |
| `tb_i2s_input_mon.v` | `i2s_input_mon` 自我檢查：peak 只追正值、clip/jump 計數、drop 飽和；`make sim_path` |
| `tb_fifo_read_ctrl.v` | `fifo_read_ctrl` 自我檢查：level-prefill、underfill 重新等待、`rd_valid` gate、underrun 飽和、level min/max；`make sim_path` |

### host/ 與根目錄

| 檔案 | 用途 |
| --- | --- |
| `host/jtag_watch.py` | JTAGG 長時監控：`--mode payload / anomaly / interval` |
| `host/jtag_jitter_read.py` 等舊名 | 薄殼 wrapper（--mode interval → jtag_watch 實作） |
| `host/jtag_common.py` | ER1/ER2 讀取共用邏輯 |
| `Makefile` | `make lint`、仿真、IP synth、板級 build / flash / sram |
| `pins_i5.lpf` | i5 腳位約束（見下） |

## IP 介面與時序假設

| 訊號 | 定義 |
| --- | --- |
| `clk` | 128 × Fs，模組主時脈 |
| `bclk` | 64 × Fs = `clk/2`，與 `clk` 同步，在 `clk` 上升沿翻轉 |
| `lrck` | 0 = 左聲道，1 = 右聲道；在 `bclk` 下降沿變化 |
| `i2s_data` | `bclk` 下降沿變化、上升沿取樣；`I2S_DELAY=0` 時 LRCK 後第一個 bit 即 MSB，`I2S_DELAY=1` 時 MSB 延後一個 BCLK |
| `reset_n` | 同步、低態重置 |
| `sample_ch` / `underrun` | `spdif_tx` 新增：樣本 channel（`CHANNEL_FROM_SAMPLE=1` 時用）、underrun 事件 pulse |
| `spdif_out` | BMC 編碼後的 S/PDIF 輸出 |

輸出延遲：取樣在 current channel slot 完成，於下一個 LRCK edge 送出，
latency = 半個 audio frame（一個 channel slot）。

### 單一 BMC encoder

`spdif_tx.v` 是唯一編碼器：板級用 `VOLUME_GAIN_Q8=224`（`224/256=0.875`）、
`C_FRAME_MODE=0`、`CHANNEL_FROM_SAMPLE=1`；IP wrapper 用 `256` /
`C_FRAME_MODE=1` / `CHANNEL_FROM_SAMPLE=0` 重現原始 bitstream。
`C_FRAME_MODE=1` 只補 golden 在 right subframe 早一個 slot 算 C bit 的差異，
不影響音訊取樣。`make -B sim_crosscheck` 用原始 `i2s_to_spdif_golden.v` 與
共用 encoder 逐一比對 16/24-bit × delay 0/1（逐 bit 驗 preamble/BMC，
也覆蓋 `CHANNEL_FROM_SAMPLE` 路徑）。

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

IP 的時序/延遲假設已用仿真覆蓋（`I2S_DELAY=0/1` × 16/24-bit）；板上外接
I2S 是標準 I2S，故使用 `I2S_DELAY=1`。DAC 光纖輸入已實際出聲。

## 板級設計

外部 I2S 四條訊號同時直接導出，並餵給音訊路徑：

| 訊號 | 頂層 port | 輸入 pin | 直接輸出 | 實際頻率 |
| --- | --- | --- | --- | --- |
| MCLK | `MCLK` | **K18** | `n18` | 22.4 MHz = 512 × Fs |
| BCLK | `BCLK` | **R17** | `k20` | 2.9 MHz = 64 × Fs |
| LRCK | `LRCK` | **T18** | `g20` | 44.1 kHz = Fs |
| DOUT | `DOUT` | **M17** | `l20` | 16-bit MSB first |
| S/PDIF out | — | — | `d20` | BMC encoded，`DRIVE=4 SLEWRATE=SLOW`（見 `pins_i5.lpf`） |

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

> 曾有 `b1` / `d2` 對調的錯誤，導致 `lr_edge` 每週期成立、`d20` 變成
> 0x5555/0xAAAA 交替波形；現已修正。

## 建置與燒錄

```sh
cd i2s_spdif
make lint           # verilator --lint-only -Wall -DSIM（non-fail，目前 0 warning）
make sim            # IP 仿真 16/24-bit × I2S_DELAY=0/1 + sim_board + sim_cdc
make sim_board      # board-path 整合 TB（L/R、順序、rd_und）
make sim_cdc        # cdc_snapshot 單元 TB
make sim_crosscheck # 原始 golden encoder vs 共用 spdif_tx（逐 bit 比對）
make sim_debug      # spdif_debug 仿真（channel packing + payload 比對）
make sim_jitter     # jitter_mon 仿真
make sim_peq        # peq_biquad + peq_stereo 單元測試
make sim_path       # i2s_input_mon + fifo_read_ctrl 單元測試
make sim_p3_2a      # 24-bit capture 單元 TB
make replay         # 文字檔回放 + VCD（見下節）
make synth          # IP synthesizability check
make build          # 產生 out/top_i2s_spdif.bit
make flash          # 寫入 SPI flash 並讀回驗證
make sram           # 只載入 SRAM（重開機即消失）
make clean          # 清除產生檔（整個 out/）
```

改 RTL / LPF 後用 `make -B` 重跑，避免吃到舊 cache；每次 P&R 變更把 log
留檔，確認 clock promoting / IOLOGIC / critical path 三項再燒錄。
燒錄前順序：sim → synth → build → SRAM → JTAG → flash。

燒錄使用 `openFPGALoader -c dirtyJtag --freq=6000000`（`DIRTYJTAG_PATH`
指到 `../looptest`）；板載 flash 為 GigaDevice GD25Q16C（16 Mb）。

CI（`.github/workflows/i2s-spdif-sim.yml`）：裝 iverilog + verilator，
先 `make lint`（non-fail，只報 warning 數）再 `make -B sim`；不含
synth/P&R，不碰 `pins_i5.lpf`。

目前板上狀態（2026-12-03）：flash 為 `2793d6be5bf5481e…`（channel-aware +
level-prefill + peq_clip + cdc_snapshot + level telemetry + 新 pinmap；
P1-2 rounding 已回退），`make flash` verify 通過、post-flash JTAG
`payload` CLEAN。commit 對應 `91f920d → 537a4b3`（dsp-peq 分支）。

## JTAG debug

`rtl/jtag_debug.v` 使用 ECP5 硬體 JTAGG（ER1 / ER2），不需佔用一般 IO，
`CHANNELS=10`。所有 observation 集中在 `rtl/spdif_debug.v`；跨域欄位先經
`cdc_snapshot`（source 端 snapshot + toggle handshake）同步到 `mclk` 才打包，
多 bit channel 不會撕裂。**monotonic 計數器仍建議讀兩次比對**。
ER2 的 8-bit bit counter 修正後，`select_channel()` 可穩定選到 ch0–ch9；
ch0 仍是 TAP reset 後的 ER1 預設頻道。

| channel | 內容 |
| --- | --- |
| ch0 | `{A5, d20_mismatch[7:0], d20_unlock[7:0], d20_bad_cnt[3:0], b1_bad_cnt[3:0]}`（ER1 預設） |
| ch1 | `{5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}` |
| ch2 | `{C2, d20_min, d20_max, d20_anomaly_cnt}`：d20 both-edge interval |
| ch3 | `{C3, b1_min, b1_max, b1_anomaly_cnt}`：BCLK rising interval |
| ch4 | `{C4, d20_last_bad, b1_last_bad, d20_bad_cnt, b1_bad_cnt}` |
| ch5 | `{C5, 4'h0, peq_clip[3:0], 4'h0, 4'h0}`：PEQ 飽和事件（左右 max） |
| ch6/ch7 | `0x5A5A5A5A` / `0xA5A5A5A5` 簽名（用來驗證選到正確 channel） |
| ch8 | `{F1, 1'b0, fifo_level_min[10:0], 1'b0, fifo_level_max[10:0]}` |
| ch9 | `{F2, 5'h0, fifo_level[10:0], 8'h00}`：目前佔用量 |

Headroom 三個訊號互補：`in_clip`（ch1，輸入過載）、`peq_clip`（ch5，
PEQ 內部飽和）、`out_clip`（ch1，gain 後 full-scale；gain<1 時抓不到
PEQ 內部飽和，故需要 ch5）。

`d20_mismatch` 是「d20 解出的 audio ≠ `spdif_tx` 實際打包的 audio」的
8-bit saturating 計數；`d20_unlock` 是 decoder lock 後再掉 lock 的次數。
ER2 讀值可用 `e.select_channel(n)` 驗證 readback 後再 `e.read_er1()`。

長時間監控邏輯集中在 `host/jtag_watch.py`，舊腳本只剩薄殼 wrapper：

```sh
python3 host/jtag_watch.py --mode payload  --seconds 60 --log /tmp/payload.log
python3 host/jtag_watch.py --mode anomaly  --seconds 60 --log /tmp/anomaly.log
python3 host/jtag_payload_hunt.py --seconds 60   # 等價 --mode payload
python3 host/jtag_anomaly_hunt.py --seconds 60   # 等價 --mode anomaly
```

`payload` 模式讀 ch0/ch1/ch4 並給 `CLEAN/ANOMALY` 總結；`anomaly` 模式直接讀
ER1 預設 ch0（不碰不穩定的 ER2 mux），記錄相對 baseline 的變化與 heartbeat。
兩者共用 ch0 decoder、JTAG 連線與時間格式；`payload` 的 `select()` 會驗證
ER2 readback 並在 TAP/USB reset 重連後回傳新的 JTAG 物件。

## Replay TB + VCD（I2S debug 建議入口）

`tb/replay_tb.v` 把 I2S audio frame 從文字檔回放進 `i2s_to_spdif.v`，用與
`tb.v` 相同的獨立 BMC decoder 比對 audio，並把刺激訊號與整個 DUT hierarchy
dump 到 `out/replay.vcd`（可用 `+vcd=` 覆寫）。不用改 RTL、不用重新
build bitstream，適合在 sim 裡看事件前後任意 internal signal。

向量格式：每行一個 audio frame，兩個 24-bit hex（左 / 右），不加 `0x`、不加註解：

```
00001234 00005678
00002345 00006789
```

```sh
make -B replay    # 沒給向量時用內建 pattern，16-bit / I2S_DELAY=1
make -B replay REPLAY_ARGS='+vectors=/path/audio.hex +frames=200 +trigger=frame +trigger_frame=42 +post=4'
make -B replay REPLAY_ARGS='+vectors=/path/audio.hex +trigger=error +post=4'
```

24-bit / left-justified 可覆寫編譯 defines：

```sh
make -B replay REPLAY_DEF='-DAUDIO_WIDTH=24 -DI2S_DELAY=0 -DNUM_FRAMES=200'
```

常用 plusargs：

| plusarg | 意義 |
| --- | --- |
| `+vectors=<file>` | 向量檔；沒給則用內建 pattern |
| `+frames=N` | frame 數（default 200） |
| `+trigger=error\|frame\|none` | 觸發來源（default `error`） |
| `+trigger_frame=N` | `trigger=frame` 的 frame index |
| `+post=N` | 觸發後再跑幾個 frame（default 4） |
| `+inject_frame=N` | 故意翻一個 expected LSB，用來驗證錯誤觸發流程 |

輸出：

- `out/replay.vcd`：stimulus + 完整 DUT hierarchy，可用 GTKWave 直接看。
- `out/replay_trigger.txt`：`trigger=<source> time=<ps> frame=<n>`；`time` 單位是
  1 ps（與 VCD timescale 相同），可直接拿去定位波形。

## 驗證證據（實際執行）

```
make lint     -> lint warnings: 0（verilator --lint-only -Wall -DSIM，90 -> 0）
make -B sim   -> RESULT: PASS x4 (16/24-bit × delay=0/1, 200 frames)
                 RESULT: PASS tb_i2s_spdif_fifo（channel-aware L/R + order
                 + rd_und wiring；n_left=64 n_right=63、left_energy>0、
                 right_energy=0）
                 RESULT: PASS cdc_snapshot atomic no-tear
                 ALL SIMS PASS (16/24-bit, delay=0 and delay=1, board-path)
make -B sim_crosscheck -> PASS x4（golden vs shared encoder，逐 bit payload/
                 preamble/C/parity；覆蓋 pre_start_msb 與 phase 改寫）
make -B sim_peq    -> PASS peq_biquad（impulse bit-exact、tail -2 在 ±4、
                 saturation）+ PASS peq_stereo（1k +3dB / 2k flat / 隔離）
make -B sim_path   -> PASS i2s_input_mon + PASS fifo_read_ctrl
                 （level-prefill/underfill/telemetry：level_max=8, min=0）
make -B sim_p3_2a  -> PASS 24bit-capture top16 + PEQ + out16 + gain224
make synth    -> Found and reported 0 problems
make -B build -> IOLOGIC d20_ioff connected；core_clk promoted to global；
                 core_clk fmax 32.77/33.44 MHz PASS @12 MHz（實際 5.6 MHz，
                 ~5.9x 餘量）；DP16KD 1/56；MULT18X18D 8/28；
                 TRELLIS_FF 1221；TRELLIS_COMB 1882/24288（P2 版 2057，
                 dead-code cleanup 後）。bit SHA 2793d6be…。
P1-2 量化證據（tb_peq_biquad + Python 模型）：
  truncation：impulse[0]=1011，零輸入 tail -2 LSB（-84 dBFS）
  round-to-nearest：impulse[0]=1012，tail -23 LSB（-63 dBFS）→ 回退
  symmetric round：tail -76 LSB（更糟）→ 不採用
板級量測（PEQ +3 dB 版，振幅 8192、ch5 輸出峰值，含 224/256 音量）：
  頻率     量測    44.1 kHz 整數模型
  100 Hz    7207        7207
  500 Hz    7454        7454
  1 kHz    10153       10153
  2 kHz     7445        7445
  5 kHz     7219        7219
  （量測版為 truncation 量化，與現行 RTL 一致；修正前峰值誤在 2 kHz）
make flash    -> Verifying write Done / Refresh: DONE（2793d6be…）
post-flash JTAG -> payload 5s：mismatch=0 unlock=0 in_clip=0 out_clip=0
                 wr_drop=0 rd_und=0 in_jump=0 RESULT=CLEAN；
                 b1_bad 每次串流啟動 +1~2（外部 BCLK 起停，播放中不變）
SRAM + JTAG 讀兩次比對（P2-1/P2-2 硬體驗證）：
  ch5 00c50000/00c50000 match=True peq_clip=0（來源非 full-scale）
  ch8 f1000020 match=True min=0 max=32（=PREFILL_WORDS）
  ch9 f2001f00 match=True level=31
make -B replay -> RESULT: PASS - frames=200 subframes=400（內建 pattern）
replay +trigger=frame +trigger_frame=4 +post=2 -> TRIGGER + PASS
replay +trigger=error +inject_frame=3 +post=2 -> 預期 FAIL（錯誤觸發流程）
DAC           -> 補上與 DSPi 相同的 channel status 後實際出聲（使用者確認）
```

除錯過程中已定位的根因（歷史紀錄）：

1. `I2S_DELAY=1`：DSPi `i2s_input.pio` 證實標準 I2S 在 LRCK edge 後一個
   BCLK 才是 MSB；`I2S_DELAY=0` 會讓取樣錯位。
2. Channel status：V/U/C 全 0 時 BMC 波形本身可被獨立解碼器 lock，但 DAC
   沒聲音；改成 DSPi 的 `byte0=0x04 / byte4=0x0B` 後正常。
3. PEQ 統計錯誤（修正前）：單一共用 biquad 在 88.2 kHz strobe 下等效
   Fs 加倍，+3 dB 峰值跑到 2 kHz；`peq_stereo` 每聲道獨立狀態修正。
4. `rd_und` 死計數（修正前）：`sample_pop && empty` 數學上不可能成立；
   改為計 `spdif_tx.underrun`，dead port 已移除。
5. PEQ 造成的 L/R 對調風險（修正前）：PEQ 加一級 register 使 word 對
   subframe 位移一個 slot；channel-aware（channel bit 走 pipeline、
   preamble 跟隨樣本 channel）後由整合 TB 驗證不再對調。

## 已知限制

- PEQ 係數固定在 44.1 kHz 設計點；餵 48 kHz 時中心頻率會變成
  `1 kHz × 48/44.1 ≈ 1.09 kHz`（P3-1，未做）。要支援其他取樣率需重算
  係數（可做係數 bank 或 Fs detect）。
- 24-bit 路徑只有 capture（top-16 進 PEQ，輸出仍 16-bit；P3-2A）；
  真 24-bit 輸出需加寬 PEQ（P3-2B，未做）。board 維持 `AUDIO_WIDTH=16`，
  24-bit 需真 24-bit 來源。
- `CHANNEL_FROM_SAMPLE=1` 下 `spdif_tx` 的自由 `channel` 計數器在板級是
  dead code，但 IP wrapper（`C_FRAME_MODE=1`、`CHANNEL_FROM_SAMPLE=0`）
  需要，保留共用。
- `spdif_rx_probe.d20_pre`（Z/X/Y）已解出但未上 JTAG；硬體 L/R 驗證需
  暫時把它接到一個 channel 或靠 left-only 來源。
- **新 pinmap（K18/T18/R17/M17）實體接線未驗**；`make flash` 前請用
  示波確認 `n18/g20/k20/l20`/`d20` 與外部來源接線。
- `make sim_debug` 基線即有 ch2/ch3/ch4 三個 signature 檢查失敗
  （`e344655` 之前就存在，非近期改動引入；未在必過清單）。
- 單元 testbench（`tb_spdif_tx` / `tb_i2s_rx` / `tb_fifo_async`）尚未整合
  進 Makefile，需手動 `iverilog` 編譯；其餘皆有 make target。
- level min/max 只到 ch8/ch9 的 11-bit；長時間漂移量測尚未執行
  （P2-2 的「先量再改」前置）。
- CI 只跑 sim + lint（non-fail），不含 synth/P&R，不驗 LPF pin 合法性。

## 附註

- 檔案更名歷史：`top_i2s_test.v` → `top_i2s_spdif.v`、
  `pins_i2s_test.lpf` → `pins_i5.lpf`。舊的 `test-*` Makefile targets
  保留為別名（`test-synth` / `test-pnr` / `test-bit` / `test-flash` / `test-sram`）。
- 還原方式：`i2s_spdif/` 是獨立目錄，未修改 `looptest/` 或 `breathled/`。
  板上的 flash 可隨時用 `make flash` 重建；回退到任一 commit：
  `git checkout <sha> -- i2s_spdif/rtl i2s_spdif/pins_i5.lpf && make -B build && make flash`。
- Debug 碼清單（保留未刪，見 commit `928241a`）：`spdif_debug` /
  `jtag_debug` / `spdif_rx_probe` / `jitter_mon` / `i2s_input_mon` /
  `cdc_snapshot`、所有 `dbg_*` port、clip/underrun/level telemetry、
  `d20_pre`、IP wrapper 需要的自由 `channel` 計數器。
