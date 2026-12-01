# I2S → S/PDIF（Colorlight i5）

標準 I2S（MSB delayed 1 bit、64fs）轉 IEC 60958 consumer / S/PDIF
biphase-mark 單線輸出。包含可參數化 IP、self-checking testbench，以及
Colorlight i5（LFE5U-25F-6BG381C）的板級設計。

## 目錄結構

| 目錄 | 內容 |
| --- | --- |
| `rtl/` | 板級 + IP core 的所有 Verilog RTL |
| `tb/` | testbench、test-only decoder/checker、golden encoder |
| `host/` | JTAG 觀測 python 工具 |
| `out/` | 所有產生檔（TB 執行檔、VCD、json/config/bit）；`make clean` 會整個刪除 |
| （根目錄） | `Makefile`、`README.md`、`pins_i5.lpf` |

## 檔案

| 檔案 | 用途 |
| --- | --- |
| `rtl/spdif_tx.v` | 唯一的 BMC encoder；板級與 IP wrapper 共用，`AUDIO_WIDTH = 16 / 24`；16-bit gain 在 `start_tx` 鎖存 sample 以切開 BRAM→gain 組合路徑 |
| `rtl/i2s_to_spdif.v` | I2S 取樣 front-end，薄殼包 `spdif_tx`；port / latency / bitstream 不變 |
| `tb/i2s_to_spdif_golden.v` | test-only 原始獨立 encoder，供交叉比對參考（不進板級 bitstream） |
| `tb/tb_spdif_crosscheck.v` | 原始 golden vs 共用 encoder：handoff 由 TB 自行產生（不參考 golden internals），逐 subframe 比對完整 28-bit payload、preamble、C bit、parity |
| `tb/bmc_check.v` | test-only 共用 BMC decoder/checker；`tb.v` / `replay_tb.v` 用 1x，crosscheck 用 4x oversampling，不復用 DUT 編碼邏輯 |
| `tb/tb.v` | self-checking testbench：接 `bmc_check`，檢查 preamble / audio / parity / V/U |
| `rtl/top_i2s_spdif.v` | 板級頂層：pass-through、clock/reset、audio path、debug/JTAG 接線 |
| `pins_i5.lpf` | i5 腳位約束（輸入下拉、輸出 LVCMOS33） |
| `rtl/i2s_rx.v` / `rtl/fifo_async.v` / `rtl/i2s_spdif_fifo.v` | 板級音訊路徑（BCLK 取樣 → async BRAM FIFO → BMC 傳送） |
| `rtl/spdif_debug.v` | 所有 observation 集中於此：K18/d20 解碼、payload 比對、interval monitor、channel packing |
| `rtl/sync_2ff.v` | 跨 clock domain 的兩級同步器 |
| `rtl/jtag_debug.v` | ECP5 JTAGG ER1/ER2 debug port |
| `rtl/spdif_rx_probe.v` | 獨立 BMC 接收解碼器（K18 / d20，debug/reference 用） |
| `tb/tb_spdif_debug.v` | `spdif_debug` 的 self-check（channel layout + payload 比對） |
| `tb/rx_probe_tb.v` | `spdif_rx_probe` 的仿真 testbench（200/200 sample） |
| `host/jtag_watch.py` | JTAGG 長時監控：`--mode payload / anomaly / interval` |
| `host/jtag_jitter_read.py` | 舊名入口（--mode interval → jtag_watch 實作） |
| `Makefile` | 仿真、IP synth、板級 build / flash / sram |
| `tb/sine_tb.v` | 早期正弦測試（Makefile 未使用，保留供參考） |

> 檔案更名：`top_i2s_test.v` → `top_i2s_spdif.v`、
> `pins_i2s_test.lpf` → `pins_i5.lpf`。舊的 `test-*` Makefile targets 保留為別名。

## IP 介面與時序假設

| 訊號 | 定義 |
| --- | --- |
| `clk` | 128 × Fs，模組主時脈 |
| `bclk` | 64 × Fs = `clk/2`，與 `clk` 同步，在 `clk` 上升沿翻轉 |
| `lrck` | 0 = 左聲道，1 = 右聲道；在 `bclk` 下降沿變化 |
| `i2s_data` | `bclk` 下降沿變化、上升沿取樣；`I2S_DELAY=0` 時 LRCK 後第一個 bit 即 MSB，`I2S_DELAY=1` 時 MSB 延後一個 BCLK |
| `reset_n` | 同步、低態重置 |
| `spdif_out` | BMC 編碼後的 S/PDIF 輸出 |

輸出延遲：取樣在 current channel slot 完成，於下一個 LRCK edge 送出，
latency = 半個 audio frame（一個 channel slot）。

### 單一 BMC encoder

`spdif_tx.v` 是唯一編碼器：板級用 `VOLUME_GAIN_Q8=230`、`C_FRAME_MODE=0`
（`DRIVE=4/SLOW` 的 d20 輸出），IP wrapper 用 `256` / `C_FRAME_MODE=1`
重現原始 bitstream。`C_FRAME_MODE=1` 只補 golden 在 right subframe 早一個
slot 算 C bit 的差異，不影響音訊取樣。`make -B sim_crosscheck` 用原始
`i2s_to_spdif_golden.v` 與共用 encoder 逐一比對 16/24-bit × delay 0/1。

### S/PDIF 編碼（已證實）

- Subframe 32 bit：slot 0–3 preamble、4–7 AUX、8–27 audio（20 bit）、
  28 V、29 U、30 C、31 even parity。
- 16-bit audio 放在 slot 12–27，slot 8–11 與 AUX（slot 4–7）補 0；
  24-bit audio 放在 slot 4–27（AUX 承載低 4 bit）。
- Biphase-mark：每 bit 兩個 half-cell；第一 half-cell 與前一相反；
  bit=0 第二 half-cell 不變，bit=1 再跳變。
- Preamble（前級狀態=0）：Z `11101000`、X `11100010`、Y `11100100`；
  前級狀態=1 時取互補。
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

外部 I2S 四條訊號同時直接導出，並餵給 IP 產生 S/PDIF：

| 訊號 | 外部輸入 | 直接輸出 | 實際頻率 |
| --- | --- | --- | --- |
| mclk | `e2` | `n18` | 22.4 MHz = 512 × Fs |
| bclk | `b1` | `k20` | 2.9 MHz = 64 × Fs |
| fsclk / LRCK | `d2` | `g20` | 44.1 kHz = Fs |
| data | `a3` | `l20` | 24-bit MSB first |
| S/PDIF out | — | `d20` | BMC encoded，`DRIVE=4 SLEWRATE=SLOW`（見 `pins_i5.lpf`） |
| SPDIF ref | `k18` | — | 外部參考輸入，只解碼觀察，不與 `d20` 比對 |

`AUDIO_WIDTH = 16` + `I2S_DELAY = 1`：標準 I2S 在 LRCK edge 後延遲一個 BCLK
才出現 MSB，取該 channel slot 的前 16 個資料 bit；S/PDIF slot 8–11 與 AUX 補 0。
`CORE_CLK_DIV = 4`：core clk = MCLK/4 ≈ 5.6 MHz = 128 × Fs，符合 IP 需求。
若 MCLK 不是 512 × Fs，修改 `top_i2s_spdif.v` 的 `CORE_CLK_DIV`（1 / 2 / 4）。

> 曾有 `b1` / `d2` 對調的錯誤，導致 `lr_edge` 每週期成立、`d20` 變成
> 0x5555/0xAAAA 交替波形；現已修正。

## 建置與燒錄

```sh
cd i2s_spdif
make sim          # IP 仿真，16/24-bit × I2S_DELAY=0/1
make sim_crosscheck # 原始 golden encoder vs 共用 spdif_tx（逐 bit 比對）
make sim_debug    # spdif_debug 仿真（channel packing + payload 比對）
make sim_jitter   # jitter_mon 仿真
make synth        # IP synthesizability check
make build        # 產生 top_i2s_spdif.bit
make flash        # 寫入 SPI flash 並讀回驗證
make sram         # 只載入 SRAM（重開機即消失）
make clean        # 清除產生檔
```

燒錄使用 `openFPGALoader -c dirtyJtag --freq=6000000`；板載 flash 為
GigaDevice GD25Q16C（16 Mb）。

目前板上狀態（2026-12-01）：flash 與 SRAM 都是 encoder 統一、且 16-bit gain
已加一級 `sample_gain_r` 的 bitstream，`make flash` 已 verify 通過。此處的
commit hash 只記錄 bitstream 來源，不代表目前 HEAD；若要回復到更早的
`e2b68f9`，checkout 後重新 `make -B build && make flash`。

## JTAG debug

`jtag_debug.v` 使用 ECP5 硬體 JTAGG（ER1 / ER2），不需佔用一般 IO。
所有 observation 集中在 `spdif_debug.v`，跨域欄位先經 `sync_2ff` 同步到
`e2` 才打包，因此一個 32-bit channel 不會混到不同取樣時刻的欄位。
ER2 的 8-bit bit counter 修正後，`select_channel()` 可穩定選到 ch0–ch7；
ch0 仍是 TAP reset 後的 ER1 預設頻道。

最常用的讀取（ch0 不必選 channel）：

```sh
python3 -c "
import sys, time
sys.path.insert(0, '/Users/qn/Code/ecp5/looptest')
from dirtyjtag import Ecp5Jtag
e = Ecp5Jtag(khz=6000)
print('idcode', hex(e.idcode()))
for _ in range(12):
    v = e.read_er1(bits=32)
    print('ch0=%08X mismatch=%d unlock=%d d20_bad=%d b1_bad=%d' %
          (v, (v >> 16) & 0xFF, (v >> 8) & 0xFF, (v >> 4) & 0xF, v & 0xF))
    time.sleep(0.05)
"
```

| channel | 內容 |
| --- | --- |
| ch0 | `{A5, d20_mismatch[7:0], d20_unlock[7:0], d20_bad_cnt[3:0], b1_bad_cnt[3:0]}`（ER1 預設） |
| ch1 | `{5A, 4'b0, in_clip, out_clip, wr_drop, rd_und, in_jump}` |
| ch2 | `{C2, d20_min, d20_max, d20_anomaly_cnt}`：d20 both-edge interval |
| ch3 | `{C3, b1_min, b1_max, b1_anomaly_cnt}`：BCLK rising interval |
| ch4 | `{C4, d20_last_bad, b1_last_bad, d20_bad_cnt, b1_bad_cnt}` |
| ch5 | `{k_total[15:0], k_gap[15:0]}`：K18 decoded 計數與 subframe 間隔 |
| ch6/ch7 | `0x5A5A5A5A` / `0xA5A5A5A5` 簽名（用來驗證選到正確 channel） |

`d20_mismatch` 是「d20 解出的 audio ≠ `spdif_tx` 實際打包的 audio」的
8-bit saturating 計數；`d20_unlock` 是 decoder lock 後再掉 lock 的次數。
K18 只當外部時序 reference，不要求與 d20 audio 逐位元相等。
ER2 讀值可用 `e.select_channel(n)` 驗證 readback 後再 `e.read_er1()`。

長時間監控邏輯集中在 `jtag_watch.py`，舊腳本只剩薄殼 wrapper：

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

`replay_tb.v` 把 I2S audio frame 從文字檔回放進 `i2s_to_spdif.v`，用與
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
| `+vectors=<file>` | 向量檔；沒給则用內建 pattern |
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
make -B sim   -> RESULT: PASS x4 (16/24-bit × delay=0/1)
                  ALL SIMS PASS (16/24-bit, delay=0 and delay=1)
make -B sim_crosscheck -> PASS x4 (golden vs shared encoder, 192 subframes)
make synth    -> Found and reported 0 problems
make -B sim_debug -> RESULT: PASS d20_got=80 mismatch=20 k_total=80
                     (lock 前 false preamble 不計數；注入錯誤 expected payload
                      後 mismatch 正確遞增)
make -B build -> IOLOGIC d20_ioff / core_clk global；core_clk fmax
                70.73/70.08 MHz @ 12 MHz（原 42.00/44.02），critical path
                變成 sample_gain_r -> gain -> sf_data_tx (14.27 ns)
make sram     -> ch0/ch1/ch2/ch5/ch6/ch7 不變；ch3/ch4 的 b1 interval 偶發
                1 次 5~7 e2 cycle glitch（新舊 bitstream 都出現過，屬啟動
                一次性事件；d20_mismatch / unlock / rd_und 全為 0）
make flash    -> Writing 100% / Verifying write Done / Refresh: DONE
                 （含 sample_gain_r pipeline；曾遇 TDO stuck，重插電源後成功）
make -B replay -> RESULT: PASS - frames=200 subframes=400 (內建 pattern)
replay +trigger=frame +trigger_frame=4 +post=2
              -> TRIGGER t=104736000 frame=4；RESULT: PASS subframes=12；
                 replay_trigger.txt 寫入（共用 decoder 後 checking 晚半個 clk，
                 故時間較舊值差 81 ns）
replay +trigger=error +inject_frame=3 +post=2
              -> ERROR frame 3 ch 0；TRIGGER reason=error；RESULT: FAIL（預期）
JTAG ER1      -> K18 lock=1，subframe gap 255/256 e2 cycles
JTAG d20      -> BMC decode lock=1、parity 正確、間隔 255 e2 cycles；
                  I2S_DELAY=1 後 audio 正常
DAC           -> 補上與 DSPi 相同的 channel status 後實際出聲（使用者確認）
仿真          -> RESULT: PASS valids=200 lock=1 (spdif_rx_probe)
```

除錯過程中最後兩個根因：

1. `I2S_DELAY=1`：DSPi `i2s_input.pio` 證實標準 I2S 在 LRCK edge 後一個
   BCLK 才是 MSB；`I2S_DELAY=0` 會讓取樣錯位。
2. Channel status：V/U/C 全 0 時 BMC 波形本身可被独立解碼器 lock，但 DAC
   沒聲音；改成 DSPi 的 `byte0=0x04 / byte4=0x0B` 後正常。

## 已知限制

- 只驗證 16/24-bit、44.1 kHz；其他取樣率只要維持 `clk=128Fs`、
  `bclk=clk/2` 即可得到相同時序，但未逐一量測。
- `k18` 是外部 S/PDIF 參考來源，音訊內容與 `d20` 不同，不做逐位元比對；
  只觀察 BMC lock 與取樣振幅是否同量級。
- `d20_mismatch` 只在 decoder lock 後計數；lock 前的假 preamble 不會污染
  saturating counter，因此 reset 後的絕對值可直接判定。

## 還原方式

此目錄是獨立新增，未修改 `looptest/` 或 `breathled/`。
板上的 flash 可隨時用 `make flash` 重建；若要回復到更名前的狀態，
把 `top_i2s_spdif.v` / `pins_i5.lpf` 改回舊名，並執行 `make test-flash`（別名）。
