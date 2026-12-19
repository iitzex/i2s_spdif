# ECP5 專案工作守則（Colorlight i5 / LFE5U-25F）

適用範圍：本 repo 內所有 ECP5 設計（`i2s_spdif/`、`breathled/`、`looptest/` 使用的 FPGA 設計）。
通用工作準則見 `~/.config/opencode/AGENTS.md`；本檔只補 ECP5 / place-and-route 特定規則。

## 建置與證據

- 每次 P&R 變更都要留下 log，不要只看「Program finished normally」：

  ```sh
  make -B build > /tmp/<name>.log 2>&1
  grep -E 'promoting clock net|Max frequency|Critical path|IOLOGIC component|Failed to pack|ERROR' /tmp/<name>.log
  ```

- Root 專案：`make bit`、`make prog`；`i2s_spdif/`：
  `make -B sim`（4 組）、`make build`、`make sram`、`make flash`。
- 燒錄前順序固定：`sim → synth → build → SRAM → JTAG/示波器 → flash`。
  改 RTL / LPF 後用 `make -B`，避免吃到舊 cache。
- `openFPGALoader` 的 cable 是 `dirtyJtag`（大小寫敏感）。
  偶爾出现 `TDO is stuck at 0`：先用 `Ecp5Jtag.idcode()` 確認 JTAG 正常，再重試一次，不要連續改設計。

## ecp5-JTAGG vendored source 同步

`i2s_spdif` 內的 ecp5-JTAGG 檔案（`rtl/`、`tb/`、`host/` 相關檔）是 vendored copy；
source-of-truth 是 `/Users/qn/Code/ecp5/ecp5-JTAGG`（remote `git@github.com:iitzex/ecp5-JTAGG.git`）。

- **每次任務開始、跑任何 test/build 之前，先同步上游**：
  `git -C ../ecp5-JTAGG pull` → `make check-vendor`。上游有新 commit 就先
  把 vendored 檔案同步過來再動工——不要在舊 copy 上驗證或開發
  （2026-12-20：上游已修 `ila_advance` 隔字跳字 bug，本地差點在舊碼上繼續跑）。
- 若在 `i2s_spdif` 內改到這些檔案，**同一輪要把修正同步回 source repo**，
  在那邊跑 `make sim` + `make lint`，commit + push。
- 反向亦然：改了 `../ecp5-JTAGG`，要把上游檔案複製回 `i2s_spdif`，再跑
  `make check-vendor` 確認一致；如果 sibling checkout 不在，就先
  `git clone git@github.com:iitzex/ecp5-JTAGG.git ../ecp5-JTAGG`。
- 已知的 app-specific override 清單維護在 Makefile 的 `VENDOR_LOCAL`
  （目前只有 `rtl/ecp5_jtagg_ila.v`：PEQ loader 必須實例化在 ILA wrapper
  內、緊鄰 JTAGG）。新 override 必須加進 `VENDOR_LOCAL` 並在註解寫原因；
  清單外的任何 DIFF 都是 drift，`check-vendor` 會失敗。

## Place & Route 優化守則

每次只改**一個變數**，做 A/B 對照，並保留前後 log 與量測數據。

### 1. 時脈

- 先從 build log 確認 clock 被放上 global network：

  ```
  Info:     promoting clock net <name> to global network
  ```

  沒有的話先修 clock 來源或層級，不要直接加 PLL。
- 不要用 fabric logic gating clock；用 clock enable。
- 由高頻 clock 除頻產生的 domain，要同時看 `Max frequency` 與 `Critical path report`，
  確認時序餘量遠大於實際操作頻率。
- PLL（`EHXPLLL`）是最後手段：它可以濾高頻 jitter，但會改變相位，
  可能讓 I2S / 外部介面取樣錯位。改 PLL 必須重跑全部 sim 與 JTAG 驗證。

### 2. IO 暫存器與 jitter

- 對抖動敏感的輸出，在 pad 端做 retime：用 `OFS1P3DX`（output）/
  `IFS1P3DX`（input），或以 `syn_useioff` 當提示。
- **只有 build log 出現下面這行才算真的進 IOLOGIC**：

  ```
  Info: IOLOGIC component <inst> connected to PIO Bel ...
  ```

  `IOLOGIC: 0/128` 代表沒有任何 IOFF。
- IOFF 輸出不能再被 FPGA 內部邏輯觀察。若要 JTAG 診斷，請接 IOFF 前的訊號；
  若同一條 net 同時接 pad 與 fabric decoder，nextpnr 會報
  `Failed to pack flipflop ... with 'syn_useioff' set into IOLOGIC`。
- LPF 的 `DRIVE` / `SLEWRATE` 是可 A/B 的電氣參數：
  `DRIVE=8` + `FAST` 容易 ringing，在示波器上常被誤判為 jitter。
  先用示波器量 overshoot 與 edge jitter 再決定，不要默認越快越好。

### 3. Timing closure

- 只看 nextpnr 的 `Max frequency` 與 `Critical path report`。
  先縮短組合路徑或加 pipeline，不要靠放寬約束掩蓋問題。
- JTAG debug 電路也要檢查有沒有變成 critical path；必要時用 `` `ifdef SIM ``
  隔離，或保留但不接入高速路徑。

### 4. 腳位約束

- 最終版 LPF 要 `LOCATE` 所有對外 pin。
  root Makefile 的 `--lpf-allow-unconstrained` 只適合早期實驗，不應出現在最終交付。
- 改 LPF 後一定要 `make -B build`，並在 log 確認 pin 沒有被忽略。

## 驗收格式

每項變更都要寫出：

1. 實際執行的指令
2. build log 關鍵行（clock / IOLOGIC / critical path）
3. 預期 vs 實際（示波器、JTAG、音訊，或「no functional change」的判定）
4. 如何還原（改回哪一行 / 哪個參數）

範例與已驗證數據見 `i2s_spdif/README.md` 的「驗證證據」。

## 已知工具鏈事實 / 已評估但不建議

- Yosys `synth_ecp5` 會自動 `promoting clock net` 到 global network。
- `attrmvcp -copy -attr syn_useioff` 會把 attribute 從 wire 搬到 driving FF，
  但**不保證** nextpnr 真的把 FF 放進 IOB；必須看 IOLOGIC 訊息。
- 這個板上 ER2 channel 選擇不穩定，JTAG debug 把最重要資料放 ch0（ER1 預設讀取）。
- 已評估但目前不建議：
  - 加 PLL 追求更低 jitter：相位風險高，且 `core_clk` 已在 global network。
  - 把 d20 的內部 decoder 直接接在 IOFF 輸出：會導致 IOLOGIC packing 失敗。
  - 用短視窗相關性判定音訊方向／頻率：容易誤判，要用足夠樣本數。
