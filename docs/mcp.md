# MCP server (measuring and driving outputs from an AI assistant)

[English](#english) | [日本語](#japanese)

<a id="english"></a>

`replyzer-mcp` is an MCP (Model Context Protocol) server. With it, an AI assistant such as Claude can capture and decode signals with this analyzer and output DO / DA / waveforms / UART, SPI and I2C messages.

Video: [Just ask an AI to measure and control | Shrike Analyzer Kit, a hand-soldered multi-instrument](https://www.youtube.com/watch?v=KeZFhXtUkT0)

## Build and register

```
cd replyzer
cargo build --release -p replyzer-mcp
```

Example of registering it with Claude Code (Windows):

```
claude mcp add replyzer -- C:\path\to\replyzer\target\release\replyzer-mcp.exe
```

To try it without hardware, add `--demo` at the end (the built-in demo, with DO0–7 looped back to DI0–7).

**Using it together with the GUI**: while the GUI (replyzer) is running, the MCP server always uses the device through the GUI (the GUI relays on `127.0.0.1:47811`; the same applies even if you give a port to `connect`). If the GUI is not connected to the device, the GUI connects automatically to the port selected in its toolbar (waiting up to 4 seconds). Captures taken by the AI, trigger rules and actions, messages, waveform settings, DO / DA values and DI pulls are also shown in the GUI. Settings meant for display in the GUI are passed to the GUI in a dedicated frame used only inside the relay (payload starting with 0x7F, JSON) and are not sent to the device. While the GUI is not running, the MCP server opens the serial port itself. The GUI cannot connect during that time, so close it with `disconnect` when you are done.

## AI terminal in the GUI

"◀ AI" at the top right of the GUI opens a collapsible terminal on the right side. It starts Claude Code or Codex installed on this PC with the Replyzer MCP server attached. No API key setup is needed; you log in with each CLI.

- Claude Code: `claude --mcp-config %APPDATA%\replyzer\mcp.json` (created automatically by the GUI)
- Codex: `codex -c mcp_servers.replyzer.command='…\replyzer-mcp.exe'`
- Shell: PowerShell

`replyzer-mcp.exe` is looked up in the same folder as the GUI exe. The working folder defaults to `Documents\Replyzer` (change it with "Folder…"). Files the AI saves go there. "● AI connected" in the header shows that the MCP server is using the device through the GUI.

Ctrl+C copies when there is a selection, otherwise it interrupts (^C). Ctrl+V pastes, and the mouse wheel scrolls the history. Japanese input (IME) also works.

## Tools

| Tool | Description |
|---|---|
| `list_ports` | List serial ports (Shrike ones marked) |
| `connect` | Connect (through the GUI / auto-detected port / `demo: true`). Returns the versions, operating mode, board ID and DI pulls. Uses the calibration stored in the board's flash (made with the GUI's assembly check & calibration) |
| `disconnect` | Release the device. Closes the serial port if it opened it itself (so the GUI and others can connect). Through the GUI, it only ends the relay; the GUI stays connected |
| `set_di_pull` | Internal pull resistor of the DIs (about 50 kΩ). `ch` (omit for all) and `pull` (`up` / `down` / `none`). All are `down` at startup. Use `up` to read a switch to GND |
| `device_status` | Current DI values, current AD0/AD1 voltages (latest frame), dropped data, armed triggers. Can also be called from `capture`'s `during` |
| `capture` | Captures for the given number of seconds (up to 300) and returns, per DI channel, the number of changes, period, frequency and duty; AD min/mean/max; and the UART/SPI/I2C decode results. `during` runs other tools while capturing (send a message and watch the reply). `edges` also returns the list of DI changes, `ad_points` the AD samples. `save` writes a file (`.rzcap` = everything, opens in the GUI; `.vcd` = DI; `.csv` = decode results, per decoder). `single` takes a single capture (stops when a `set_trigger` rule fires and keeps only `pre_ms` before / `post_ms` after; `seconds` is the longest wait). Take long recordings with one long `capture` (splitting them leaves gaps between calls; if a long call hits the tool timeout, raise it in the client settings — for Claude Code, the `MCP_TOOL_TIMEOUT` environment variable). Before capturing, data received earlier (such as the GUI's own capture) is discarded, and only data from the start of its own capture is used. If the GUI or another client restarts or stops capturing meanwhile, the result carries a warning |
| `set_do` | Outputs of DO0–7 (levels: bit n = DO n) |
| `set_da` | Voltage of DA0/DA1 (calibration applied) |
| `waveform` | DA function generator (sine, square, triangle, sawtooth, arbitrary). The phase can be set too. For an arbitrary waveform, pass one period of voltages in `points` |
| `send_message` | Sends a UART / SPI master / I2C master message from DO (exact to the tick). UART data bits, stop bits and inversion, and SPI without CS and LSB first can also be set |
| `set_trigger` | Writes trigger rules to the device (replaces all rules; `rules: []` clears them). The device evaluates the conditions and drives the outputs |

### set_trigger

Up to 16 rules (output `message`s: up to 15 across all rules, up to 3072 DO changes in total; the rest is for `send_message`). A rule consists of a condition (`event`) and the outputs when it fires (`actions`, up to 8). While measuring, the device watches DI / AD and outputs `delay_us` after the tick where the condition occurred (300 µs or more recommended). Rules are re-armed every time a `capture` starts, and the firing times appear in the `capture` result.

- Conditions: `di_edge`, `di_pattern`, `di_pulse`, `ad_cross`, `ad_window`, `uart`, `spi`, `i2c` (message match)
- Condition options: AND condition on the DI levels (`qual_mask` / `qual_value`), fire once (`once`), minimum interval until the next firing (`holdoff_us`)
- Outputs: `do` (changes only the bits in `mask`), `da` (voltage), `wave` (start/stop a waveform; the waveform settings can be included), `message` (a message with the same arguments as `send_message`; up to 3 across all rules)
- AD conditions are evaluated on the AD samples (10 kS/s, every 100 µs). They are evaluated even if `capture`'s `analog` is false

Example: when "OK" is received on UART at DI0, output a 100 µs pulse on DO7 500 µs later, and send "ACK" from DO6 1 ms later

```json
{ "rules": [ { "event": "uart", "ch": 0, "baud": 115200, "data": "OK", "actions": [
  { "type": "do", "mask": 128, "levels": 128, "delay_us": 500 },
  { "type": "do", "mask": 128, "levels": 0, "delay_us": 600 },
  { "type": "message", "kind": "uart", "tx": 6, "data": "ACK", "delay_us": 1000 } ] } ] }
```

## Examples (what to ask the AI)

- "Read the UART on DI0 at 115200 for 2 seconds and tell me what's on it"
- "Send "AT\r\n" from DO0 and look at the UART reply on DI1" → runs `capture` with `send_message` in `during`
- "Output a 100 Hz, 1 Vp-p sine on DA0 and measure the amplitude on AD0"
- "Make DO7 pulse when "OK" arrives on DI0, and check that it works" → `set_trigger`, then `capture` to see the firing time and the DO7 change
- "Capture 5 ms before and after a falling edge on DI3 and save it" → `set_trigger` and `capture` with `single` / `save`

---

<a id="japanese"></a>

# MCP サーバ（AI アシスタントから計測・出力する）

`replyzer-mcp` は MCP（Model Context Protocol）サーバです。Claude などの AI アシスタントから、このアナライザで信号を取得・解読し、DO / DA / 波形 / UART・SPI・I2C の電文を出せます。

動画：[AIに日本語で頼むだけで計測と制御｜手はんだで作るマルチ計測器「Shrike Analyzer キット」](https://www.youtube.com/watch?v=nj7uXMEer6Y)

## ビルドと登録

```
cd replyzer
cargo build --release -p replyzer-mcp
```

Claude Code に登録する例（Windows）：

```
claude mcp add replyzer -- C:\path\to\replyzer\target\release\replyzer-mcp.exe
```

実機なしで試すときは、最後に `--demo` を付けます（内蔵デモ。DO0〜7 が DI0〜7 にループバックされた状態）。

**GUI との同時使用**：GUI（replyzer）が起動しているときは、MCP サーバは必ず GUI 経由でデバイスを使います（GUI が `127.0.0.1:47811` で中継。`connect` でポートを指定しても同じ）。GUI がデバイスに接続していなければ、GUI がツールバーで選んでいるポートに自動で接続します（最大 4 秒待つ）。AI が取得したデータ、トリガのルールとアクション、電文、波形の設定、DO / DA の値、DI のプルは GUI の画面にも表示されます。GUI に表示するための設定は、中継の中だけで使う専用のフレーム（ペイロード先頭 0x7F、JSON）で GUI に渡し、デバイスには送りません。GUI が起動していないときは、MCP サーバが自分でシリアルポートを開きます。その間は GUI から接続できないので、終わったら `disconnect` で閉じます。

## GUI の AI ターミナル

GUI の右上の「◀ AI」で、右側に折り畳み式のターミナルが開きます。この PC に入っている Claude Code または Codex を、Replyzer の MCP サーバを付けた状態で起動します。API キーの設定は不要で、ログインは各 CLI で行います。

- Claude Code：`claude --mcp-config %APPDATA%\replyzer\mcp.json`（GUI が自動で作成）
- Codex：`codex -c mcp_servers.replyzer.command='…\replyzer-mcp.exe'`
- シェル：PowerShell

`replyzer-mcp.exe` は GUI の exe と同じフォルダから探します。作業フォルダは既定で `Documents\Replyzer` です（「フォルダ…」で変更）。AI が保存したファイルはここに置かれます。ヘッダの「● AI 接続中」は、MCP サーバが GUI 経由でデバイスを使っていることを示します。

Ctrl+C は、選択範囲があればコピー、なければ中断（^C）です。Ctrl+V は貼り付け、マウスホイールで履歴をスクロールします。日本語入力（IME）も使えます。

## ツール

| ツール | 内容 |
|---|---|
| `list_ports` | シリアルポート一覧（Shrike に印） |
| `connect` | 接続（GUI 経由 / ポート自動検出 / `demo: true`）。版・動作モード・ボード ID・DI のプルを返す。基板のフラッシュに保存された校正値（GUI の組立チェック・校正で作る）を使う |
| `disconnect` | デバイスを手放す。自分でシリアルポートを開いていれば閉じる（GUI などから接続できるようになる）。GUI 経由なら中継だけを終え、GUI は接続したまま |
| `set_di_pull` | DI の内蔵プル抵抗（約 50kΩ）。`ch`（省略で全部）と `pull`（`up` / `down` / `none`）。起動時は全部 `down`。スイッチを GND に落として読むときは `up` |
| `device_status` | DI の現在値、AD0/AD1 の現在の電圧（最新の 1 フレーム）、取りこぼし、アーム中のトリガ。`capture` の `during` からも呼べる |
| `capture` | 指定秒数（最長 300 秒）取得し、DI の各チャンネルの変化回数・周期・周波数・デューティ、AD の最小/平均/最大、UART/SPI/I2C の解読結果を返す。`during` で取得中に他のツールを実行できる（電文を送って応答を観測する）。`edges` で DI の変化の一覧、`ad_points` で AD の点列も返す。`save` でファイルに保存（`.rzcap` = すべて・GUI で開ける、`.vcd` = DI、`.csv` = デコード結果をデコーダごとに）。`single` で単発取得（`set_trigger` のルールが発火したら止め、前 `pre_ms` / 後 `post_ms` だけ残す。`seconds` は最長の待ち時間）。長い記録は 1 回の長い `capture` で取る（分けると呼び出しの間が抜ける。長い呼び出しでツールの時間切れになるときは、クライアントの設定（Claude Code なら環境変数 `MCP_TOOL_TIMEOUT`）を延ばす）。取得の前に、前回から溜まっていた受信（GUI 自身の取得のデータなど）は捨て、自分の取得の開始からのデータだけを使う。取得中に GUI などが取得を開始し直した・止めたときは結果に警告を出す |
| `set_do` | DO0〜7 の出力（levels: bit n = DO n） |
| `set_da` | DA0/DA1 の電圧（校正値を反映） |
| `waveform` | DA のファンクションジェネレータ（サイン・矩形・三角・のこぎり・任意波形）。位相も指定できる。任意波形は 1 周期分の電圧を `points` で渡す |
| `send_message` | UART / SPI マスタ / I2C マスタの電文を DO から送る（tick 単位で正確）。UART のデータビット・ストップビット・反転、SPI の CS なし・LSB ファーストも指定できる |
| `set_trigger` | トリガのルールをデバイスに書き込む（全ルールを置き換え、`rules: []` で解除）。条件の判定と出力はデバイスが行う |

### set_trigger

ルールは16個まで（出力の `message` は全ルールで15個まで、DO の変化の数で合計 3072 個まで。残りは `send_message` 用）。1つのルールは、条件（`event`）と、発火したときの出力（`actions`、8個まで）からなります。デバイスが計測中に DI / AD を見て、条件が起きた tick から `delay_us` 後に出力します（300 µs 以上を推奨）。ルールは `capture` を始めるたびにアームし直され、発火した時刻は `capture` の結果に出ます。

- 条件：`di_edge`、`di_pattern`、`di_pulse`、`ad_cross`、`ad_window`、`uart`、`spi`、`i2c`（電文の一致）
- 条件に付けられるもの：DI のレベルの AND 条件（`qual_mask` / `qual_value`）、1回だけ（`once`）、次の発火までの最小間隔（`holdoff_us`）
- 出力：`do`（`mask` のビットだけ変える）、`da`（電圧）、`wave`（波形の開始/停止。波形の設定も書ける）、`message`（`send_message` と同じ引数の電文。全ルールで3個まで）
- AD の条件は AD のサンプル（10 kS/s、100 µs ごと）で判定します。`capture` の `analog` を false にしても判定はします

例：DI0 の UART で "OK" を受けたら、500 µs 後に DO7 に 100 µs のパルスを出し、1 ms 後に DO6 から "ACK" を送る

```json
{ "rules": [ { "event": "uart", "ch": 0, "baud": 115200, "data": "OK", "actions": [
  { "type": "do", "mask": 128, "levels": 128, "delay_us": 500 },
  { "type": "do", "mask": 128, "levels": 0, "delay_us": 600 },
  { "type": "message", "kind": "uart", "tx": 6, "data": "ACK", "delay_us": 1000 } ] } ] }
```

## 使い方の例（AI への頼み方）

- 「DI0 の UART を 115200 で 2 秒読んで、何が流れているか教えて」
- 「DO0 から "AT\r\n" を送って、DI1 の UART の応答を見て」→ `capture` の `during` に `send_message` を入れて実行される
- 「DA0 に 100Hz・1Vp-p のサインを出して、AD0 で振幅を測って」
- 「DI0 に "OK" が来たら DO7 にパルスを出すようにして、動くか確かめて」→ `set_trigger` のあと `capture` で発火時刻と DO7 の変化を見る
- 「DI3 の立ち下がりの前後 5 ms を取って保存して」→ `set_trigger` と `capture` の `single` / `save`
