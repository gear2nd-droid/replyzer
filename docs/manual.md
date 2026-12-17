# Replyzer User Manual

[English](#english) | [日本語](#japanese)

<a id="english"></a>

Replyzer is the PC app for ShrikeAnalyzer (an instrument made of a Shrike Lite and a dedicated carrier board) and compatible devices. One device can work as:

- **Logic analyzer**: 8 DI channels
- **Protocol analyzer**: receives and decodes UART / SPI / I2C messages on DI, and sends them from DO
- **Oscilloscope**: 2 AD channels (0–3.3 V, 10 kS/s)
- **Digital output**: 8 DO channels, set High / Low by hand
- **Analog output**: 2 DA channels; set a voltage by hand, or output waveforms as a function generator
- **Triggers / actions**: the device drives outputs automatically according to input conditions
- **AI terminal**: ask Claude Code or Codex to measure and drive outputs

All screenshots were taken with the built-in demo (a simulated device that runs without hardware).

Video walkthrough: [Digital + Analog I/O Multi-Instrument | Replyzer app walkthrough](https://www.youtube.com/watch?v=Q_4f2zlK-og)

---

## 1. Getting started

### 1.1 Starting the app

Run `replyzer.exe`. To build it from source:

```
cd replyzer
cargo build --release
```

The resulting `target/release/replyzer.exe` is the app. `replyzer-mcp.exe`, built in the same folder, is used by the AI terminal ([§8](#8-ai-terminal)), so keep the two in the same folder.

![Screen right after starting](manual_images/start.png)

### 1.2 UI language

Switch between English and 日本語 in the "🌐" menu at the top right. The setting is kept for the next start.

### 1.3 Connecting

1. Connect the Shrike to the PC over USB.
2. Choose the port in "Port" at the top left (Shrike ports are marked with ★). If it is not listed, refresh with 🔄.
3. Press "Connect". Once connected, the firmware and FPGA versions appear in the toolbar.

Without hardware, press "Connect demo" to try every feature with a simulated device. In the demo, DI0–7 carry these signals:

| DI | Demo signal |
|---|---|
| DI0 | UART 115200 bps ("Hello Shrike!") |
| DI1–3 | SPI (CS / SCK / MOSI, 1 MHz) |
| DI4–5 | I2C (SCL / SDA, 100 kHz) |
| DI6 | PWM 2 kHz, 30 % duty |
| DI7 | 1 kHz square wave |

AD0 carries a 200 Hz sine wave, and AD1 receives the output of DA0.

> **Mind the input voltage**: DI is 3.3 V logic. Do not feed 5 V signals directly. The AD input range is 0–3.3 V.

---

## 2. Screen layout

![Main screen](manual_images/main.png)

| Area | Contents |
|---|---|
| Top (toolbar) | Connection, capture start/stop, sampling settings, files, view range, cursor readings |
| Left | Channels, protocol decoders, manual output, function generator, send messages, triggers, log |
| Center | Waveforms (DI, decode results, AD, DA, DO) |
| Bottom | Decoded data table (list of decoded messages) |
| Right (collapsible) | AI terminal (open with "◀ AI" at the top right) |

Drag the borders between the left, bottom and right areas to resize them.

---

## 3. Capturing waveforms

![Toolbar](manual_images/toolbar.png)

### 3.1 Starting and stopping

"▶ Start" starts capturing and "■ Stop" stops it. Choose how to capture in the menu to its right.

| Mode | Behaviour |
|---|---|
| Continuous | Keeps capturing until you press "■ Stop" |
| Single trigger | Stops when the chosen trigger rule (#0–#15) fires, keeping only the given time (ms) "Before" and "After" the firing. Rules are set in [§6](#6-triggers--actions) |
| Timed | Captures for the given number of seconds, then stops |

### 3.2 Sampling

- **DI sample rate**: the interval at which DI is read. Shorter shows finer detail but sends more data to the PC. Aim for about 10 times the speed of the signal.
- **AD 10 kS/s**: records AD0 / AD1 at 10 kS/s. Uncheck it to not record AD (DA still works, and AD triggers still run).

These two cannot be changed while capturing.

### 3.3 Viewing and navigating waveforms

| Action | Effect |
|---|---|
| Mouse wheel | Zoom the time axis in / out |
| Drag / horizontal scroll | Move along the time axis |
| Left click | Place cursor A |
| Right click | Place cursor B |
| "Fit" | Show the whole captured range |
| "10µs" "1ms" "10ms" "100ms" | Switch the view width |
| "Follow latest" | While capturing, always show the latest data at the right edge |

With cursors placed, the times of A and B, their difference (Δ) and its reciprocal (frequency) appear on the right of the toolbar. The DI values and AD voltages at cursor A appear above the table at the bottom.

When zoomed in, the decode lanes show each byte's value.

![Zoomed in (UART decode)](manual_images/zoom.png)

---

## 4. Channels and protocol decoders

### 4.1 Channels

"Channels" on the left lists DI0–7, DO0–7, AD0–1 and DA0–1, one per row. The checkbox on the left decides whether the lane is shown, and the field on the right gives it a name. Names are free text and are used as lane names (DI names are also used when choosing decoder signals).

Waveforms are shown from top to bottom in the order DI, DO, protocol decoders, AD, DA. DO and DA lanes are shown even when unchecked once manual output or a sent message uses that channel.

To the right of the name, choose the internal pull resistor (about 50 kΩ) of each DI. It takes effect on the device at once and is saved in the settings.

| Choice | When to use |
|---|---|
| Pull-down (default) | An input with nothing connected reads Low |
| Pull-up | To read a switch to GND or an open-drain output (such as I2C). Reads High while not pressed, Low when pressed |
| No pull | When the other side always drives High / Low |

The carrier board's DIN pins connect straight to the microcontroller through 100 Ω, so switches can be read without external resistors.

### 4.2 Protocol decoders

![Protocol decoder settings](manual_images/decoder.png)

"Protocol decoders" can hold as many UART / SPI / I2C decoders as you like. Add them with the "Add:" buttons and remove them with "Delete". Each decoder has these settings:

| Type | Settings |
|---|---|
| UART | Signal, baud rate, data bits, parity, stop bits, inverted |
| SPI | CS (or none), SCK, MOSI, MISO, mode 0–3, bits, MSB first |
| I2C | SCL, SDA |

Changing a setting re-decodes the captured data on the spot. Uncheck "Show" to hide the lane in the waveform view.

Besides DI input, messages sent from DO with "Send messages" are decoded automatically. Each message setting (type, pins, baud rate, etc.) gets a "UART TX", "SPI TX MOSI" or "I2C TX SDA" lane showing the decoded values. They can also be chosen in the decoded data table, e.g. "UART TX DO0". The lanes are shown even before anything is sent.

### 4.3 Decoded data table

The table at the bottom lists the messages of the chosen decoder in time order. Clicking a time places cursor A there and moves the waveform view to it.

- **Export CSV**: saves the results of the shown decoder as CSV.
- **Export VCD (DI)**: saves the DI waveforms as VCD, which opens in PulseView, GTKWave and others.

---

## 5. Outputs

The output features work while connected to a device. If capturing is stopped when you operate an output, capturing starts automatically so the output is recorded.

### 5.1 Manual output

In "Manual output", the DO0–7 checkboxes set each pin High / Low, and the DA0 / DA1 sliders output 0–3.3 V. "DA code" below shows the value sent to the device (calibrated).

### 5.2 Function generator

![Function generator](manual_images/fgen.png)

Outputs waveforms from DA0 / DA1.

- **Waveform**: sine, square, triangle, sawtooth, arbitrary
- **Settings**: frequency, amplitude (peak), offset, phase, cycles (0 = run until stopped)
- **Square**: the duty can be set too.
- **Arbitrary**: "Load CSV" loads one period of values. The loaded values are scaled so that their min to max range matches the amplitude.

"Start" starts the output and "Stop" returns to the manual DA value. DA is updated at 10 kS/s (each value is held for 100 µs). The DA output has an RC filter (fc 1.6 kHz), so the amplitude drops at higher frequencies; the screen shows a notice when that happens.

The figure below shows a 200 Hz sine wave output from DA0 (in the demo, DA0 comes back on AD1).

![DA0 sine wave observed on AD1](manual_images/fgen_wave.png)

### 5.3 Send messages (UART / SPI / I2C)

![Send messages](manual_images/tx.png)

Sends messages from DO. The waveform is exact to the tick. Up to 16 messages can be registered (#0–#15). Only messages used by enabled trigger rules and messages you press "Send" on are sent to the device. Inside the device all messages share one space, which holds up to 4096 DO changes in total (up to 1024 per message). For example, "OK\r\n" on a 115200 bps UART takes about 40. If it does not fit, the log says "A message does not fit".

| Type | Settings |
|---|---|
| UART | TX pin, baud rate, data bits / stop bits, parity, inverted |
| SPI | CS (or none), SCK / MOSI pins, clock, mode 0–3, MSB first |
| I2C | SCL / SDA pins, clock, address (7-bit), bytes to read (0 = write only) |

Enter the data as text (escapes such as `\r\n` work). Check "Hex" to enter hex such as `01 A5 FF`. Below the input field, the byte count, the number of changes and the time to send are shown.

Press "Send" to send; the sent waveform appears in the DO lanes. I2C pins are open-drain, so external pull-up resistors are needed. While a message is being sent, other DO outputs wait until it ends.

---

## 6. Triggers / actions

![Triggers / actions](manual_images/trigger.png)

When an input condition is met, the device drives the outputs by itself. No PC is involved, so the reaction delay is fixed to the tick. Up to 16 rules (#0–#15) can be set. Unused rules do not add any load. A rule can have up to 8 outputs. A "Message" output chooses one of the 16 messages (#0–#15) in "Send messages".

**Condition** (one per rule)

| Condition | Meaning |
|---|---|
| DI edge | Rising / falling / both edges of the chosen DI |
| DI pattern | The 8 DIs match the given pattern (0 / 1 / -) |
| DI pulse width | The High or Low width falls in the given range |
| AD threshold | AD crosses the given voltage |
| AD window | AD enters or leaves the given range |
| UART receive / SPI receive / I2C receive | The given message was received |

A condition can also have:

- **AND (DI)**: DI levels that must hold at the same time as the condition.
- **Once / Re-arm**: fire only once, or any number of times.
- **Hold-off**: the minimum interval after firing until the rule can fire again.

**Outputs** (add with "+ Add output"; run in order of delay from the trigger)

| Output | Meaning |
|---|---|
| DO | Set the chosen bits to 0 / 1 (- leaves them unchanged) |
| DA | Output a voltage |
| Waveform | Start / stop the function generator |
| Message | Send a message registered in "Send messages" |

Delays of 300 µs or more are recommended. Shorter ones come out late, and the number of late outputs is shown in the panel. (With nothing being received, DI triggers are on time from 50 µs and AD triggers from 200 µs. While DI changes a lot, such as while receiving a message, trigger detection is delayed, so 300 µs or more is needed.)

**How to use**

1. Check "Enabled" on the rule.
2. Write the rules to the device with "Write & arm". They are also written automatically when capturing starts.
3. When a rule fires, its "fired" count next to the rule name goes up and a firing mark appears on the waveform.

"Disarm" stops all rules. "Save" and "Load" save the rule settings to, and load them from, a JSON file.

---

## 7. Files

| Action | Contents |
|---|---|
| Open… / Save… | Save / load captured data as `.rzcap`. Settings such as channel names and decoders are saved with it and restored on opening |
| Settings ▸ Save settings… / Load settings… | Save / load only the settings, without data, as a JSON file (below) |
| Export CSV | Decode results ([§4.3](#43-decoded-data-table)) |
| Export VCD (DI) | DI waveforms ([§4.3](#43-decoded-data-table)) |

**Settings files**

Keep settings for each kind of measurement and recall them later. Not available while capturing.

- Saved: capture mode (continuous / single / timed), DI sample rate, AD on/off, channel names and visibility, decoders, function generator, trigger / action rules, messages in "Send messages"
- Not saved: connection port, UI language, AI terminal settings (these are per PC, so loading keeps the current values). The calibration is stored in the board ([§9](#9-assembly-check--calibration))

Trigger rules are written to the device when you press "Write & arm" after loading, or when capturing starts. To save / load only the trigger rules, use "Save" / "Load" in [§6](#6-triggers--actions).

The app settings are saved automatically to `%APPDATA%\replyzer\settings.json` and restored at the next start.

---

## 8. AI terminal

![AI terminal](manual_images/terminal.png)

"◀ AI" at the top right opens a terminal on the right side. If Claude Code or Codex is installed on this PC, it can be started with Replyzer's measurement and output features (the MCP server) attached. No API key setup is needed; log in with each CLI as usual.

1. Choose Claude Code / Codex / Shell in the menu at the top left.
2. Press "Start".
3. Ask the AI in your own words.

Example requests:

- "Read the UART on DI0 at 115200 for 2 seconds and tell me what's on it"
- "Send "AT\r\n" from DO0 and look at the UART reply on DI1"
- "Output a 100 Hz, 1 Vp-p sine on DA0 and measure the amplitude on AD0"
- "Capture 5 ms before and after a falling edge on DI3 and save it"

The AI uses the device through this app. If the app is not connected to the device, it connects automatically when the AI starts using it (to the port selected in the toolbar). What the AI does appears on screen as is:

- Captured data: the waveforms in the center
- Trigger rules and their outputs (actions): "Triggers / actions"
- Messages: "Send messages"
- Waveform settings: "Function generator"
- DO / DA values: "Manual output"
- DI pulls: "Channels"

"● AI connected" in the header shows that the AI is using the device through this app.

| Item | Contents |
|---|---|
| Folder… | Working folder. Files the AI saves go here. Defaults to `Documents\Replyzer` |
| Font size | Font size of the terminal |
| Stop | Ends the started program |

Keys in the terminal:

- **Ctrl+C**: copy if there is a selection, otherwise interrupt (^C)
- **Ctrl+V**: paste
- **Mouse wheel**: scroll the history
- **Japanese input (IME)**: works. The Enter that confirms a conversion is not sent (press Enter again after confirming to send)

**Notes**

- If the AI starts capturing while the app is capturing, the app's capture stops and switches to the AI's capture.
- When the AI sets trigger rules or messages, "Triggers / actions" and "Send messages" in the app are replaced by the AI's settings (because the device contents are replaced too). Save settings you want to keep first with "Settings ▸ Save settings…".

For using the MCP server on its own and the list of features (tools) the AI can use, see [mcp.md](mcp.md).

---

## 9. Assembly check & calibration

![Assembly check & calibration](manual_images/wizard.png)

Checks the carrier board after assembly and calibrates AD / DA, step by step. Open it while connected with "Assembly check & calibration…" in the toolbar.

1. **Setup**
   - Connect J4 (DOUT0–7) to J3 (DIN0–7) with jumper wires, same number to same number.
   - Bridge JP1 and JP2 with solder (DA0→AD0, DA1→AD1).
2. **DIO**: drives each DO in turn and checks that it reaches the DI with the same number. Problems are reported as "does not change (open wire / bad solder joint)", "another DI changed (wires swapped)", "several DIs changed (possible short)" and so on.
3. **Analog**: outputs 0.5 / 1.65 / 2.8 V on DA and reads it back on AD. A difference within 0.1 V is OK.
4. **Calibration**: uses a multimeter (DMM). Measure the DA output between the DA pin of J2 (TP3 / TP4) and GND, enter the reading and press "Record". Repeat this 4 times (DA0 and DA1 × 2 points).

After the 4th record, the PC computes the calibration and writes it to the board's (Shrike's) flash. If capturing, it stops first automatically. When the write is done, "Calibrated and saved in the board" is shown.

The calibration lives in the board, so it is used automatically on connection even on another PC or after reinstalling the app. Firmware updates do not erase it. If the board has no calibration when connecting, the log says "not calibrated". **When done, open JP1 and JP2 again.**

---

## 10. Operating modes

Replyzer works with these 2 operating modes of the device. For how to switch modes, see the [ShrikeAnalyzer](https://github.com/gear2nd-droid/shrike_analyzer) documentation.

- **Full function**: all features in this manual are available
- **Fast DI**: captures the 8 DI channels at 50 MHz (20 ns steps). DO, AD, DA, waveforms and triggers are not available

---

## 11. Firmware update

While connected, press "Update firmware…" in the toolbar and choose a UF2 or ELF file. The device restarts into the bootloader and the file is written. The FPGA bitstream is updated together with the firmware. When done, wait a few seconds and press "Connect".

---

## 12. Troubleshooting

| Symptom | What to check |
|---|---|
| The port is not listed | Re-plug USB and press 🔄 |
| "⚠ Dropped" appears | Lower the DI sample rate, or turn AD off when not needed. If the signal changes too often, the transfer to the PC cannot keep up |
| AD / DA do not work | Check whether the log says "Warning: the FPGA version is not …". If so, update the firmware |
| Output buttons cannot be pressed | Check that you are connected. Outputs are not available in fast DI mode |
| Trigger outputs come out late | Make the delay 300 µs or more |
| The AI terminal stays at "AI not connected" | Check that the app is connected to the device, and that only one Replyzer is running (only one can work with the AI) |

"Log" on the left records connections, captures and errors.

### Crash records

When the app or the device crashes, look at these records (please attach them when reporting a bug).

| Record | Location / contents |
|---|---|
| App log | `%APPDATA%\replyzer\replyzer.log`. The same as "Log" on the left, with timestamps. Shows what was going on just before a crash (moved to `replyzer.old.log` when it exceeds 4 MB) |
| App crash | `%APPDATA%\replyzer\crash.log`. Where it crashed, with a stack trace. At the next start, the log says "The previous run ended in a crash". The MCP server's crashes are recorded in `replyzer-mcp.log` and the same `crash.log` |
| Device crash | When the device crashes, it leaves a record and restarts automatically (USB comes back within a few seconds). At the next connection the log says "The device restarted after a crash: …" with the kind (panic / hard fault / core0 stall / core1 (USB) stall) and details |

Keep `replyzer.pdb` in the same folder as `replyzer.exe`; the crash records then include source line numbers.

---

## Appendix: the screenshots in this manual

The screenshots are rendered by test code while connected to the demo device (`replyzer-app/src/manual_shots.rs`). After changing the UI, retake them with:

```
cd replyzer
cargo test -p replyzer-app manual_shots -- --ignored --test-threads=1
```

---

<a id="japanese"></a>

# Replyzer 取扱説明書

Replyzer は、ShrikeAnalyzer（Shrike Lite と専用キャリア基板を組み合わせた計測器）およびその互換機を PC から使うためのアプリです。1 台で次のことができます。

- **ロジックアナライザ**：DI 8ch
- **プロトコルアナライザ**：UART / SPI / I2C の電文を DI で受けて解読し、DO から送る
- **オシロスコープ**：AD 2ch（0〜3.3 V、10 kS/s）
- **デジタル出力**：DO 8ch。High / Low を手動で出す
- **アナログ出力**：DA 2ch。電圧を手動で出すほか、ファンクションジェネレータとして波形も出せる
- **トリガ / アクション**：入力の条件に応じて、デバイスが自動で出力する
- **AI ターミナル**：Claude Code や Codex に計測や出力を頼める

画面の図はすべて内蔵のデモ（実機なしで動く模擬デバイス）で撮ったものです。

操作の動画：[デジタル×アナログ 入出力マルチ計測器｜PCアプリ Replyzer 操作ガイド](https://www.youtube.com/watch?v=L8s_fqruWTE)

---

## 1. 準備

### 1.1 起動

`replyzer.exe` を起動します。ソースからビルドする場合は次のとおりです。

```
cd replyzer
cargo build --release
```

できあがった `target/release/replyzer.exe` が本体です。同じフォルダにできる `replyzer-mcp.exe` は AI ターミナル（[§8](#8-ai-ターミナル)）で使うので、2 つは同じフォルダに置いてください。

![起動直後の画面](manual_images/start.png)

### 1.2 画面の言語

右上の「🌐」のメニューで English / 日本語 を切り替えます。設定は次回の起動時にも引き継がれます。

### 1.3 接続

1. Shrike を USB で PC につなぎます。
2. 左上の「接続先」でポートを選びます（Shrike のポートには ★ が付きます）。一覧にないときは 🔄 で更新します。
3. 「接続」を押します。接続できると、ツールバーにファームと FPGA の版が出ます。

実機がないときは「デモ接続」を押すと、模擬デバイスで全機能を試せます。デモでは DI0〜7 に次の信号が入っています。

| DI | デモの信号 |
|---|---|
| DI0 | UART 115200 bps（"Hello Shrike!"） |
| DI1〜3 | SPI（CS / SCK / MOSI、1 MHz） |
| DI4〜5 | I2C（SCL / SDA、100 kHz） |
| DI6 | PWM 2 kHz、デューティ 30 % |
| DI7 | 1 kHz の矩形波 |

AD0 には 200 Hz のサイン波が入っており、AD1 には DA0 の出力が戻ってきます。

> **入力電圧に注意**：DI は 3.3 V ロジックです。5 V の信号を直接入れないでください。AD の入力範囲は 0〜3.3 V です。

---

## 2. 画面の構成

![メイン画面](manual_images/main.png)

| 場所 | 内容 |
|---|---|
| 上部（ツールバー） | 接続、取得の開始と停止、サンプリングの設定、ファイル、表示範囲、カーソルの読み値 |
| 左側 | チャンネル、プロトコル解析、手動出力、ファンクションジェネレータ、通信送信、トリガ、ログ |
| 中央 | 波形（DI、デコード結果、AD、DA、DO） |
| 下部 | 解析結果の表（デコードした電文の一覧） |
| 右側（折り畳み） | AI ターミナル（右上の「◀ AI」で開く） |

左側と下部、右側の境目はドラッグで広げたり狭めたりできます。

---

## 3. 波形を取る

![ツールバー](manual_images/toolbar.png)

### 3.1 取得の開始と停止

「▶ 取得開始」で取得を始め、「■ 停止」で止めます。取得のしかたはその右のメニューで選びます。

| モード | 動作 |
|---|---|
| 連続 | 「■ 停止」を押すまで取り続けます |
| 単発トリガ | 選んだトリガのルール（#0〜#15）が発火したら止めます。発火の「前」「後」の指定時間（ms）だけを残します。ルールは [§6](#6-トリガ--アクション) で設定します |
| 時間指定 | 指定した秒数だけ取って止めます |

### 3.2 サンプリング

- **DI サンプリング**：DI を見る間隔です。短いほど細かく見えますが、PC に送るデータが増えます。信号の速さの 10 倍程度を目安にしてください。
- **AD 10 kS/s**：AD0 / AD1 を 10 kS/s で取ります。チェックを外すと AD を取りません（DA は使えます。AD のトリガも動きます）。

取得中は、この 2 つは変えられません。

### 3.3 波形の見方と操作

| 操作 | 動作 |
|---|---|
| マウスホイール | 時間軸の拡大・縮小 |
| ドラッグ / 横スクロール | 時間軸の移動 |
| 左クリック | カーソル A を置く |
| 右クリック | カーソル B を置く |
| 「全体表示」 | 取得した範囲全体を表示 |
| 「10µs」「1ms」「10ms」「100ms」 | 表示幅を切り替え |
| 「最新に追従」 | 取得中、常に最新のデータを右端に表示 |

カーソルを置くと、ツールバーの右側に A・B の時刻、時間差（Δ）、その逆数（周波数）が出ます。カーソル A の位置の DI の値と AD の電圧は、下部の表の上に出ます。

拡大すると、デコード結果のレーンに 1 バイトずつ値が表示されます。

![拡大表示（UART のデコード）](manual_images/zoom.png)

---

## 4. チャンネルとプロトコル解析

### 4.1 チャンネル

左側の「チャンネル」に、DI0〜7、DO0〜7、AD0〜1、DA0〜1 が 1 行ずつ並びます。左のチェックでそのレーンを表示するかどうかを決め、右の欄で名前を付けます。名前は自由に付けられ、波形のレーン名に使われます（DI の名前は、デコーダの信号選択にも使われます）。

波形は、上から DI、DO、プロトコル解析、AD、DA の順に並びます。DO と DA のレーンは、手動出力や電文の送信でそのチャンネルを使うと、チェックが外れていても表示されます。

名前の右で、DI ごとに内蔵のプル抵抗（約 50kΩ）を選べます。すぐにデバイスに反映され、設定に保存されます。

| 選択 | 使いどころ |
|---|---|
| プルダウン（既定） | 何もつないでいない入力は Low になります |
| プルアップ | GND に落とすスイッチや、オープンドレインの出力（I2C など）を読むとき。押していない間は High、押すと Low になります |
| プルなし | 相手が常に High / Low を出しているとき |

キャリア基板の DIN は 100Ω を通して直接マイコンにつながっているので、外付けの抵抗なしでスイッチを読めます。

### 4.2 プロトコル解析

![プロトコル解析の設定](manual_images/decoder.png)

「プロトコル解析」には、UART / SPI / I2C のデコーダを好きな数だけ置けます。「追加:」のボタンで増やし、「削除」で消します。各デコーダで設定する項目は次のとおりです。

| 種類 | 設定 |
|---|---|
| UART | 信号、ボーレート、データ長、パリティ、ストップビット、反転 |
| SPI | CS（なしも可）、SCK、MOSI、MISO、モード 0〜3、ビット数、MSB ファースト |
| I2C | SCL、SDA |

設定を変えると、取得済みのデータもその場で解読し直されます。「表示」のチェックを外すと、波形上のレーンを隠せます。

DI の受信だけでなく、「通信送信」で DO から送った電文も自動で解読します。電文の設定（種類、ピン、ボーレートなど）ごとに「UART TX」「SPI TX MOSI」「I2C TX SDA」のレーンが現れ、解読した値が出ます。解析結果の表でも「UART TX DO0」のように選べます。レーンは、送る前から表示されています。

### 4.3 解析結果の表

下部の表には、選んだデコーダの電文が時刻順に並びます。時刻をクリックすると、その位置にカーソル A を置いて波形を移動します。

- **CSV 出力**：表示中のデコーダの結果を CSV で保存します。
- **VCD 出力 (DI)**：DI の波形を VCD で保存します。PulseView や GTKWave などで開けます。

---

## 5. 出力する

出力の機能はデバイスに接続しているときに使えます。出力を操作したときに取得が止まっていれば、出力を記録するために取得が自動で始まります。

### 5.1 手動出力

「手動出力」では、DO0〜7 のチェックで各ピンを High / Low にし、DA0 / DA1 のスライダで 0〜3.3 V を出します。下の「DA コード」は、デバイスに送る値（校正済み）です。

### 5.2 ファンクションジェネレータ

![ファンクションジェネレータ](manual_images/fgen.png)

DA0 / DA1 から波形を出します。

- **波形**：サイン、矩形、三角、のこぎり、任意波形
- **設定**：周波数、振幅（片側）、オフセット、位相、回数（0 = 止めるまで出し続ける）
- **矩形波**：デューティも指定できます。
- **任意波形**：「CSV 読込」で 1 周期分の値を読み込みます。読み込んだ値は、最小〜最大が振幅に合わせて伸縮されます。

「開始」で出力を始め、「停止」で手動の DA の値に戻ります。DA は 10 kS/s で更新されます（1 つの値を 100 µs 出します）。DA の出力には RC フィルタ（fc 1.6 kHz）があるため、高い周波数ほど振幅が小さくなります。そのときは画面に注意が出ます。

次の図は、DA0 から 200 Hz のサイン波を出したところです（デモでは DA0 が AD1 に戻ってきます）。

![DA0 のサイン波を AD1 で観測](manual_images/fgen_wave.png)

### 5.3 通信送信（UART / SPI / I2C）

![通信送信](manual_images/tx.png)

DO から電文を送ります。波形は tick 単位で正確に出ます。電文は 16 個まで登録できます（#0〜#15）。デバイスに送るのは、有効なトリガのルールが使う電文と、「送信」を押した電文だけです。デバイスの中では全部の電文で場所を共有していて、DO の変化の数で合計 4096 個まで（1 つの電文は 1024 個まで）入ります。たとえば 115200 bps の UART で "OK\r\n" は 40 個ほどです。入りきらないと、ログに「電文が入りません」と出ます。

| 種類 | 設定 |
|---|---|
| UART | TX のピン、ボーレート、データ長 / ストップビット、パリティ、反転 |
| SPI | CS（なしも可）、SCK / MOSI のピン、クロック、モード 0〜3、MSB ファースト |
| I2C | SCL / SDA のピン、クロック、アドレス（7 bit）、読み出すバイト数（0 = 書き込みのみ） |

データは文字で入力します（`\r\n` などのエスケープも使えます）。「16進」にチェックを入れると、`01 A5 FF` のように 16 進で入力できます。入力欄の下には、バイト数、変化の回数、送信にかかる時間が出ます。

「送信」を押すと送信し、送った波形は DO のレーンに表示されます。I2C のピンはオープンドレインになるので、外部にプルアップ抵抗が必要です。送信中は、ほかの DO の出力は送信が終わるまで待たされます。

---

## 6. トリガ / アクション

![トリガ / アクション](manual_images/trigger.png)

入力の条件が成り立ったときに、デバイスが自分で出力します。PC を介さないので、反応の遅れは tick 単位で決まった値になります。ルールは 16 個まで（#0〜#15）設定できます。使っていないルールは処理の重さに影響しません。1 つのルールの出力は 8 個までです。出力の「電文」では、「通信送信」の 16 個（#0〜#15）から選べます。

**条件**（1 ルールに 1 つ）

| 条件 | 内容 |
|---|---|
| DI エッジ | 指定した DI の立ち上がり / 立ち下がり / 両方 |
| DI パターン | DI 8 本が指定のパターン（0 / 1 / -）になった |
| DI パルス幅 | High または Low の幅が指定範囲に入った |
| AD しきい値 | AD が指定の電圧を横切った |
| AD ウィンドウ | AD が指定範囲に入った、または範囲から出た |
| UART 受信 / SPI 受信 / I2C 受信 | 指定の電文を受けた |

条件には、さらに次の指定を付けられます。

- **AND (DI)**：DI のレベルについて、条件と同時に満たすべき値を指定します。
- **単発 / 再アーム**：1 回だけ発火するか、何度でも発火するかを選びます。
- **不感時間**：発火してから、次に発火できるまでの最小の間隔です。

**出力**（「+ 出力を追加」で追加。トリガからの遅延の順に実行）

| 出力 | 内容 |
|---|---|
| DO | 指定したビットを 0 / 1 にする（- は変えない） |
| DA | 電圧を出す |
| 波形 | ファンクションジェネレータの開始 / 停止 |
| 電文 | 通信送信に登録した電文を送る |

遅延は 300 µs 以上を推奨します。それより短いと出力が遅れ、遅れた回数としてパネルに表示されます（何も受信していなければ、DI のトリガは 50 µs、AD のトリガは 200 µs から予定どおりに出ます。DI の変化が多い間（電文の受信中など）は、トリガの検出が遅れるので 300 µs 以上が必要です）。

**使い方**

1. ルールの「有効」にチェックを入れます。
2. 「書込み・アーム」でデバイスに書き込みます。取得を始めたときにも自動で書き込まれます。
3. 発火すると、ルール名の横の「発火」の回数が増え、波形に発火の印が付きます。

「解除」で全ルールを止めます。「保存」「読込」で、ルールの設定を JSON ファイルに保存したり読み込んだりできます。

---

## 7. ファイル

| 操作 | 内容 |
|---|---|
| 開く… / 保存… | 取得したデータを `.rzcap` で保存・読込します。チャンネル名やデコーダなどの設定も一緒に保存され、開くと元に戻ります |
| 設定 ▸ 設定を保存… / 設定を読込… | データを含まず、設定だけを JSON ファイルに保存・読込します（下記） |
| CSV 出力 | デコード結果（[§4.3](#43-解析結果の表)） |
| VCD 出力 (DI) | DI の波形（[§4.3](#43-解析結果の表)） |

**設定ファイル**

測定の内容ごとに設定を残しておき、あとで呼び出せます。取得中は使えません。

- 保存される設定：取得モード（連続 / 単発 / 時間）、DI サンプリング、AD の有無、チャンネル名と表示、デコーダ、ファンクションジェネレータ、トリガ / アクションのルール、通信送信の電文
- 保存されないもの：接続ポート、画面の言語、AI ターミナルの設定（PC ごとのものなので、読み込んでも今の値のままです）。校正値は基板の中に保存されています（[§9](#9-組立チェック校正)）

トリガのルールは、読み込んだあと「書込み・アーム」を押すか、取得を始めたときにデバイスに書き込まれます。トリガのルールだけを保存・読込したいときは、[§6](#6-トリガ--アクション) の「保存」「読込」を使います。

アプリの設定は `%APPDATA%\replyzer\settings.json` に自動で保存され、次回の起動時に復元されます。

---

## 8. AI ターミナル

![AI ターミナル](manual_images/terminal.png)

右上の「◀ AI」で、右側にターミナルが開きます。この PC に Claude Code または Codex が入っていれば、Replyzer の計測・出力の機能（MCP サーバ）を付けた状態で起動できます。API キーの設定は要りません。ログインは各 CLI でいつもどおり行います。

1. 左上のメニューで、Claude Code / Codex / シェル のいずれかを選びます。
2. 「開始」を押します。
3. AI に日本語で頼みます。

頼み方の例を挙げます。

- 「DI0 の UART を 115200 で 2 秒読んで、何が流れているか教えて」
- 「DO0 から "AT\r\n" を送って、DI1 の UART の応答を見て」
- 「DA0 に 100Hz・1Vp-p のサインを出して、AD0 で振幅を測って」
- 「DI3 の立ち下がりの前後 5 ms を取って保存して」

AI はこのアプリを通してデバイスを使います。アプリがデバイスに接続していないときは、AI が使い始めたときにアプリが自動で接続します（ツールバーで選んでいるポート）。AI がしたことは、そのまま画面に出ます。

- 取得したデータ：中央の波形
- トリガのルールとその出力（アクション）：「トリガ / アクション」
- 電文：「通信送信」
- 波形の設定：「ファンクションジェネレータ」
- DO / DA の値：「手動出力」
- DI のプル：「チャンネル」

ヘッダの「● AI 接続中」は、AI がこのアプリ経由でデバイスを使っている状態を示します。

| 項目 | 内容 |
|---|---|
| フォルダ… | 作業フォルダ。AI が保存したファイルはここに置かれます。既定は `ドキュメント\Replyzer` です |
| 文字の大きさ | ターミナルの文字の大きさ |
| 停止 | 起動したプログラムを終了します |

ターミナルでのキー操作は次のとおりです。

- **Ctrl+C**：選択範囲があればコピー、なければ中断（^C）
- **Ctrl+V**：貼り付け
- **マウスホイール**：履歴のスクロール
- **日本語入力（IME）**：使えます。変換を確定する Enter は送信されません（確定してからもう一度 Enter で送信）

**注意**

- アプリで取得している最中に AI が取得を始めると、アプリの取得は止まり、AI の取得に切り替わります。
- AI がトリガのルールや電文を設定すると、アプリの「トリガ / アクション」と「通信送信」の内容は AI の設定に置き換わります（デバイスの中身も置き換わるため）。残したい設定は、先に「設定 ▸ 設定を保存…」で保存してください。

MCP サーバの単体での使い方と、AI が使える機能（ツール）の一覧は [mcp.md](mcp.md#japanese) にあります。

---

## 9. 組立チェック・校正

![組立チェック・校正](manual_images/wizard.png)

キャリア基板を組み立てたあとの確認と、AD / DA の校正を順に行います。接続中にツールバーの「組立チェック・校正…」で開きます。

1. **準備**
   - J4（DOUT0〜7）と J3（DIN0〜7）を、同じ番号どうしジャンパ線でつなぎます。
   - JP1・JP2 をはんだで短絡します（DA0→AD0、DA1→AD1）。
2. **DIO**：DO を 1 本ずつ動かし、同じ番号の DI に届くかを確かめます。異常があれば、「変化しない（断線・はんだ不良）」「別の DI が変化（配線の入れ違い）」「複数の DI が変化（ショートの疑い）」のように表示します。
3. **アナログ**：DA から 0.5 / 1.65 / 2.8 V を出し、AD で読み戻します。差が 0.1 V 以内なら OK です。
4. **校正**：テスター（DMM）を使います。DA の出力を J2 の DA ピン（TP3 / TP4）と GND の間で測り、表示された値を入力して「記録」を押します。これを 4 回（DA0・DA1 × 2 点）繰り返します。

4 回目を記録すると、PC が校正値を計算して基板（Shrike）のフラッシュに書き込みます。取得中なら自動で止めてから書き込みます。書き込みが終わると「校正して基板に保存しました」と表示されます。

校正値は基板の中にあるので、別の PC につないでも、アプリを入れ直しても、接続したときに自動で使われます。ファームを更新しても消えません。接続したときに校正値がなければ、ログに「校正されていません」と表示されます。**終わったら JP1・JP2 を開放に戻してください。**

---

## 10. 動作モード

Replyzer は、デバイスの次の 2 つの動作モードで使えます。モードの切り替え方は [ShrikeAnalyzer](https://github.com/gear2nd-droid/shrike_analyzer) の説明を見てください。

- **全機能**：この説明書の機能がすべて使えます
- **高速 DI**：DI 8ch を 50 MHz（20 ns 単位）で取ります。DO・AD・DA・波形・トリガは使えません

---

## 11. ファーム更新

接続中にツールバーの「ファーム更新…」を押し、UF2 または ELF ファイルを選びます。デバイスがブートローダで再起動し、ファイルを書き込みます。FPGA のビットストリームもファームと一緒に更新されます。終わったら数秒待ってから「接続」を押してください。

---

## 12. 困ったとき

| 症状 | 確認すること |
|---|---|
| ポートが一覧に出ない | USB を挿し直して 🔄 を押す |
| 「⚠ 取りこぼし」が出る | DI サンプリングを下げるか、AD を使わないときは外す。信号の変化が多すぎると PC への転送が追いつきません |
| AD / DA が動かない | ログに「警告: FPGA 版が … ではありません」と出ていないか。出ていればファームを更新する |
| 出力のボタンが押せない | 接続しているか。高速 DI モードでは出力は使えません |
| トリガの出力が遅れる | 遅延を 300 µs 以上にする |
| AI ターミナルで「AI 未接続」のまま | アプリがデバイスに接続しているか。Replyzer を 2 つ起動していないか（AI と連携できるのは 1 つだけ） |

左側の「ログ」に、接続や取得、エラーの記録が残ります。

### クラッシュの記録

アプリやデバイスが落ちたときは、次の記録を見てください（不具合を報告するときは、これを添えてください）。

| 記録 | 場所・内容 |
|---|---|
| アプリのログ | `%APPDATA%\replyzer\replyzer.log`。左側の「ログ」と同じ内容を時刻付きで。落ちる直前に何をしていたかが分かります（4 MB を超えると `replyzer.old.log` に移します） |
| アプリのクラッシュ | `%APPDATA%\replyzer\crash.log`。落ちた場所とスタックトレース。次に起動したとき、ログに「前回のアプリはクラッシュで終了しました」と出ます。MCP サーバの分は `replyzer-mcp.log` と同じ `crash.log` に残ります |
| デバイスのクラッシュ | デバイスは落ちると記録を残して自動で再起動します（数秒で USB が戻ります）。次に接続したとき、ログに「デバイスはクラッシュして再起動していました: …」と、種類（パニック / ハードフォールト / core0 の停止 / core1（USB）の停止）と内容が出ます |

`replyzer.pdb` は `replyzer.exe` と同じフォルダに置いておいてください。クラッシュの記録にソースの行番号が入ります。

---

## 付録：この説明書の画面について

画面の図は、デモ機に接続した状態をテストコードで描画して作っています（`replyzer-app/src/manual_shots.rs`）。画面を変えたときは、次のコマンドで撮り直せます。

```
cd replyzer
cargo test -p replyzer-app manual_shots -- --ignored --test-threads=1
```
