# Replyzer

[English](#english) | [日本語](#japanese)

<a id="english"></a>

**Replyzer** is the PC app for a low-cost mixed-signal instrument that not only watches signals but can also **reply to them**.
You set up trigger → action rules, and when an input changes (an edge, a pulse width, an analog level,
a UART / SPI / I2C message), the device itself drives digital outputs, analog outputs and
UART / SPI / I2C messages a set time later. It keeps recording all the while, so the inputs and the replies
appear on the same time axis.

The supported hardware is ShrikeAnalyzer, a [Shrike Lite](https://github.com/vicharak-in/shrike) (RP2040 + FPGA)
mounted on a carrier board, and compatible devices. The firmware, the FPGA design and the board are in
[shrike_analyzer](https://github.com/gear2nd-droid/shrike_analyzer).

> Status: early development. The USB protocol may change.

## Download

Windows builds are on the [Releases](https://github.com/gear2nd-droid/replyzer/releases) page. Unzip
`replyzer-<version>-windows-x64.zip` and run `replyzer.exe`. Keep all the files in the same folder
(`replyzer-mcp.exe` is used by the AI terminal, the `.pdb` files add line numbers to crash records).

See the [user manual](docs/manual.md) for how to use it.

## Videos

- [Digital + Analog I/O Multi-Instrument | Replyzer app walkthrough](https://www.youtube.com/watch?v=Q_4f2zlK-og)
- [Just ask an AI to measure and control | Shrike Analyzer Kit, a hand-soldered multi-instrument](https://www.youtube.com/watch?v=KeZFhXtUkT0)

## Features

- Digital: 8 inputs (3.3 V, change times recorded), 8 outputs. In fast mode the 8 inputs are sampled in 20 ns steps.
- Analog: 2 inputs, 2 outputs, 0–3.3 V, 10 kS/s. Function generator (sine, square, triangle and more).
- **Trigger → action rules** run inside the device (16 rules, up to 8 steps per rule,
  re-armed automatically after firing). Conditions: DI edge / pattern / pulse width, AD level crossing / window,
  UART / SPI / I2C receive pattern. Actions: set DO, set DA, start / stop a waveform, send a UART / SPI / I2C
  message. Outputs are scheduled from the input time recorded by the hardware (exact for delays of 300 µs or more).
- Decoders: UART, SPI, I2C. Sending UART / SPI / I2C messages from the digital outputs.
- Capture files (`.rzcap`), VCD export, calibration, firmware update over USB.
- **MCP server** (`replyzer-mcp`): AI assistants can capture, decode and drive the outputs
  ([docs/mcp.md](docs/mcp.md)).
- A built-in demo device (a simulated device with the outputs looped back to the inputs) lets you try every feature without hardware.
- The UI is in English and Japanese.

## Build

A recent stable Rust (edition 2024) is required.

```sh
cargo build --release
```

| Executable | Description |
|---|---|
| `target/release/replyzer` | GUI |
| `target/release/replyzer-test` | CLI for hardware tests (`replyzer-test --demo all` runs against the demo device) |
| `target/release/replyzer-mcp` | MCP server |

## Layout

| Path | Contents |
|---|---|
| `replyzer-protocol/` | USB protocol, trigger engine, waveform and message generation (`no_std`, shared with the firmware) |
| `replyzer-app/` | GUI, test CLI, decoders, demo device |
| `replyzer-mcp/` | MCP server |
| `docs/` | User manual, MCP documentation |

## License

The code is MIT OR Apache-2.0; the documents in `docs/` are CC-BY-SA-4.0. See [LICENSE.md](LICENSE.md) for details.

"Shrike" and "Shrike Lite" are product names of Vicharak Computers Pvt. Ltd., used here to name the supported
hardware. This project is not affiliated with Vicharak.

---

<a id="japanese"></a>

# Replyzer（日本語）

**Replyzer** は、信号を見るだけでなく**応答もできる**、低価格のミックスドシグナル計測器の PC アプリです。
トリガ → アクションのルールを設定すると、入力に変化があったとき（エッジ、パルス幅、アナログのレベル、
UART / SPI / I2C の電文）、そこから決まった時間の後に、デバイス自身がデジタル出力、アナログ出力、
UART / SPI / I2C の電文を出します。その間も記録を続けるので、入力と応答を同じ時間軸で見られます。

対応するハードウェアは、[Shrike Lite](https://github.com/vicharak-in/shrike)（RP2040 + FPGA）を
キャリア基板に載せた ShrikeAnalyzer とその互換機です。ファームウェア、FPGA の設計、基板は
[shrike_analyzer](https://github.com/gear2nd-droid/shrike_analyzer) にあります。

> 状況：開発の初期段階です。USB の通信の仕様は変わることがあります。

## ダウンロード

Windows 版は [Releases](https://github.com/gear2nd-droid/replyzer/releases) のページにあります。
`replyzer-<版>-windows-x64.zip` を展開して `replyzer.exe` を起動します。ファイルはすべて同じフォルダに
置いてください（`replyzer-mcp.exe` は AI ターミナルで使い、`.pdb` はクラッシュの記録に行番号を入れます）。

使い方は [取扱説明書](docs/manual.md#japanese) を見てください。

## 動画

- [デジタル×アナログ 入出力マルチ計測器｜PCアプリ Replyzer 操作ガイド](https://www.youtube.com/watch?v=L8s_fqruWTE)
- [AIに日本語で頼むだけで計測と制御｜手はんだで作るマルチ計測器「Shrike Analyzer キット」](https://www.youtube.com/watch?v=nj7uXMEer6Y)

## 機能

- デジタル：入力 8ch（3.3 V、変化の時刻を記録）、出力 8ch。高速モードでは入力 8ch を 20 ns 単位で取ります。
- アナログ：入力 2ch、出力 2ch、0〜3.3 V、10 kS/s。ファンクションジェネレータ（正弦波、矩形波、三角波など）付き。
- **トリガ → アクションのルール**をデバイスの中で動かします（16 ルール、1 ルールに最大 8 ステップ、
  発火後は自動で再び待ち受け）。条件：DI のエッジ / パターン / パルス幅、AD のレベル超え / 範囲、
  UART / SPI / I2C の受信パターン。動作：DO を出す、DA を出す、波形の開始 / 停止、UART / SPI / I2C の
  電文を送る。出力は、ハードウェアが記録した入力の時刻を基準に予約します（遅延が 300 µs 以上なら正確）。
- デコーダ：UART、SPI、I2C。デジタル出力から UART / SPI / I2C の電文を送る機能。
- 取得データのファイル（`.rzcap`）、VCD への書き出し、校正、USB でのファーム更新。
- **MCP サーバ**（`replyzer-mcp`）：AI アシスタントが取得、解読、出力の操作をできます
  （[docs/mcp.md](docs/mcp.md#japanese)）。
- 内蔵のデモ機（出力が入力に折り返された模擬デバイス）で、ハードウェアなしですべての機能を試せます。
- 画面の表示は英語と日本語。

## ビルド

新しい安定版の Rust（edition 2024）が必要です。

```sh
cargo build --release
```

| 実行ファイル | 内容 |
|---|---|
| `target/release/replyzer` | GUI |
| `target/release/replyzer-test` | ハードウェア試験用の CLI（`replyzer-test --demo all` でデモ機に対して実行） |
| `target/release/replyzer-mcp` | MCP サーバ |

## 構成

| 場所 | 内容 |
|---|---|
| `replyzer-protocol/` | USB の通信仕様、トリガエンジン、波形と電文の生成（`no_std`。ファームウェアと共用） |
| `replyzer-app/` | GUI、試験用 CLI、デコーダ、デモ機 |
| `replyzer-mcp/` | MCP サーバ |
| `docs/` | 取扱説明書、MCP の説明 |

## ライセンス

コードは MIT OR Apache-2.0、`docs/` の文書は CC-BY-SA-4.0 です。詳細は [LICENSE.md](LICENSE.md) を見てください。

「Shrike」と「Shrike Lite」は Vicharak Computers Pvt. Ltd. の製品名で、対応するハードウェアの名前として
書いています。このプロジェクトは Vicharak とは関係ありません。
