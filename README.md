# Replyzer

**Replyzer** は、信号を見るだけでなく**応答もできる**、低価格のミックスドシグナル計測器の PC アプリです。
トリガ → アクションのルールを設定すると、入力に変化があったとき（エッジ、パルス幅、アナログのレベル、
UART / SPI / I2C の電文）、そこから決まった時間の後に、デバイス自身がデジタル出力、アナログ出力、
UART / SPI / I2C の電文を出します。その間も記録を続けるので、入力と応答を同じ時間軸で見られます。

対応するハードウェアは、[Shrike Lite](https://github.com/vicharak-in/shrike)（RP2040 + FPGA）を
キャリア基板に載せた ShrikeAnalyzer とその互換機です。ファームウェア、FPGA の設計、基板は
[shrike_analyzer](https://github.com/gear2nd-droid/shrike_analyzer) にあります。

> 状況：開発の初期段階です。まだリリースしておらず、USB の通信の仕様は変わることがあります。

使い方は [取扱説明書](docs/manual.md) を見てください。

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
  （[docs/mcp.md](docs/mcp.md)）。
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
