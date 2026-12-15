# MCP サーバ（AI アシスタントから計測・出力する）

`replyzer-mcp` は MCP（Model Context Protocol）サーバです。Claude などの AI アシスタントから、このアナライザで信号を取得・解読し、DO / DA / 波形 / UART・SPI・I2C の電文を出せます。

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
