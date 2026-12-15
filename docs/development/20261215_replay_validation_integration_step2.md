# Replay安全検査統合 Step 2：RAW安全検査

## 1. 基本情報

- 日付：2026年12月15日
- 開発段階：段階5 P2
- 基準コミット：d6ab889
- 実装コミット：cf607de
- 状態：実装・オフライン検証完了

## 2. 実装内容

prepareReplayData()にRAW安全検査を接続した。

CSV読み込み成功後、リサンプリング前に以下の順序で検査する。

1. 時刻・サンプル数・総時間・最大時間間隔
2. 音出力適合性
3. 座標の有限性
4. AABB安全可動範囲
5. 隣接点間距離
6. 移動速度
7. 加速度

既存の検査関数を再利用した。

- RAWデータの最小サンプル数は3点とした。
- 音出力検査にはrawMetadataとrawColumnsを渡す。
- CSV生成元による検査の分岐は設けない。
- 最初の検査失敗時に処理を中止する。
- 検査項目単位の日英診断メッセージを追加した。
- 異常データの自動補正は行わない。
- 既存の状態管理は変更しない。

## 3. 統合試験用安全制限値

既存の試験専用安全制限値を維持した。

| 項目 | 上限値 |
|---|---:|
| サンプル数 | 100 |
| 総時間 | 1000 ms |
| RAW時間間隔 | 10 ms |
| 隣接点間距離 | 5 mm |
| 移動速度 | 100 mm/s |
| 加速度 | 1000 mm/s² |

AABBには既存のTEST_REPLAY_WORKSPACEを使用した。

これらは実機用安全制限値ではない。

## 4. 統合試験用CSV

tests/replay/に以下の7ファイルを追加した。

| ファイル名 | 用途 |
|---|---|
| valid_raw.csv | 正常な等速直線運動 |
| invalid_interval.csv | 最大時間間隔超過 |
| invalid_audio.csv | 非対応音出力 |
| invalid_workspace.csv | AABB範囲外 |
| invalid_distance.csv | 隣接点間距離超過 |
| invalid_speed.csv | 速度超過 |
| invalid_acceleration.csv | 加速度超過 |

既存の試験用CSVは変更していない。

正常系CSVは3点、時間間隔10 ms、速度50 mm/s、加速度0 mm/s²とした。

## 5. 統合試験

testPrepareReplayData()を5件から11件に拡張した。

| ID | 試験内容 | 結果 |
|---|---|---|
| P01 | 正常CSVからのデータ生成 | PASS |
| P02 | CSV読み込み失敗 | PASS |
| P03 | RAW最小点数不足による拒否 | PASS |
| P04 | 以前の検査結果の無効化 | PASS |
| P05 | 実機用安全制限値未設定による拒否 | PASS |
| P06 | RAW最大時間間隔超過 | PASS |
| P07 | RAW音出力異常 | PASS |
| P08 | RAW可動範囲外 | PASS |
| P09 | RAW隣接点間距離超過 | PASS |
| P10 | RAW速度超過 | PASS |
| P11 | RAW加速度超過 | PASS |

P01およびP04aの入力をvalid_raw.csvへ変更した。

P03は従来のリサンプリング失敗用CSVを使用するが、RAW検査で先に拒否されるため、試験目的を変更した。

P06～P11では以下を自動判定する。

- prepareReplayData()の戻り値がfalse。
- RawDataReadyがtrue。
- ResampledDataReadyがfalse。
- ReplayDataValidatedがfalse。
- ReplayReadyがfalse。

具体的な拒否理由は日英の出力メッセージで確認した。

## 6. ビルド・回帰試験

Debug / x64で4回ビルドし、すべて成功した。

既存のD9035およびLNK4099警告以外に新規警告は確認されなかった。

途中、P04aの入力ファイル名の変更漏れによりP04が失敗した。修正後の再試験では全件合格した。

最終統合試験結果：

- 日本語：11/11
- 英語：11/11

共通回帰試験スクリプトを使用した。

```bash
bash scripts/run_regression_tests.sh
```

| 分類 | 合格数 |
|---|---:|
| CSV入力検査 | 19/19 |
| リサンプリング | 10/10 |
| CSV保存・保護 | 11/11 |
| Replay安全検査 | 18/18 |
| CLI排他制御 | 21/21 |
| 合計 | 79/79 |

共通回帰試験スクリプトおよび既存の期待終了コードは変更していない。

## 7. 安全上の制約

- ENABLE_REPLAY = falseを維持。
- ReplayReadyを有効化していない。
- ReplayDataValidatedの本番有効化は未実装。
- 実機用安全制限値は未設定。
- Record本体は変更していない。
- CSV仕様は変更していない。
- 実機試験は実施していない。
- Release版の検証は提供直前まで保留する。

## 8. 検証上の制約・残課題

- 非有限座標はCSV読み込み段階で拒否されるため、RAW座標検査単独の異常系は既存単体試験で確認する。
- リサンプリング失敗の統合試験は未検証となった。既存のリサンプリング単体試験は維持している。
- P06～P11の具体的な拒否理由は自動判定せず、ログを確認した。
- RAWとリサンプリング後の距離上限値の共通化については未確定。
- リサンプリング後の安全検査は未接続。
- 全安全検査合格時の状態遷移は未実装。
- 差分全文のレビューは実施していない。

## 9. Git管理

実装コミット：

cf607de Integrate RAW safety validation into Replay preparation

- 変更ファイル数：8
- 追加：178行
- 削除：7行
- git diff --check：問題なし

既存のrecord.csvの変更および作業対象外の未追跡ファイルは保持した。

## 10. 次回作業

段階5 P2 Step 3として、リサンプリング後の安全検査をprepareReplayData()へ接続する。

その後、全安全検査合格時のReplayDataValidatedの状態遷移を実装・検証する。

実機Replayの許可は引き続き禁止する。
