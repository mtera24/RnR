# I609・I610：既存実機試験証拠による正式判定

## 1. 基本情報

- 日付：2026-12-28
- 本日第4回作業
- 開始時刻：11:21:14
- 基準コミット：a4d6072
- オフライン判定作業
- Touch実機接続なし
- ソース変更なし

## 2. 参照資料

合格条件：

- 20261223_replay_force_disabled_connection_design.md
  第9節、第12節、第13節

既存実機試験証拠：

- 20261228_replay_device_playing_test.md
- 20261228_replay_device_guiding_arrival_retest.md
- 20261228_replay_device_inkwell_test.md

終了処理の設計・実装記録：

- 20261224_replay_device_shutdown_design.md
- 20261225_replay_device_monitoring_loop.md

現行RnR.cpp：

- ReplayStateManagement
- updateIntegrationMainControl
- updateIntegrationServoControl
- replayDeviceTestCallback
- releaseReplayDeviceTest
- runReplayDeviceTest

## 3. 判定方針

承認済み設計の試験項目・停止処理・完了条件から
条件別判定項目を整理した。

合格条件の追加・緩和は行わない。

既存実機試験証拠と現行ソースを照合し、
直接観測と間接確認を区別する。

既存証拠で条件を満たす場合は再試験しない。

## 4. 試験証拠の同一性

3件の実機試験で使用した実行ファイルの
SHA-256は一致している。

58ed8b93c0d07799897b512d2367f3cc2c37df2885061c3fadbcab39c39c96ac

I607再試験時の基準コミット745e39fから
現行a4d6072までRnR.cppの差分なし。

作業ツリーのRnR.cppにも差分なし。

## 5. I609の直接観測結果

I608実機試験記録を採用する。

- GuidingからPlayingへ遷移。
- 再生経過時間と目標位置の増加を確認。
- 最終観測経過時間922ms。
- 目標X座標46.1mmは期待値と一致。
- Qキー停止ではなく正常再生終了。
- Stopped状態を確認。
- 正常終了メッセージを確認。
- 終了コード0。
- 意図しない力覚出力なし。
- Touch物理的切断完了。

990ms到達時の内部状態は直接記録していない。

現行ソースの正常再生終了条件と
試験時の操作・終了結果から、
軌道終端到達による終了と判断する。

## 6. I610の直接観測結果

I607再試験とInkwell収納追加検証を採用する。

I607再試験：

- 開始位置到達後もGuidingを維持。
- Gキーによる再生許可なし。
- 再生経過時間0ms。
- Qキーによる停止。
- Stopped状態を確認。
- 正常終了メッセージを確認。
- 終了コード0。
- 意図しない力覚出力なし。

Inkwell収納追加検証：

- Inkwell収納後もGuidingを維持。
- 再生経過時間0ms。
- 再生許可なし。
- Qキーによる停止。
- Stopped状態を確認。
- 正常終了メッセージを確認。
- 終了コード0。
- 意図しない力覚出力なし。

両試験ともTouch物理的切断完了。

## 7. 正常終了コードの成立条件

runReplayDeviceTestの正常終了条件：

- state.canModifyData() == true
- callbackCompleted == true
- faultDetected == false
- mainStatus.servoTimedOut == false
- cleanupSucceeded == true

上記を満たさない場合は正常終了しない。

### 軌道参照終了

サーボ側停止処理では目標位置を無効化し、
補間区間・再生時間管理情報を初期化する。

軌道ポインタをnullptrとし、
参照セッション番号を0とする。

セッションを恒久的に終了扱いとしてから、
tryNotifyReleasedで参照終了を通知する。

### データ凍結解除

tryReleaseDataは公開セッション番号と
参照終了通知の一致を確認する。

一致した場合にのみUnpublishedへ移行する。

canModifyDataはUnpublishedを判定する。

### コールバック終了

サーボ側停止処理はfalseを返し、
専用コールバックはHD_CALLBACK_DONEを返す。

メイン側はhdWaitForCompletionの
HD_WAIT_CHECK_STATUSで終了を確認する。

### SDK終了処理

releaseReplayDeviceTestは以下を実行する。

- スケジューラ停止。
- 必要な場合のみコールバック登録解除。
- デバイス解放。
- 各処理のSDKエラー確認。

終了確認済みコールバックの登録解除は不要。

SDK終了処理に失敗した場合、
cleanupSucceededはfalseとなる。

### 正常再生終了

Playing中に再生経過時間が軌道終端時刻へ
到達すると、停止・異常の有無を再確認し、
tryEnterStoppingByCompletionを呼び出す。

### 利用者停止

Qキー入力でuserRequestedStopをtrueとする。

updateIntegrationMainControlが停止要求を発行し、
サーボ側のtryEnterStoppingByRequestにより
GuidingからStoppingへ移行できる。

停止要求は再生許可より優先する。

## 8. 条件別正式判定

| 合格条件 | I609 | I610 | 確認方法 |
|---|---|---|---|
| 正常再生終了 | PASS | 対象外 | 実機観測・ソース |
| Guiding中のQキー停止 | 対象外 | PASS | 実機操作・ソース |
| 軌道参照終了 | PASS | PASS | 間接確認 |
| 参照終了通知 | PASS | PASS | 間接確認 |
| データ凍結解除 | PASS | PASS | 間接確認 |
| コールバック終了 | PASS | PASS | 間接確認 |
| スケジューラ停止 | PASS | PASS | 間接確認 |
| 必要な登録解除 | PASS | PASS | 終了確認済みのため不要 |
| デバイス解放 | PASS | PASS | 間接確認 |
| 意図しない力覚出力なし | PASS | PASS | 実機観測・ソース |

間接確認は現行ソースの正常終了条件と
既存実機試験の終了コード0を根拠とする。

SDK内部状態の直接観測ではない。

## 9. 未確認事項

- 停止応答時間の実測値。
- SDK終了処理の個別成功ログ。
- 厳密な時間精度・更新周期。
- SDK異常時の厳密なスレッド終了保証。
- 12月25日のInkwell収納時の異常終了原因。

停止応答期限200msの判定は実装されているが、
実測応答時間が200ms以内であったとは断定しない。

生存監視異常の検出がなかったことは
正常終了条件から確認できる。

厳密なリアルタイム性能測定は承認済み設計の
対象外であり、新規合格条件としない。

既存の未確認事項は引き続き保持する。

## 10. 正式判定結果

- I609：PASS。
- I610：PASS。
- 合格判定に必要な試験証拠の不足なし。
- 追加実機試験不要。
- 追加実装不要。
- ユーザーによる判定承認済み。

I6累積進捗：10/11項目合格。

残存試験：I611。

## 11. ソース・回帰試験

- ソース変更なし。
- 再ビルドなし。
- Touch実機接続なし。
- CLI試験31/31の結果を再利用。
- 統合試験143/143の結果を再利用。
- 共通回帰試験79/79の結果を再利用。
- 新規学習課題なし。

## 12. 次回作業候補

I611：Playing中の停止要求。

I611への移行は司令塔の判断を待つ。

本番Replayおよび力覚有効実機試験は
引き続き禁止する。
