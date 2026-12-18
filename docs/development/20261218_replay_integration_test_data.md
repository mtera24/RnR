# 段階6 P3 I2：固定試験データ準備・寿命管理

## 1. 基本情報

- 日付：2026年12月18日
- 開発段階：段階6 P3 I2
- 基準コミット：5e3a254
- 実装コミット：544ece7
- 開発環境：Debug/x64

## 2. 目的

Replay制御経路の統合試験に使用する固定試験データを生成・検査し、既存のデータ寿命管理機構に接続する。

通常Replayとは独立したオフライン試験として実装する。

## 3. 固定試験データ

MotionSample型の3サンプルで構成する。

| 時刻（ms） | X（mm） | Y（mm） | Z（mm） |
|---:|---:|---:|---:|
| 0 | 0.0 | 0.0 | 0.0 |
| 10 | 0.5 | 0.0 | 0.0 |
| 20 | 1.0 | 0.0 | 0.0 |

- 軌道：X軸方向の等速直線運動。
- サンプル間隔：10 ms。
- 総時間：20 ms。
- 隣接点間距離：0.5 mm。
- 移動速度：50 mm/s。
- サンプル間速度から算出される加速度：0 mm/s²。
- ジンバル角：全軸0。
- ボタン状態：0。
- 音声周波数・振幅：0。
- 外部CSVへの依存なし。

少数のサンプルで時刻・座標・速度・加速度の検査が可能な軌道を選定した。

## 4. 試験専用安全制限値

既存オフライン試験と同じ仮想安全制限値を使用する。

| 項目 | 設定値 |
|---|---:|
| 最大サンプル数 | 100 |
| 最大総時間 | 1000 ms |
| 最大RAWサンプル間隔 | 10 ms |
| 最大隣接点間距離 | 5.0 mm |
| 最大速度 | 100.0 mm/s |
| 最大加速度 | 1000.0 mm/s² |

安全可動範囲にはTEST_REPLAY_WORKSPACEを使用する。

これらは試験専用の仮想値であり、実機の安全性を保証する値ではない。

## 5. 固定試験データ準備関数

RnR.cppのmain()直前にprepareIntegrationTestData()を追加した。

引数：

- const ReplayStateManagement& state
- std::vector<MotionSample>& data

処理手順：

1. canModifyData()による変更許可判定。
2. 一時vectorへの固定試験データ生成。
3. 既存安全検査関数による検査。
4. 全検査合格後のswapによるデータ更新。

変更禁止状態または検査不合格時はfalseを返す。

検査完了前に格納済みデータを変更しない。

本関数はメインスレッド専用とする。

## 6. 再利用した安全検査関数

- validateReplaySafetyLimits()
- validateRawReplayTiming()
- validateResampledReplayTiming()
- validateReplayAudio()
- validateReplayPositions()
- validateReplayWorkspace()
- validateReplayStepDistance()
- validateReplaySpeed()
- validateReplayAcceleration()

固定データを直接生成するため、CSV読み込みおよびリサンプリング処理は使用しない。

RAW時刻検査とリサンプリング後時刻検査の双方を実施する。

## 7. データ寿命管理との接続

既存のReplayStateManagementを使用する。

統合試験専用モード内にローカル変数として以下を確保する。

- testState
- testData

通常Replay用のグローバルデータとは分離する。

既存APIによる寿命管理を行う。

- canModifyData()
- tryPublishData()
- tryRequestStop()
- tryQuarantineData()
- tryEnterStoppingByRequest()
- tryNotifyReleased()
- tryReleaseData()

PublishedおよびQuarantined状態では、prepareIntegrationTestData()による実際のvector更新を拒否する。

隔離前には停止要求を発行する。

参照終了通知だけでは凍結を解除しない。メイン側のtryReleaseData()成功後に変更を許可する。

新たな状態管理機構は追加していない。

## 8. オフライン試験

実行方法：

`RnR.exe --test-replay-integration`

| 試験番号 | 検証内容 | 結果 |
|---|---|---|
| I201 | 固定試験データ生成・検査 | PASS |
| I202 | データ公開・凍結 | PASS |
| I203 | 公開中のデータ変更拒否 | PASS |
| I204 | 参照終了通知前の凍結解除拒否 | PASS |
| I205 | 停止要求・データ隔離 | PASS |
| I206 | 隔離中のデータ変更拒否 | PASS |
| I207 | 未確認の参照終了通知・凍結解除拒否 | PASS |
| I208 | 正当な参照終了通知後の凍結解除 | PASS |
| I209 | 凍結解除後のデータ更新 | PASS |

合計：9件成功、0件失敗。

終了コード：0。

## 9. データ保持の確認

公開中および隔離中の変更拒否試験では、以下を確認した。

- データ準備関数がfalseを返す。
- vectorの格納アドレスが変化しない。
- equalMotionData()による全サンプル比較が一致する。

凍結解除後はデータ準備関数が成功し、固定試験データを再生成できることを確認した。

## 10. ビルド・回帰試験

- Debug/x64ビルド：成功。
- I2専用試験：9/9 PASS。
- 共通回帰試験：79/79 PASS。
- Git差分チェック：正常。

既存のビルド警告：

- D9035：Gmオプション。
- LNK4099：HDU.pdb未検出。

## 11. 安全状態

以下の状態を維持した。

- ENABLE_REPLAY = false。
- ReplayReady = false。
- 実機用安全制限値は未設定。
- 通常Replayの検査済みフラグを変更しない。
- Touch初期化なし。
- サーボコールバック登録なし。
- 力覚出力なし。
- Record処理への変更なし。

## 12. Git管理

コミット：

544ece7 Implement fixed Replay integration test data and lifetime tests

変更対象：RnR.cppのみ。

- 165行追加。
- 7行削除。
- GitHubへのpush完了。
- 同期状態：0 / 0。
- 既存作業ファイルを保持。

## 13. 検証範囲と残課題

今回の参照終了通知は単一スレッド上で模擬した。

実際のサーボスレッドにおける参照終了・再参照禁止・スレッド間共有の保証は未検証である。

変更防止の対象は試験専用データ準備関数であり、通常Replayの既存更新経路は変更していない。

新規試験の共通回帰試験スクリプトへの組み込みはI5までに行う。

実機試験およびReleaseビルドは実施していない。

## 14. 次工程

段階6 P3 I3：メイン側制御経路。

- 開始・停止要求の接続。
- Watchdogの接続。
- 異常通知の取得。
- 参照終了通知の確認。
- 停止要求から隔離への遷移。
- オフライン検証。

引き続き実機接続および力覚出力は行わない。
