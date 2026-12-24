# I6：デバイス初期化と到達判定距離の設定

## 1. 基本情報

- 日付：2026-12-24
- 開発段階：段階6 I6
- 開発開始時コミット：22a8c59
- 開発環境：Visual Studio 2022 / Debug / x64
- SDK：OpenHaptics 3.5.0

## 2. SDK仕様調査

### 公式資料

OpenHaptics Toolkit Programmer's Guide

- p.84：デバイス初期化と力覚出力状態。
- p.89：キャリブレーションと力覚無効化。
- p.142：キャリブレーション時の安全上の注意。

OpenHaptics Toolkit API Reference Guide

- p.3：hdDisable。
- p.8：hdInitDevice、hdIsEnabled。
- p.12：キャリブレーション関連API。
- p.66：HD_FORCE_OUTPUT。

公式サンプル：

examples/HD/console/ServoLoopRate/src/ServoLoopRate.cpp

スケジューラ開始前にメイン側で
hdDisable(HD_FORCE_OUTPUT)を実行する使用例を確認した。

### 既存実装

Recordではスケジューラ開始前の力覚無効化と
無効状態確認を実装済みである。
2026-12-07の実機試験で基本動作を確認している。

ただし、今回採用するキャリブレーション前の
力覚無効化手順そのものは実機未検証である。

## 3. 到達判定距離

以下の定数を導入した。

- INTEGRATION_ARRIVAL_DISTANCE_MM = 0.1
- DEVICE_TEST_ARRIVAL_DISTANCE_MM = 10.0

メイン側・サーボ側の統合制御関数に
到達許容距離を引数として追加した。

既定引数は0.1mmとし、既存試験の条件を維持した。
I6専用コールバックには10mmを明示的に指定した。

今後実装するI6メイン側処理にも同じ定数を指定する。

10mmは力覚無効実機接続試験専用の設定であり、
本番Replayの安全制限値ではない。

## 4. 追加試験

- I6-ARR-A：メイン側10.1mmで再生許可拒否。
- I6-ARR-B：メイン側10.0mmで再生許可。
- I6-ARR-C：サーボ側10.1mmでPlaying遷移拒否。
- I6-ARR-D：サーボ側10.0mmでPlaying遷移許可。

全4項目成功。

## 5. デバイス初期化関数

initializeReplayDeviceTest()を追加した。

処理順序：

1. hdInitDevice。
2. 初期化結果確認。
3. hdDisable(HD_FORCE_OUTPUT)。
4. hdIsEnabledによる力覚無効状態確認。
5. 既存initDemoによるキャリブレーション。
6. 成功時にデバイスハンドルを返す。

力覚無効化・状態確認・キャリブレーションの
失敗時はhdDisableDeviceを実行し、
HD_INVALID_HANDLEを返す。

初期化関数は定義のみであり、未呼び出しである。
エラーメッセージは暫定的に英語とした。

## 6. 試験結果

- Debug/x64ビルド：5/5成功。
- 統合試験：143/143成功。
- 回帰試験：79/79成功。
- I6 CLI試験：31/31成功。
- git diff --check：正常。

CLI試験では各実行の終了コード1を期待し、
全31項目で期待結果と一致した。

## 7. 安全状態

- ENABLE_REPLAY = falseを維持。
- REPLAY_SAFETY_LIMITSは未設定。
- Touch実機接続・初期化・コールバック登録は未実施。
- スケジューラ開始・力覚出力は未実施。
- Record・CSV処理は変更していない。
- I6 CLIの未実装終了処理を維持した。

## 8. 未確認事項・残課題

- キャリブレーション前の力覚無効化手順の実機確認。
- スケジューラ未開始状態でのInkwellキャリブレーション。
- スケジューラ開始直前の力覚無効状態の最終確認。
- 異常時のコールバック終了保証。
- 軌道参照終了が確認できない場合のプロセス終了処理。
- I6メイン側処理への初期化関数の接続。
- I6メイン側処理への10mm設定の適用。

異常終了時の参照寿命に関するSDK仕様調査は
今回完了していない。

## 9. 学習課題

C++・ソフトウェア試験の学習TASKで復習する。

- constexprの意味。
- constとconstexprの違い。
- static constexprの意味。
- 定数を既定引数として使用する方法。

## 10. 次の作業

異常終了時の処理方針を確認した上で、
I6専用のメイン側接続処理を進める。

既存の安全制御機構を再利用し、
具体的な必要性のない追加実装は行わない。
