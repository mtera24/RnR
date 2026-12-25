# I605：力覚無効状態での実機初期化試験

## 1. 基本情報

- 実施日：2026年12月25日
- 基準コミット：88b7fd1
- 使用機器：USB接続Touch
- ビルド構成：Debug/x64
- 試験結果：PASS

## 2. 試験範囲の限定

既存の実機試験CLIは、初期化成功後にコールバック登録とスケジューラ開始へ進む。

I605単独試験を実施するため、ユーザー承認の下でrunReplayDeviceTest()に一時的な早期終了分岐を追加した。

- INITIALIZATION_TEST_ONLY = true
- 既存の初期化・力覚状態確認・解放関数を再利用。
- コールバック登録なし。
- スケジューラ開始なし。
- I606以降の試験は実施しない。

## 3. 実施前確認

- ENABLE_REPLAY = false
- ReplayReady初期値 = false
- REPLAY_SAFETY_LIMITSは未設定。
- Debug/x64ビルド成功。
- git diff --check正常。
- ソース変更はI605専用分岐に限定。
- 最新実行ファイルであることをタイムスタンプで確認。
- 実機側の安全条件確認とユーザーの明示的な実施承認を取得。

実行ファイルのSHA-256：

```text
1d837000b9095e05bab8755c3bd08da7019c7d35e7b99038f95d1079772fc796
```

## 4. 実行コマンド

```bash
./x64/Debug/RnR.exe --test-replay-device --lang en --verbose
```

## 5. 実機試験結果

```text
Calibration styles:
  INKWELL
Calibration status: OK
Device is already calibrated.
I605: Device initialization succeeded.
I605: Force output was confirmed disabled before calibration.
I605: Force output remains disabled after calibration.
I605: Device released successfully.
I605: PASS
Exit code: 0
```

- デバイス初期化：成功。
- キャリブレーション前後の力覚無効状態：SDKによる確認成功。
- 意図しない力覚出力：操作者による観察ではなし。
- キャリブレーション状態：OK。
- デバイス解放：SDKエラーなし。
- 終了コード：0。

## 6. 判定

I605：合格。

## 7. 未検証事項

- INKWELL方式による新規キャリブレーション操作。
- スケジューラ未開始状態での新規キャリブレーションの成否。
- SDK異常時の解放処理と復帰時間。
- I606以降の実機動作。

今回はキャリブレーション済みであったため、新規キャリブレーション操作の成功は確認していない。

## 8. 今後の方針

- INITIALIZATION_TEST_ONLY = trueを維持する。
- I606への移行は司令塔の指示を待つ。
- 本番Replay禁止状態を維持する。
- 具体的な問題が確認されない限り、追加の安全機構は実装しない。
