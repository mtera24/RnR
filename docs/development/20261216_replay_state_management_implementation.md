# Replay状態管理機構の初期実装

## 1. 作業日

2026年12月16日

## 2. 開発段階

段階6 P3：Replay状態管理機構の初期実装。

## 3. 参照設計書

- 20261216_replay_thread_sharing_design.md
- 20261216_replay_state_and_data_lifetime_design.md

## 4. 実装内容

### 状態管理用列挙型

- ReplayDataLifetime
  - Unpublished
  - Published
  - Quarantined
- ReplayProgress
  - Idle
  - Guiding
  - Playing
  - Stopping
  - Stopped
  - Fault

### 状態管理用構造体

ReplayStateManagementを追加した。

メインスレッド専用変数：

- dataLifetime

メインスレッドが書き込むatomic変数：

- publishedSession
- startSession
- playSession
- stopSession

サーボスレッドが書き込むatomic変数：

- releasedSession
- progress

atomic操作にはmemory_order_seq_cstを使用する方針とする。

### データ変更可否判定

canModifyData()を追加した。

- Unpublished：変更可能。
- Published：変更不可。
- Quarantined：変更不可。

メインスレッド専用の判定関数とする。

現段階では既存のデータ変更処理には接続していない。

## 5. オフライン試験

既存のtestPrepareReplayData()に追加した。

- P13：状態管理機構の初期状態検証。
- P14：データ寿命3状態の変更可否判定。

P14では独立したローカル変数を使用し、
実機制御用の状態変数を変更しない。

## 6. 検証結果

- Debug / x64ビルド成功。
- 新規コンパイラ・リンカ警告なし。
- 既存警告D9035、LNK4099は残存。
- Replay準備処理統合試験：14/14合格。
- 既存回帰試験：79/79合格。
- git diff --check：合格。
- Releaseビルド：未実施。
- 実機Replay試験：未実施。

既存の回帰試験スクリプトをそのまま使用した。

## 7. 安全性に関する制約

- ENABLE_REPLAYはfalseのまま。
- ReplayReadyはfalseのまま。
- 実機用安全制限値は未設定。
- サーボコールバックには未接続。
- Replay軌道データの共有処理は未実装。
- Record処理・CSV処理は変更していない。
- データ変更禁止の強制処理は未実装。

## 8. コミット

e01de3b
Add Replay state definitions and initial state test

6abeaf6
Add Replay data modification guard and offline test

両コミットともPush済み。
ローカルとリモートの同期を確認済み。

既存の未コミットファイルは維持した。

## 9. 未実装・次回作業

- データ寿命の状態遷移処理。
- セッション番号による要求・応答管理。
- 不正な状態遷移の拒否。
- 参照終了確認とデータ変更許可の連携。
- Quarantinedへの遷移と解除条件。
- 状態遷移のオフライン試験。
- 一部インデントの整形。

次回も実機制御には接続せず、
状態遷移処理とオフライン試験を優先する。
