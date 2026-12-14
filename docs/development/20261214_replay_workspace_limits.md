# Replay安全可動範囲の設定値検査実装

## 1. 開発情報

- 日付：2026年12月14日
- 開発段階：段階5 P2
- 設計コミット：7717d7b
- 実装コミット：e65d12a
- 変更対象：RnR.cpp
- 変更規模：63行追加、8行削除

## 2. 実装内容

- ReplayWorkspace構造体を追加した。
- ReplaySafetyLimitsにstd::optional<ReplayWorkspace>を追加した。
- validateReplayWorkspaceLimits()を追加した。
- validateReplaySafetyLimits()に可動範囲の必須検査を追加した。
- 既存の試験用安全制限値6か所を修正した。

可動範囲の設定値検査では以下を拒否する。

- workspace未設定。
- 上下限にNaNまたは無限大を含む。
- 各軸の最小値が最大値以上。

## 3. 試験専用設定

TEST_REPLAY_WORKSPACEを追加した。

| 軸 | 最小値 | 最大値 |
|---|---:|---:|
| X | -100 | 200 |
| Y | -150 | 250 |
| Z | -200 | 300 |

単位はmm。

原点に対して非対称な仮想直方体であり、実機の物理的な可動範囲を表すものではない。

## 4. ビルド・検証

- Debug / x64で3回ビルドし、すべて成功。
- 最終ビルド時間：1.869秒。
- 既存回帰試験：41/41コマンド合格。
- 既存警告D9035、LNK4099は残存。
- git diff --check：異常なし。
- 差分全文の再レビューは未実施。
- 可動範囲設定値の専用単体試験は未実施。

## 5. 安全状態

- ENABLE_REPLAY = falseを維持。
- ReplayReadyの有効化なし。
- 実機用安全制限値は未設定。
- Record機能の変更なし。
- CSV仕様の変更なし。
- 実機Replay試験なし。
- Release版は開発方針に従い未検証。

## 6. Git管理

- 設計記録：7717d7b。
- 中間実装：e65d12a。
- 両コミットともGitHubへのpush完了。
- 中間実装コミット時点の同期状態：0/0。

## 7. 次回作業

1. 可動範囲設定値の専用単体試験を追加する。
2. isPositionInReplayWorkspace()を実装する。
3. validateReplayWorkspace()を実装する。
4. 基本単体試験とCLIを追加する。
5. 回帰試験を実施する。

今回は設定値の形式的な妥当性検査まで完了した。

実際の座標の包含検査、物理的な安全性の確認、prepareReplayData()への統合は未完了である。
