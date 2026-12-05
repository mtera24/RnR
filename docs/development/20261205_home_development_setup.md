# RnR 自宅開発環境の構築・検証記録

## 1. 実施日

2026-12-05

## 2. 目的

大学と自宅の両方でRnRの開発を継続できる環境を構築する。

Touchを接続せずにビルドおよび単体試験を実施し、
開発環境の冗長性を確保する。

共通の環境構築手順は SETUP_DEVELOPMENT.md を参照する。

## 3. 使用PC

- HP Laptop 17s-cu2xxx
- CPU: Intel Core i7-1255U
- メモリ: 15.7 GB（認識容量）
- OS: Windows 11 Home 25H2
- OS Build: 26200

## 4. 開発環境

- Git for Windows 2.46.0.windows.1
- Git Credential Manager 2.5.1
- Visual Studio Community 2022 Version 17.14.45
- C++によるデスクトップ開発
- MSVC v142: 14.29.30133
- MSVC v143: 14.44.35207
- Windows SDK Include: 10.0.26100.0
- OpenHaptics SDK 3.5.0
- Touch Device Driver 2023.10.11

RnRのPlatform Toolsetはv142のまま維持した。

## 5. OpenHaptics設定

インストール先およびユーザー環境変数：

    OH_SDK_BASE=C:\OpenHaptics\Developer\3.5.0

以下のファイルの存在を確認した。

- hd.h
- hduVector.h
- x64 Debug用 hd.lib, hdu.lib
- x64 Release用 hd.lib, hdu.lib

Touch実機の接続・設定は行っていない。

## 6. Gitリポジトリ

- Remote: https://github.com/mtera24/RnR.git
- Branch: main
- 検証対象コミット: 795870e

大学と同じローカルディレクトリを使用した。

    C:\dev\RnR\Guide_n_Record_v2_2

GitHubへの認証、clone、コミットの一致を確認した。
自宅PCからのコミットおよびPushにも成功した（4435122）。

## 7. ビルド

Git Bashから以下のコマンドでビルドした。

```bash
export OH_SDK_BASE='C:\OpenHaptics\Developer\3.5.0'

MSBUILD="/c/Program Files/Microsoft Visual Studio/2022/Community/MSBuild/Current/Bin/MSBuild.exe"

MSYS2_ARG_CONV_EXCL='*' "$MSBUILD" RnR.sln \
    -t:Build \
    -p:Configuration=Debug \
    -p:Platform=x64 \
    -m -nologo -verbosity:minimal
```

結果：

- Debug / x64: 成功
- 終了コード: 0
- 生成ファイル: x64/Debug/RnR.exe
- ファイルサイズ: 341504 bytes

既知のビルド警告が表示されたが、
環境構築に伴うソースコードの変更は行っていない。

## 8. Touch未接続での試験

7種類すべての試験モードについて動作を確認した。

| 試験オプション | 結果 |
|---|---|
| --test-csv | PASS |
| --test-resample | PASS |
| --test-write-csv | PASS |
| --test-write-csv-unit | 22件PASS |
| --test-save-resampled-csv | PASS |
| --test-csv-input-guard | 6件PASS |
| --test-save-recorded-csv | 13件PASS |

すべて終了コード0で終了した。

ファイル指定を伴う試験では以下を使用した。

- tests/csv/valid_required_only.csv
- tests/resample/linear_position.csv

試験終了後、Git作業ツリーに変更がないことを確認した。

## 9. Git Bashでの出力取得

UTF-8の出力を画面表示すると同時に、
Windowsのクリップボードへコピーする。

```bash
command 2>&1 | tee /dev/tty |
    iconv -f UTF-8 -t UTF-16LE | clip.exe
```

RnR.cppの文字コードはCP932として変換できることを
確認した。

ソースコードを取得する場合は以下を使用する。

```bash
iconv -f CP932 -t UTF-8 RnR.cpp |
    tee /dev/tty |
    iconv -f UTF-8 -t UTF-16LE |
    clip.exe
```

ソースファイル自体の文字コードは変更しない。

## 10. 運用方針

現在、大学でもTouch実機の電源を切った状態で
開発および単体試験を進めている。

自宅でも同様の開発作業を実施できる。

- 大学・自宅間のソースコード共有にはGitHubを使用する。
- 実機を必要としない開発は両方のPCで実施可能とする。
- Touchを使用した実機検証は大学で実施する。
- 開発環境の差異によるソースコード変更は極力避ける。

## 11. 未検証事項

- Release / x64ビルド
- 全試験ケースを対象とした回帰試験
- Touch実機を使用した動作確認

## 12. 結論

自宅PCにRnRの開発環境を構築し、
Debug / x64ビルドおよび全7種類の試験モードの
動作確認に成功した。

現在進行中のTouch非接続での開発について、
大学の開発PCを代替できる環境を確保した。
