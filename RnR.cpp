// Guide and Record Version 2.2
// 2023.07.10
// by M.Teranishi
// Change log :
// flexible recording time limit. 
/*****************************************************************************

Copyright (c) 2004 SensAble Technologies, Inc. All rights reserved.

OpenHaptics(TM) toolkit. The material embodied in this software and use of
this software is subject to the terms and conditions of the clickthrough
Development License Agreement.

For questions, comments or bug reports, go to forums at: 
    http://dsc.sensable.com

Module Name:

  CommandJointTorque.cpp
  

Description: 

  This example demonstrates commanding joint torques to the Phantom device. 
*******************************************************************************/
#ifdef  _WIN64
#pragma warning (disable:4996)
#endif

#include <stdio.h>
#include <stdlib.h>
#include <cstdlib>
#include <assert.h>
#include <string.h>

#include <vector>
#include <cstdint>
#include <new>
#include <optional>
#include <atomic>
#include <thread>

// CSVファイルの読み込み・文字列解析
#include <fstream>
#include <string>
#include <sstream>

#include <cmath>
#include <stdexcept>

#include <set>

#include <algorithm>

#include <iomanip>
#include <limits>
#include <locale>

#if defined(WIN32)
# include <windows.h>
# include <conio.h>
# include <mmsystem.h>  // Windows音声再生API
#pragma comment(lib, "winmm.lib")
#else
#include <time.h>
# include "conio.h"
# include <string.h>
#define FALSE 0
#define TRUE 1
#endif
#include <direct.h>

#include <HD/hd.h>
#include <HDU/hduError.h>
#include <HDU/hduVector.h>

// 運動・姿勢・操作状態・音出力情報を
// 共通の時刻で管理するための1サンプル分のデータ構造
struct MotionSample
{
    uint64_t time_ms = 0;
    double position[3] = {};
    double gimbalAngles[3] = {};
    uint32_t buttons = 0;
    double audio_freq_hz = 0.0;
    double audio_amplitude = 0.0;
};

// Replayで許容する安全可動範囲。
// Touchのデバイス座標系における軸平行直方体。
// 単位はmm。メーカー定義の可動範囲とは区別する。
struct ReplayWorkspace
{
    double minX_mm;
    double maxX_mm;
    double minY_mm;
    double maxY_mm;
    double minZ_mm;
    double maxZ_mm;
};

// Replay軌道データの事前安全性検査に使用する制限値。
// 未設定の項目はstd::nulloptで管理し、
// 安全性検査では未設定のままの使用を拒否する。
struct ReplaySafetyLimits
{
    std::optional<size_t> maxSampleCount;
    std::optional<uint64_t> maxDuration_ms;
    std::optional<uint64_t> maxRawInterval_ms;
    std::optional<double> maxStepDistance_mm;
    std::optional<double> maxSpeed_mm_s;
    std::optional<double> maxAcceleration_mm_s2;

    // 安全可動範囲。未設定時はReplayを許可しない。
    std::optional<ReplayWorkspace> workspace;
};

// 実機用の安全制限値。
// 設定根拠が確定するまでは全項目を未設定とする。
static const ReplaySafetyLimits REPLAY_SAFETY_LIMITS{};

// Gravity Wellの力覚制御パラメータ。
// 未設定の項目はstd::nulloptで管理する。
struct GravityWellParameters
{
    // ばね定数 [N/mm]
    std::optional<double> stiffness_N_mm;

    // 力覚ベクトルの大きさの上限 [N]
    std::optional<double> maxForce_N;

    // 力覚ベクトルの変化率の上限 [N/s]
    std::optional<double> maxForceRate_N_s;
};

// 実機用の力覚制御パラメータ。
// 設定根拠が確定するまでは全項目を未設定とする。
static const GravityWellParameters GRAVITY_WELL_PARAMETERS{};

// 力覚制御パラメータの設定状態と数値の妥当性を検査する。
// 実機固有の安全制限値との適合性は別途確認する。
static bool validateGravityWellParameters(
    const GravityWellParameters& parameters)
{
    // 必須項目の未設定を拒否する。
    if (!parameters.stiffness_N_mm.has_value() ||
        !parameters.maxForce_N.has_value() ||
        !parameters.maxForceRate_N_s.has_value())
    {
        return false;
    }

    // すべての設定値に有限かつ正の値を要求する。
    return
        std::isfinite(*parameters.stiffness_N_mm) &&
        *parameters.stiffness_N_mm > 0.0 &&
        std::isfinite(*parameters.maxForce_N) &&
        *parameters.maxForce_N > 0.0 &&
        std::isfinite(*parameters.maxForceRate_N_s) &&
        *parameters.maxForceRate_N_s > 0.0;
}

// 現在位置と目標位置から上限制限済みのばね力を計算する。
// 位置の単位はmm、力覚の単位はNとする。
// 失敗時はゼロ力を返す。
// 入力位置と出力力覚には別々の配列を使用する。
static bool calculateGravityWellForce(
    const GravityWellParameters& parameters,
    const double(&currentPosition)[3],
    const double(&targetPosition)[3],
    double(&force)[3])
{
    // 失敗時に以前の力覚が残らないようにする。
    force[0] = force[1] = force[2] = 0.0;

    if (!validateGravityWellParameters(parameters))
    {
        return false;
    }

    double candidate[3] = {};

    for (int axis = 0; axis < 3; ++axis)
    {
        // 入力座標の妥当性を検査する。
        if (!std::isfinite(currentPosition[axis]) ||
            !std::isfinite(targetPosition[axis]))
        {
            return false;
        }

        // 変位とばね力を計算する。
        const double displacement =
            targetPosition[axis] - currentPosition[axis];

        candidate[axis] =
            *parameters.stiffness_N_mm * displacement;

        if (!std::isfinite(displacement) ||
            !std::isfinite(candidate[axis]))
        {
            return false;
        }
    }

    // 力覚ベクトルの大きさを求める。
    const double magnitude = std::hypot(
        candidate[0], candidate[1], candidate[2]);

    if (!std::isfinite(magnitude))
    {
        return false;
    }

    // 上限を超える場合は方向を維持して縮小する。
    if (magnitude > *parameters.maxForce_N)
    {
        const double scale =
            *parameters.maxForce_N / magnitude;

        for (int axis = 0; axis < 3; ++axis)
        {
            candidate[axis] *= scale;
        }
    }

    // 正常な計算結果のみ出力へ反映する。
    for (int axis = 0; axis < 3; ++axis)
    {
        force[axis] = candidate[axis];
    }

    return true;
}

// 通常出力時の力覚ベクトルの変化量を制限する。
// 前回力覚と目標力覚は上限制限済みとする。
// 力覚の単位はN、経過時間の単位は秒とする。
// 失敗時はゼロ力を返す。
// 入力力覚と出力力覚には別々の配列を使用する。
static bool limitGravityWellForceRate(
    const GravityWellParameters& parameters,
    const double(&previousForce)[3],
    const double(&targetForce)[3],
    double elapsedTime_s,
    double(&force)[3])
{
    force[0] = force[1] = force[2] = 0.0;

    // 設定値と経過時間の妥当性を検査する。
    if (!validateGravityWellParameters(parameters) ||
        !std::isfinite(elapsedTime_s) ||
        elapsedTime_s < 0.0)
    {
        return false;
    }

    // 経過時間から許容変化量を求める。
    const double maxChange =
        *parameters.maxForceRate_N_s * elapsedTime_s;

    if (!std::isfinite(maxChange))
    {
        return false;
    }

    double difference[3] = {};

    for (int axis = 0; axis < 3; ++axis)
    {
        // 入力力覚の妥当性を検査する。
        if (!std::isfinite(previousForce[axis]) ||
            !std::isfinite(targetForce[axis]))
        {
            return false;
        }

        difference[axis] =
            targetForce[axis] - previousForce[axis];

        if (!std::isfinite(difference[axis]))
        {
            return false;
        }
    }

    // 力覚ベクトル全体の変化量を求める。
    const double magnitude = std::hypot(
        difference[0], difference[1], difference[2]);

    if (!std::isfinite(magnitude))
    {
        return false;
    }

    double candidate[3] = {};

    if (magnitude > maxChange)
    {
        // 許容変化量を超える場合は差分を縮小する。
        const double scale = maxChange / magnitude;

        for (int axis = 0; axis < 3; ++axis)
        {
            candidate[axis] =
                previousForce[axis] +
                difference[axis] * scale;
        }
    }
    else
    {
        // 許容変化量以内なら目標力覚をそのまま採用する。
        for (int axis = 0; axis < 3; ++axis)
        {
            candidate[axis] = targetForce[axis];
        }
    }

    // 計算結果の妥当性を検査する。
    for (int axis = 0; axis < 3; ++axis)
    {
        if (!std::isfinite(candidate[axis]))
        {
            return false;
        }
    }

    // 正常な計算結果のみ出力へ反映する。
    for (int axis = 0; axis < 3; ++axis)
    {
        force[axis] = candidate[axis];
    }

    return true;
}

// オフライン単体試験専用の仮想安全可動範囲。
// 実機の可動範囲を表すものではない。
// 原点に対して非対称な直方体とする。
static constexpr ReplayWorkspace TEST_REPLAY_WORKSPACE{
    -100.0, 200.0,
    -150.0, 250.0,
    -200.0, 300.0
};

// Recordによって取得した実測データ
static std::vector<MotionSample> recordedData;

// CSVから読み込んだ未加工の運動データ
static std::vector<MotionSample> rawData;

// 安全性検査および必要なリサンプリングを経て
// Replayに使用する運動データ
static std::vector<MotionSample> replayData;

// Replay状態管理（実機制御には未接続）。
enum class ReplayDataLifetime
{
    Unpublished,
    Published,
    Quarantined
};

enum class ReplayProgress
{
    Idle,
    Guiding,
    Playing,
    Stopping,
    Stopped,
    Fault
};

// Replayの異常種別。
// 具体的な異常判定条件は後続工程で確定する。
enum class ReplayFaultCode : uint32_t
{
    None = 0,
    Unspecified = 1,
    DeviceError = 2,
    MainHeartbeatLost = 3,
    SafetyViolation = 4
};

struct ReplayStateManagement
{
private:
    // 上位32ビット：セッション番号。
    // 下位32ビット：異常種別。
    // サーボスレッドのみが書き込む。
    // 最初の異常情報をプロセス終了まで保持する。
    std::atomic<uint64_t> faultNotification{ 0 };

public:
     // メインスレッド専用。
        ReplayDataLifetime dataLifetime =
        ReplayDataLifetime::Unpublished;

    // メインスレッドが書き込む。
    std::atomic<uint64_t> publishedSession{0};
    std::atomic<uint64_t> startSession{0};
    std::atomic<uint64_t> playSession{0};
    std::atomic<uint64_t> stopSession{0};

    // サーボスレッドが書き込む。
    std::atomic<uint64_t> releasedSession{0};
    std::atomic<ReplayProgress> progress{
    ReplayProgress::Idle
    };

    // 異常通知の有無を確認する。
// メイン・サーボ両スレッドから使用可能。
    bool hasFaultNotification() const
    {
        return faultNotification.load(
            std::memory_order_seq_cst) != 0;
    }

    // セッション番号と異常種別を一括取得する。
    // メインスレッド側での異常情報取得に使用する。
    bool getFaultNotification(
        uint64_t& session,
        ReplayFaultCode& code) const
    {
        const uint64_t notification =
            faultNotification.load(
                std::memory_order_seq_cst);

        session = notification >> 32;

        code = static_cast<ReplayFaultCode>(
            notification & 0xFFFFFFFFULL);

        return notification != 0;
    }

    // Replayデータの変更が許可されているかを判定する。
    // メインスレッド専用。
    bool canModifyData() const
    {
        return dataLifetime ==
            ReplayDataLifetime::Unpublished;
    }

    // 安全性検査に合格した未公開データを公開状態にする。
    // メインスレッド専用。
    bool tryPublishData(bool dataValidated)
    {
        if (!canModifyData() || !dataValidated)
        {
            return false;
        }

        // 現段階では1プロセスにつき1回の公開に限定する。
        if (publishedSession.load(std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        // データを凍結してからセッション番号を公開する。
        dataLifetime = ReplayDataLifetime::Published;
        publishedSession.store(1, std::memory_order_seq_cst);

        return true;
    }

    // 公開済みセッションの開始要求を発行する。
    // メインスレッド専用。
    bool tryRequestStart(uint64_t session, bool startPermitted)
    {
        if (dataLifetime != ReplayDataLifetime::Published ||
            !startPermitted || session == 0 ||
            hasFaultNotification())
        {
            return false;
        }

        // 公開セッション番号との一致を確認する。
        if (publishedSession.load(
            std::memory_order_seq_cst) != session)
        {
            return false;
        }

        // 停止要求済みのセッションは開始しない。
        if (stopSession.load(
            std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        // 参照終了通知済みのセッションは開始しない。
        if (releasedSession.load(
            std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        // 開始要求の重複発行を禁止する。
        if (startSession.load(
            std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        startSession.store(
            session, std::memory_order_seq_cst);

        return true;
    }

    // 利用者の明示的な許可に基づいて再生要求を発行する。
    // メインスレッド専用。
    bool tryRequestPlay(
        uint64_t session,
        bool userPermitted)
    {
        if (dataLifetime != ReplayDataLifetime::Published ||
            session == 0 ||
            !userPermitted ||
            hasFaultNotification())
        {
            return false;
        }

        if (publishedSession.load(
            std::memory_order_seq_cst) != session ||
            startSession.load(
                std::memory_order_seq_cst) != session ||
            progress.load(
                std::memory_order_seq_cst) != ReplayProgress::Guiding ||
            releasedSession.load(
                std::memory_order_seq_cst) != 0 ||
            playSession.load(
                std::memory_order_seq_cst) != 0 ||
            stopSession.load(
                std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        playSession.store(
            session, std::memory_order_seq_cst);

        return true;
    }

    // 公開済みセッションの停止要求を発行する。
    // メインスレッド専用。
    bool tryRequestStop(uint64_t session)
    {
        if (dataLifetime != ReplayDataLifetime::Published &&
            dataLifetime != ReplayDataLifetime::Quarantined)
        {
            return false;
        }

        if (session == 0 ||
            publishedSession.load(
                std::memory_order_seq_cst) != session)
        {
            return false;
        }

        // 該当セッションの参照終了確認後は停止要求を発行しない。
        // 不一致の参照終了通知は停止要求を妨げない。
        if (releasedSession.load(
            std::memory_order_seq_cst) == session)
        {
            return false;
        }

        // 停止要求済みの場合は重複発行しない。
        if (stopSession.load(
            std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        stopSession.store(
            session, std::memory_order_seq_cst);

        return true;
    }

    // 該当セッションの参照終了前に停止要求が存在するか判定する。
    // サーボスレッド側で使用する予定。
    bool hasPendingStopRequest(uint64_t session) const
    {
        return session != 0 &&
            publishedSession.load(
                std::memory_order_seq_cst) == session &&
            releasedSession.load(
                std::memory_order_seq_cst) != session &&
            stopSession.load(
                std::memory_order_seq_cst) == session;
    }

    // 該当セッションに受理可能な開始要求があるか判定する。
    // サーボスレッド側で使用する予定。
    bool hasPendingStartRequest(uint64_t session) const
    {
        if (session == 0 ||
            publishedSession.load(
                std::memory_order_seq_cst) != session ||
            releasedSession.load(
                std::memory_order_seq_cst) != 0 ||
            progress.load(
                std::memory_order_seq_cst) != ReplayProgress::Idle ||
            startSession.load(
                std::memory_order_seq_cst) != session)
        {
            return false;
        }

        // 異常通知と停止要求を開始要求より優先する。
        return !hasFaultNotification() &&
            stopSession.load(
                std::memory_order_seq_cst) == 0;
    }

    // 有効な開始要求を受理して誘導状態へ移行する。
    // サーボスレッド専用。
    bool tryEnterGuiding(uint64_t session)
    {
        if (!hasPendingStartRequest(session))
        {
            return false;
        }

        progress.store(
            ReplayProgress::Guiding,
            std::memory_order_seq_cst);

        return true;
    }

    // 停止要求を受理して停止処理状態へ移行する。
    // サーボスレッド専用。
    bool tryEnterStoppingByRequest(uint64_t session)
    {
        if (!hasPendingStopRequest(session))
        {
            return false;
        }

        const ReplayProgress current =
            progress.load(std::memory_order_seq_cst);

        if (current != ReplayProgress::Idle &&
            current != ReplayProgress::Guiding &&
            current != ReplayProgress::Playing)
        {
            return false;
        }

        progress.store(
            ReplayProgress::Stopping,
            std::memory_order_seq_cst);

        return true;
    }

    // 開始位置到達・再生許可・安全条件成立後に再生を開始する。
    // サーボスレッド専用。
    bool tryEnterPlaying(
        uint64_t session,
        bool startPositionReached,
        bool safetyConditionsSatisfied)
    {
        if (session == 0 ||
            !startPositionReached ||
            !safetyConditionsSatisfied)
        {
            return false;
        }

        if (publishedSession.load(
            std::memory_order_seq_cst) != session ||
            startSession.load(
                std::memory_order_seq_cst) != session ||
            playSession.load(
                std::memory_order_seq_cst) != session ||
            releasedSession.load(
                std::memory_order_seq_cst) != 0 ||
            progress.load(
                std::memory_order_seq_cst) != ReplayProgress::Guiding)
        {
            return false;
        }

        // 異常通知と停止要求を再生許可より優先する。
        if (hasFaultNotification() ||
            stopSession.load(
                std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        progress.store(
            ReplayProgress::Playing,
            std::memory_order_seq_cst);

        return true;
    }

    // 正常再生終了後に停止処理状態へ移行する。
    // サーボスレッド専用。
    bool tryEnterStoppingByCompletion(
        uint64_t session,
        bool playbackCompleted)
    {
        if (session == 0 ||
            !playbackCompleted ||
            publishedSession.load(
                std::memory_order_seq_cst) != session ||
            releasedSession.load(
                std::memory_order_seq_cst) != 0 ||
            progress.load(
                std::memory_order_seq_cst) != ReplayProgress::Playing)
        {
            return false;
        }

        progress.store(
            ReplayProgress::Stopping,
            std::memory_order_seq_cst);

        return true;
    }

    // 異常情報を通知し、異常状態へ移行する。
    // サーボスレッド専用。
    bool tryEnterFault(
        uint64_t session,
        bool faultDetected,
        ReplayFaultCode code = ReplayFaultCode::Unspecified)
    {
        if (session == 0 ||
            session > 0xFFFFFFFFULL ||
            !faultDetected ||
            publishedSession.load(
                std::memory_order_seq_cst) != session ||
            releasedSession.load(
                std::memory_order_seq_cst) == session)
        {
            return false;
        }

        // 未定義の異常種別を拒否する。
        if (code != ReplayFaultCode::Unspecified &&
            code != ReplayFaultCode::DeviceError &&
            code != ReplayFaultCode::MainHeartbeatLost &&
            code != ReplayFaultCode::SafetyViolation)
        {
            return false;
        }

        const ReplayProgress current =
            progress.load(std::memory_order_seq_cst);

        if (current != ReplayProgress::Idle &&
            current != ReplayProgress::Guiding &&
            current != ReplayProgress::Playing &&
            current != ReplayProgress::Stopping)
        {
            return false;
        }

        // 最初の異常情報だけを保持する。
        if (!hasFaultNotification())
        {
            const uint64_t notification =
                (session << 32) |
                static_cast<uint32_t>(code);

            faultNotification.store(
                notification,
                std::memory_order_seq_cst);
        }

        // 異常情報を公開してから異常状態へ移行する。
        progress.store(
            ReplayProgress::Fault,
            std::memory_order_seq_cst);

        return true;
    }

    // 異常検出後に停止処理状態へ移行する。
    // サーボスレッド専用。
    bool tryEnterStoppingFromFault(
        uint64_t session,
        bool stoppingPossible)
    {
        if (session == 0 ||
            !stoppingPossible ||
            publishedSession.load(
                std::memory_order_seq_cst) != session ||
            releasedSession.load(
                std::memory_order_seq_cst) == session ||
            progress.load(
                std::memory_order_seq_cst) != ReplayProgress::Fault)
        {
            return false;
        }

        progress.store(
            ReplayProgress::Stopping,
            std::memory_order_seq_cst);

        return true;
    }

    // 該当セッションの参照終了を通知する。
    // サーボスレッド専用。
    bool tryNotifyReleased(
        uint64_t session,
        bool referencesEndedAndSessionClosed)
    {
        if (session == 0 ||
            !referencesEndedAndSessionClosed)
        {
            return false;
        }

        // 公開セッション番号との一致を確認する。
        if (publishedSession.load(
            std::memory_order_seq_cst) != session)
        {
            return false;
        }

        // 通知の重複発行および上書きを禁止する。
        if (releasedSession.load(
            std::memory_order_seq_cst) != 0)
        {
            return false;
        }

        // 停止処理中のみ参照終了通知を許可する。
        if (progress.load(
            std::memory_order_seq_cst) != ReplayProgress::Stopping)
        {
            return false;
        }

        // 参照終了状態を確定してから通知する。
        progress.store(
            ReplayProgress::Stopped,
            std::memory_order_seq_cst);

        releasedSession.store(
            session, std::memory_order_seq_cst);

        return true;
    }

    // 該当セッションの参照終了を確認して凍結を解除する。
    // メインスレッド専用。
    bool tryReleaseData()
    {
        if (dataLifetime != ReplayDataLifetime::Published &&
            dataLifetime != ReplayDataLifetime::Quarantined)
        {
            return false;
        }

        const uint64_t published =
            publishedSession.load(std::memory_order_seq_cst);

        const uint64_t released =
            releasedSession.load(std::memory_order_seq_cst);

        if (published == 0 || published != released)
        {
            return false;
        }

        dataLifetime = ReplayDataLifetime::Unpublished;
        return true;
    }

    // 参照終了を確認できない公開済みデータを隔離する。
    // メインスレッド専用。
    bool tryQuarantineData()
    {
        if (dataLifetime != ReplayDataLifetime::Published)
        {
            return false;
        }

        dataLifetime = ReplayDataLifetime::Quarantined;
        return true;
    }
};

// すべてのatomic操作にmemory_order_seq_cstを使用する。
// 実機Replay制御への接続は行わない。
static ReplayStateManagement replayState;

// Replay用の運動状態スナップショット。
struct ReplayMotionSnapshot
{
    double currentPosition[3] = {};
    double targetPosition[3] = {};

    // 目標位置の有効性。
    bool targetValid = false;

    uint64_t elapsedTimeMs = 0;
    uint64_t sampleIndex = 0;
    uint64_t updatedAt = 0;
    uint64_t updateSequence = 0;

    bool valid = false;
};

// Replay専用の運動状態共有機構。
struct ReplayMotionSharing
{
    SRWLOCK lock = SRWLOCK_INIT;
    ReplayMotionSnapshot snapshot = {};

    // 運動状態を非待機で更新する。
    // サーボスレッド専用。
    bool tryWrite(const ReplayMotionSnapshot& source)
    {
        ReplayMotionSnapshot next = source;
        next.updatedAt = GetTickCount64();
        next.valid = true;

        // ロック取得に失敗した場合は更新を見送る。
        if (!TryAcquireSRWLockExclusive(&lock))
        {
            return false;
        }

        // 更新成功時のみ更新番号を進める。
        next.updateSequence = snapshot.updateSequence + 1;
        snapshot = next;

        ReleaseSRWLockExclusive(&lock);

        return true;
    }

    // 運動状態を非待機で取得する。
    // メインスレッド専用。
    bool tryRead(ReplayMotionSnapshot& destination)
    {
        // ロック取得に失敗した場合は取得を見送る。
        if (!TryAcquireSRWLockShared(&lock))
        {
            return false;
        }

        destination = snapshot;

        ReleaseSRWLockShared(&lock);

        return true;
    }
};

// 実機Replay制御にはまだ接続しない。
static ReplayMotionSharing replayMotionSharing;

// 生存監視の判定結果。
enum class ReplayHeartbeatStatus
{
    Inactive,
    Uninitialized,
    Alive,
    TimedOut
};

// Replay専用の双方向生存監視機構。
struct ReplayWatchdog
{
    // 未初期化状態を表す専用値。
    static constexpr uint64_t UNINITIALIZED =
        (std::numeric_limits<uint64_t>::max)();

    // メイン側が更新する生存通知時刻。
    std::atomic<uint64_t> mainHeartbeat{ UNINITIALIZED };

    // サーボ側が更新する生存通知時刻。
    std::atomic<uint64_t> servoHeartbeat{ UNINITIALIZED };

    // メイン側が設定する監視開始時刻。
    std::atomic<uint64_t> startedAt{ UNINITIALIZED };

    // メイン側が管理する監視有効状態。
    std::atomic<bool> monitoringActive{ false };

    // 監視を開始する。
    // メインスレッド専用。
    bool tryStartMonitoring(uint64_t now)
    {
        if (now == UNINITIALIZED ||
            startedAt.load(std::memory_order_seq_cst) != UNINITIALIZED)
        {
            return false;
        }

        startedAt.store(now, std::memory_order_seq_cst);

        monitoringActive.store(
            true, std::memory_order_seq_cst);

        return true;
    }

    // 監視を終了する。
    // メインスレッド専用。
    void stopMonitoring()
    {
        monitoringActive.store(
            false, std::memory_order_seq_cst);
    }

    // メイン側の生存通知を更新する。
    // メインスレッド専用。
    bool updateMainHeartbeat(uint64_t now)
    {
        if (!monitoringActive.load(std::memory_order_seq_cst) ||
            now == UNINITIALIZED)
        {
            return false;
        }

        mainHeartbeat.store(now, std::memory_order_seq_cst);

        return true;
    }

    // サーボ側の生存通知を更新する。
    // サーボスレッド専用。
    bool updateServoHeartbeat(uint64_t now)
    {
        if (!monitoringActive.load(std::memory_order_seq_cst) ||
            now == UNINITIALIZED)
        {
            return false;
        }

        servoHeartbeat.store(now, std::memory_order_seq_cst);

        return true;
    }

private:
    // 指定された生存通知の状態を判定する。
    ReplayHeartbeatStatus checkHeartbeat(
        const std::atomic<uint64_t>& heartbeat,
        uint64_t now,
        uint64_t timeoutMs) const
    {
        if (!monitoringActive.load(std::memory_order_seq_cst))
        {
            return ReplayHeartbeatStatus::Inactive;
        }

        const uint64_t lastHeartbeat =
            heartbeat.load(std::memory_order_seq_cst);

        const bool initialized =
            lastHeartbeat != UNINITIALIZED;

        // 未通知の場合は監視開始時刻を基準とする。
        const uint64_t referenceTime = initialized
            ? lastHeartbeat
            : startedAt.load(std::memory_order_seq_cst);

        // 時刻取得と生存通知更新の前後関係による
        // 符号なし整数の減算アンダーフローを防ぐ。
        const uint64_t elapsed = now >= referenceTime
            ? now - referenceTime
            : 0;

        if (elapsed >= timeoutMs)
        {
            return ReplayHeartbeatStatus::TimedOut;
        }

        return initialized
            ? ReplayHeartbeatStatus::Alive
            : ReplayHeartbeatStatus::Uninitialized;
    }

public:
    // メイン側の生存状態を判定する。
    // サーボスレッド専用。
    ReplayHeartbeatStatus checkMainHeartbeat(
        uint64_t now,
        uint64_t timeoutMs) const
    {
        return checkHeartbeat(
            mainHeartbeat, now, timeoutMs);
    }

    // サーボ側の生存状態を判定する。
    // メインスレッド専用。
    ReplayHeartbeatStatus checkServoHeartbeat(
        uint64_t now,
        uint64_t timeoutMs) const
    {
        return checkHeartbeat(
            servoHeartbeat, now, timeoutMs);
    }
};

// 実機Replay制御にはまだ接続しない。
static ReplayWatchdog replayWatchdog;


static bool ReplayMode = false;
static bool ReplayReady = false; // whether replay data loaded or not.

static const char* Language = "en";
static bool VerboseMode = false;

/* # of record */

// 記録点数の暫定上限（メモリ使用量の制限）
static constexpr size_t MAX_RECORD_SAMPLES = 10000;

/* interval for recording [ms]*/
#define INTV_REC 10 
// filename for record
#define FNAME_REC "record.csv" // up dir due to debug exec.
// filename for playback
#define FNAME_REPLAY "replay.csv" 

#define FNAME_REPLAY_RESAMPLE "replay_resampled.csv"

// line buffer length for csv reading.
#define LEN_LINE_CSV 1024
// Maximum length of replay data (raw)
#define MAX_LEN_REPLAY_RAW 20000
// リサンプリングの基本時間間隔 [ms]
#define INTV_RESAMPLE_REPLAY_MS 10

// リサンプリングによる生成点数の暫定上限。
// 過大なメモリ消費を防止するための制限であり、
// 実機再生の安全性を保証するものではない。
static constexpr size_t MAX_RESAMPLED_SAMPLES = 1000000;

// 旧固定長配列用の上限。
// 旧再生処理の廃止時に削除する。
#define MAX_LEN_REPLAY_RESAMPLE 10000

#define BUFSIZE MAX_PATH


static int end_idx_resample;

static DWORD time_start;

static hduVector3Dd replay_position_raw[MAX_LEN_REPLAY_RAW];
static DWORD replay_timeidx_raw[MAX_LEN_REPLAY_RAW];

static hduVector3Dd replay_position_resample[MAX_LEN_REPLAY_RESAMPLE];
static DWORD replay_timeidx_resample[MAX_LEN_REPLAY_RESAMPLE];

static hduVector3Dd wellPos;

HDCallbackCode HDCALLBACK guideAndRecordCallback(void *data);
HDSchedulerHandle hGravityWell = HD_INVALID_HANDLE;

void mainLoop(void);
bool initDemo(void);

#include <cmath>
#include <cstdint>
#include <vector>

// 440Hzの正弦波を1秒分生成する。
// 後でwaveOutによる連続再生に使用する。
std::vector<int16_t> CreateTone()
{
    const int sampleRate = 44100;
    const double frequency = 440.0;
    const double amplitude = 3000.0;
    const double pi = 3.14159265358979323846;

    std::vector<int16_t> samples(sampleRate);

    for (int i = 0; i < sampleRate; ++i) {
        double t = static_cast<double>(i) / sampleRate;

        samples[i] = static_cast<int16_t>(
            amplitude * std::sin(2.0 * pi * frequency * t)
            );
    }

    return samples;
}

// 音声再生デバイスのハンドル
HWAVEOUT hWaveOut = nullptr;

// 音声デバイスを初期化する
bool InitAudio()
{
    WAVEFORMATEX format = {};

    format.wFormatTag = WAVE_FORMAT_PCM;
    format.nChannels = 1;
    format.nSamplesPerSec = 44100;
    format.wBitsPerSample = 16;
    format.nBlockAlign = 2;
    format.nAvgBytesPerSec = 44100 * 2;

    MMRESULT result = waveOutOpen(
        &hWaveOut,
        WAVE_MAPPER,
        &format,
        0,
        0,
        CALLBACK_NULL
    );

    return result == MMSYSERR_NOERROR;
}

// 二重バッファ方式で使用する音声データ
// 2つのバッファを交互に再生し、音切れを防ぐ

const int AUDIO_BUFFER_COUNT = 2;

// 各バッファの音声データ
std::vector<int16_t> toneSamples[AUDIO_BUFFER_COUNT];

// 各バッファの再生管理情報
WAVEHDR waveHeader[AUDIO_BUFFER_COUNT] = {};


// 2つの音声バッファを準備する
bool PrepareAudio()
{
    if (hWaveOut == nullptr) {
        return false;
    }

    // 2つのバッファを順番に初期化する
    for (int i = 0; i < AUDIO_BUFFER_COUNT; ++i) {

        // 440Hzの正弦波を生成
        toneSamples[i] = CreateTone();

        // バッファ管理情報を初期化
        waveHeader[i] = {};

        // 音声データの場所とサイズを設定
        waveHeader[i].lpData =
            reinterpret_cast<LPSTR>(toneSamples[i].data());

        waveHeader[i].dwBufferLength =
            static_cast<DWORD>(
                toneSamples[i].size() * sizeof(int16_t)
                );

        // Windowsの音声デバイスに登録
        MMRESULT result = waveOutPrepareHeader(
            hWaveOut,
            &waveHeader[i],
            sizeof(WAVEHDR)
        );

        if (result != MMSYSERR_NOERROR) {
            return false;
        }
    }

    return true;
}

// 音声デバイスと2つのバッファを安全に解放する
// 音声停止関数の前方宣言
bool StopAudio();

bool CloseAudio()
{
    // 未初期化の場合は解放不要として正常終了する。
    if (hWaveOut == nullptr)
    {
        return true;
    }

    bool success = true;

    // 再生中の音声を停止する。
    if (!StopAudio())
    {
        success = false;
    }

    // 登録済みの音声バッファを解放する。
    for (int i = 0; i < AUDIO_BUFFER_COUNT; ++i)
    {
        if (waveHeader[i].dwFlags & WHDR_PREPARED)
        {
            if (waveOutUnprepareHeader(
                hWaveOut,
                &waveHeader[i],
                sizeof(WAVEHDR)) != MMSYSERR_NOERROR)
            {
                success = false;
            }
        }
    }

    // 音声デバイスを閉じる。
    if (waveOutClose(hWaveOut) != MMSYSERR_NOERROR)
    {
        // 解放に失敗した場合はハンドルを保持する。
        return false;
    }

    // 正常に閉じられた場合のみハンドルを無効化する。
    hWaveOut = nullptr;

    return success;
}


// 2つの音声バッファを再生キューに登録する
bool StartAudio()
{
    if (hWaveOut == nullptr) {
        return false;
    }

    // 2つのバッファを順番に登録する
    for (int i = 0; i < AUDIO_BUFFER_COUNT; ++i) {

        // バッファが準備されているか確認する
        if (!(waveHeader[i].dwFlags & WHDR_PREPARED)) {
            return false;
        }

        // すでに再生キューにあれば登録しない
        if (waveHeader[i].dwFlags & WHDR_INQUEUE) {
            continue;
        }

        // 音声バッファを再生キューへ登録する
        MMRESULT result = waveOutWrite(
            hWaveOut,
            &waveHeader[i],
            sizeof(WAVEHDR)
        );

        if (result != MMSYSERR_NOERROR) {
            return false;
        }
    }

    return true;
}

// 音声再生を停止する
bool StopAudio()
{
    // 音声デバイスが未初期化の場合は、
    // 停止対象が存在しないため正常終了とする。
    if (hWaveOut == nullptr)
    {
        return true;
    }

    // 再生中の音声を停止し、キューを空にする。
    // 音声停止処理の成否を呼出元へ通知する。
    return waveOutReset(hWaveOut) == MMSYSERR_NOERROR;
}

// 再生が完了した音声バッファがあるか確認する
bool IsAudioFinished()
{
    if (hWaveOut == nullptr) {
        return false;
    }

    // 2つのバッファを順番に確認する
    for (int i = 0; i < AUDIO_BUFFER_COUNT; ++i) {

        // 再生完了したバッファを検出
        if (waveHeader[i].dwFlags & WHDR_DONE) {
            return true;
        }
    }

    return false;
}

void PrintCwd()
{
    char* buffer;
    // Get the current working directory:
    if ((buffer = _getcwd(NULL, 0)) == NULL)
        perror("_getcwd error");
    else
    {
        printf("CWD : %s \nLength: %zu\n", buffer, strlen(buffer));
        free(buffer);
    }

    return;

}

void PrintHelp()
{
    static const char help_en[] =

        "GuideAndRecord Help\n"
        "---\n"
        "Touch stylus controls\n"
        "Recording requires --record --output.\n"
        "\n"
        "Keyboard controls\n"
        "L: Load replay data.\n"
        "G: Start guide mode.\n"
        "D: Load recorded data.\n"
        "P: Print device state.\n"
        "C: Continuously print device state.\n"
        "A: Load and resample RAW replay data.\n"
        "W: Write resampled replay data.\n"
        "H: Show help.\n"
        "Q: Quit the program.\n"
        "---";

    static const char help_ja[] =
        "GuideAndRecord ヘルプ\n"
        "---\n"
        "Touchスタイラス操作\n"
        "記録には --record --output の指定が必要です。\n"
        "\n"
        "キーボード操作\n"
        "L：再生データを読み込みます。\n"
        "G：ガイドモードを開始します。\n"
        "D：記録データを読み込みます。\n"
        "P：デバイスの状態を表示します。\n"
        "C：デバイスの状態を連続表示します。\n"
        "A：RAW再生データを読み込み、リサンプリングします。\n"
        "W：リサンプリングデータを書き出します。\n"
        "H：ヘルプを表示します。\n"
        "Q：プログラムを終了します。\n"
        "---";

    if (strcmp(Language, "ja") == 0) {
        printf("\n%s\n", help_ja);
    }
    else {
        printf("\n%s\n", help_en);
    }

    // 作業ディレクトリはCSVの保存先確認などに使う診断情報。
    // 通常モードではヘルプ表示時の不要な読み上げを抑える。
    if (VerboseMode) {
        PrintCwd();
    }
}

/* Synchronization structure. */
typedef struct
{
    HDdouble position[3];
    HDdouble gimbalAngles[3];
    HDint buttons;
} DeviceStateStruct;

// Record専用のデバイス状態共有構造体。
// 運動・ボタン状態と取得時刻を一体として管理する。
struct RecordSharedState
{
    DeviceStateStruct state = {};
    DWORD updatedAt = 0;
    bool valid = false;
};

// Record専用の共有データ。
static RecordSharedState recordSharedState;

// 共有データへの同時アクセスを防止する。
// サーボ側では待機を伴わないロック取得を使用する。
static SRWLOCK recordStateLock = SRWLOCK_INIT;

// デバイス異常を保持するフラグ。
// 共有データのロック取得に失敗しても異常を通知できる。
static volatile LONG recordDeviceFailed = 0;

// Record専用のサーボコールバック。
// 座標・姿勢・ボタン状態の取得のみを行い、
// 力覚の計算および出力は一切行わない。
static HDCallbackCode HDCALLBACK recordStateCallback(void* data)
{
    DeviceStateStruct state = {};
    HHD hHD = hdGetCurrentDevice();

    hdBeginFrame(hHD);

    hdGetDoublev(HD_CURRENT_POSITION, state.position);
    hdGetDoublev(HD_CURRENT_GIMBAL_ANGLES, state.gimbalAngles);
    hdGetIntegerv(HD_CURRENT_BUTTONS, &state.buttons);

    hdEndFrame(hHD);

    // フレーム終了後にデバイスエラーを確認する。
    // 異常時は共有データを更新せず、
    // メインスレッドへ異常を通知して終了する。
    HDErrorInfo error = hdGetError();

    if (HD_DEVICE_ERROR(error))
    {
        InterlockedExchange(&recordDeviceFailed, 1);
        return HD_CALLBACK_DONE;
    }

    // サーボコールバック内ではロック解放を待たない。
    // 取得できなければ次回の更新機会まで見送る。
    if (TryAcquireSRWLockExclusive(&recordStateLock))
    {
        recordSharedState.state = state;
        recordSharedState.updatedAt = GetTickCount();
        recordSharedState.valid = true;

        ReleaseSRWLockExclusive(&recordStateLock);
    }

    return HD_CALLBACK_CONTINUE;
}



/*****************************************************************************
 Callback that retrieves state.
*****************************************************************************/
HDCallbackCode HDCALLBACK GetDeviceStateCallback(void *pUserData)
{
    DeviceStateStruct *pState = (DeviceStateStruct *) pUserData;

    hdGetDoublev(HD_CURRENT_POSITION, pState->position);
    hdGetDoublev(HD_CURRENT_GIMBAL_ANGLES, pState->gimbalAngles);
    hdGetIntegerv(HD_CURRENT_BUTTONS, &pState->buttons);

    return HD_CALLBACK_DONE;
}

// 記録処理で使用するデバイス状態取得関数。
// スケジューラの停止や状態取得時のエラーを検出し、
// 異常なデータが記録されることを防ぐ。
// 正常取得時はtrue、異常検出時はfalseを返す。
static bool getRecordDeviceState(DeviceStateStruct& state)
{
    // 状態更新停止を検出するための暫定上限時間 [ms]。
    constexpr DWORD timeoutMs = 100;

    const DWORD startedAt = GetTickCount();

    while (true)
    {
        // サーボコールバックで検出された異常を確認する。
        if (InterlockedCompareExchange(
            &recordDeviceFailed, 0, 0) != 0)
        {
            return false;
        }

        RecordSharedState snapshot = {};

        // 共有データを取得する。
        // メインスレッド側でもロック解放を待たない。
        if (TryAcquireSRWLockShared(&recordStateLock))
        {
            snapshot = recordSharedState;

            ReleaseSRWLockShared(&recordStateLock);

            if (snapshot.valid)
            {
                // 古いデータを正常な取得結果として扱わない。
                if (GetTickCount() - snapshot.updatedAt >= timeoutMs)
                {
                    return false;
                }

                // データ取得中に発生した異常も確認する。
                if (InterlockedCompareExchange(
                    &recordDeviceFailed, 0, 0) != 0)
                {
                    return false;
                }

                state = snapshot.state;
                return true;
            }
        }

        // 初回更新やロック取得を無期限に待たない。
        if (GetTickCount() - startedAt >= timeoutMs)
        {
            return false;
        }

        Sleep(1);
    }
}

/*****************************************************************************
 Callback that retrieves state.
*****************************************************************************/
void PrintDeviceState(HDboolean bContinuous)
{
    int i;
    DeviceStateStruct state;

    memset(&state, 0, sizeof(DeviceStateStruct));

    do
    {
        hdScheduleSynchronous(GetDeviceStateCallback, &state,
            HD_DEFAULT_SCHEDULER_PRIORITY);

        printf("\n");

        printf("Current position (mm):");
        for (i = 0; i < 3; i++)
        {
            printf(" %f", state.position[i]);
        }
        printf("\n");

        printf("Current Gimbal Angles (rad):");
        for (i = 0; i < 3; i++)
        {
            printf(" %f", state.gimbalAngles[i]);
        }
        printf("\n");
        
        printf("Buttons: %d\n", state.buttons);

        if (bContinuous)
        {
#if defined(WIN32)
       		Sleep(500);
#elif defined(linux)
		struct timespec timeOut;
                timeOut.tv_sec = 0;
                timeOut.tv_nsec = 5*100000000;
                nanosleep(&timeOut, NULL);
#endif

        }

    } while (!_kbhit() && bContinuous);
}

/*****************************************************************************
 Callback that record state.
*****************************************************************************/
bool RecordDeviceState()
{

    // 前回の記録データを消去する
    recordedData.clear();

    // 記録開始前に必要なメモリを確保する。
    // 確保に失敗した場合は記録を開始しない。
    try
    {
        recordedData.reserve(MAX_RECORD_SAMPLES);
    }
    catch (const std::bad_alloc&)
    {
        if (strcmp(Language, "ja") == 0)
        {
            fprintf(stderr,
                "メモリ確保に失敗しました。記録を中止します。\n");
        }
        else
        {
            fprintf(stderr,
                "Memory allocation failed. Recording cancelled.\n");
        }

        return false;
    }

    // ボタン1が一度離されたかを記録する。
    // 開始時に押していたボタンで、すぐ記録終了しないようにする。
    bool button1Released = false;

    // ボタン2の直前の押下状態
    bool previousButton2Pressed = false;

    // Touchの現在の状態を取得するための変数
    DeviceStateStruct buttonState = {};

    /* # of record */
    /* interval for recording [ms]*/
    // #define INTV_REC 10
   // 記録可能時間の算出
    double lim_rec_time =
        MAX_RECORD_SAMPLES * INTV_REC / 1000.0;

    DWORD now, time_next;

    DeviceStateStruct state;

    memset(&state, 0, sizeof(DeviceStateStruct));
    
    // Record開始前の案内
// --lang ja の場合は日本語、それ以外は英語で表示する。
    if (strcmp(Language, "ja") == 0) {
        fprintf(stderr, "記録モードを開始します。\n");
        fprintf(stderr, "記録可能時間は最大%.0f秒です。\n", lim_rec_time);
        fprintf(stderr, "記録中はTouchのボタン1、またはキーボードのキーで終了できます。\n");
        fprintf(stderr, "3秒後に記録を開始します。\n");
    }
    else {
        fprintf(stderr, "Recording mode.\n");
        fprintf(stderr, "Maximum recording time: %.0f seconds.\n", lim_rec_time);
        fprintf(stderr, "Press Touch Button 1 or any keyboard key to stop recording.\n");
        fprintf(stderr, "Recording starts in 3 seconds.\n");
    }

    // 従来の3秒カウントダウンは維持する。
    // NVDAとの同期問題は、後の段階で別途改善する。
    for (int i = 3; i > 0; --i)
    {
        fprintf(stderr, "%d\n", i);

        const DWORD countdownStartedAt = GetTickCount();

        // カウントダウン中もデバイス状態を監視する。
        do
        {
            if (!getRecordDeviceState(state))
            {
                fprintf(stderr, "%s\n",
                    strcmp(Language, "ja") == 0
                    ? "デバイス異常を検出しました。記録を中止します。"
                    : "Device error detected. Recording aborted.");

                return false;
            }

            Sleep(10);

        } while (GetTickCount() - countdownStartedAt < 1000);
    }

    if (strcmp(Language, "ja") == 0) {
        fprintf(stderr, "記録を開始しました。\n");
    }
    else {
        fprintf(stderr, "Recording started.\n");
    }
    
    now = time_start = timeGetTime();

    // 状態取得に失敗した場合は記録を中断し、
    // 正常な記録データとして保存されることを防ぐ。
    if (!getRecordDeviceState(state))
    {
        // Touchと音声の解放は呼出元の共通処理で行う。

        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "デバイス異常を検出しました。記録を中止します。"
            : "Device error detected. Recording aborted.");

        return false;
    }

    time_next = now;

    // 記録開始時点の運動・操作状態を格納する
    MotionSample sample;

    sample.time_ms = 0;

    memcpy(sample.position, state.position,
        sizeof(sample.position));

    memcpy(sample.gimbalAngles, state.gimbalAngles,
        sizeof(sample.gimbalAngles));

    sample.buttons = static_cast<uint32_t>(state.buttons);

    // ボタン2の状態から音出力指示を生成する
    if ((state.buttons & HD_DEVICE_BUTTON_2) != 0)
    {
        sample.audio_freq_hz = 440.0;
        sample.audio_amplitude = 3000.0 / 32767.0;
    }

    // 最初のサンプルを動的配列に追加する
    recordedData.push_back(sample);

    do
    {
        // 次の記録予定時刻まで待機する。
        // 処理遅延時にも前回の記録時刻を再使用しない。
        time_next += INTV_REC;

        do
        {
            now = timeGetTime();
        } while (
            static_cast<LONG>(now - time_next) < 0 ||
            static_cast<uint64_t>(now - time_start)
            <= recordedData.back().time_ms
            );

        // 状態取得に失敗した場合は記録を中断し、
        // 正常な記録データとして保存されることを防ぐ。
        if (!getRecordDeviceState(state))
        {
            // Touchと音声の解放は呼出元の共通処理で行う。

            fprintf(stderr, "%s\n",
                strcmp(Language, "ja") == 0
                ? "デバイス異常を検出しました。記録を中止します。"
                : "Device error detected. Recording aborted.");

            return false;
        }

        // 運動・操作状態・音出力情報を同一サンプルとして管理する
        MotionSample sample;

        // 記録開始からの相対時刻 [ms]
        sample.time_ms = static_cast<uint64_t>(now - time_start);

        memcpy(sample.position, state.position,
            sizeof(sample.position));

        memcpy(sample.gimbalAngles, state.gimbalAngles,
            sizeof(sample.gimbalAngles));

        sample.buttons = static_cast<uint32_t>(state.buttons);

        // ボタン2の状態に対応する音出力指示を保存する
        if ((state.buttons & HD_DEVICE_BUTTON_2) != 0)
        {
            sample.audio_freq_hz = 440.0;
            sample.audio_amplitude = 3000.0 / 32767.0;
        }

        recordedData.push_back(sample);

        // Touchの現在のボタン状態を取得する
        // ボタン状態の取得に失敗した場合も記録を中断する。
        if (!getRecordDeviceState(buttonState))
        {
            // Touchと音声の解放は呼出元の共通処理で行う。

            fprintf(stderr, "%s\n",
                strcmp(Language, "ja") == 0
                ? "デバイス異常を検出しました。記録を中止します。"
                : "Device error detected. Recording aborted.");

            return false;
        }

        // ボタン2の現在の押下状態
        bool button2Pressed =
            (buttonState.buttons & HD_DEVICE_BUTTON_2) != 0;

        // ボタン2が押された瞬間に音声再生を開始する。
        if (button2Pressed && !previousButton2Pressed)
        {
            if (!StartAudio())
            {
                // 音声再生に失敗した場合は記録を中断する。
                // デバイスと音声の解放は呼出元で行う。
                fprintf(stderr, "%s\n",
                    strcmp(Language, "ja") == 0
                    ? "音声再生の開始に失敗しました。記録を中止します。"
                    : "Failed to start audio. Recording aborted.");

                return false;
            }
        }

        // ボタン2が離された瞬間に音声を停止する。
        if (!button2Pressed && previousButton2Pressed)
        {
            if (!StopAudio())
            {
                // 音声停止に失敗した場合は記録を中断する。
                // リソースの解放は呼出元で行う。
                fprintf(stderr, "%s\n",
                    strcmp(Language, "ja") == 0
                    ? "音声の停止に失敗しました。記録を中止します。"
                    : "Failed to stop audio. Recording aborted.");

                return false;
            }
        }

        // ボタン2を押している間、再生済みバッファを補充する。
        if (button2Pressed && IsAudioFinished())
        {
            if (!StartAudio())
            {
                // 音声の連続再生に失敗した場合も記録を中断する。
                // デバイスと音声の解放は呼出元で行う。
                fprintf(stderr, "%s\n",
                    strcmp(Language, "ja") == 0
                    ? "音声の連続再生に失敗しました。記録を中止します。"
                    : "Failed to continue audio. Recording aborted.");

                return false;
            }
        }

        // 次回の判定に備えて状態を保存する
        previousButton2Pressed = button2Pressed;

        // ボタン1が押されているか調べる
        bool button1Pressed =
            (buttonState.buttons & HD_DEVICE_BUTTON_1) != 0;

        // ボタン1が離されたことを確認する
        if (!button1Pressed) {
            button1Released = true;
        }

        // 一度離された後、再び押されたら記録を終了する
        if (button1Released && button1Pressed) {
            break;
        }

        // キー入力または記録点数の上限到達で記録を終了する
    } while (!_kbhit() &&
        recordedData.size() < MAX_RECORD_SAMPLES);

    // 音声の停止と解放は呼出元の共通処理で行う。
    // Touchの解放を音声停止よりも優先する。

    fprintf(stderr, "record end.\n");

    // 記録開始から最終サンプルまでの経過時間 [秒]
    // 空のvectorに対するback()の呼び出しを防止する
    double recordedSeconds = 0.0;

    if (!recordedData.empty())
    {
        recordedSeconds = recordedData.back().time_ms / 1000.0;
    }

    // 記録結果を通知する。保存は呼び出し元で行う。
    if (strcmp(Language, "ja") == 0)
    {
        fprintf(stderr,
            "記録終了。記録時間 %.1f 秒、記録点数 %zu 点。\n",
            recordedSeconds, recordedData.size());
    }
    else
    {
        fprintf(stderr,
            "Recording finished. Duration %.1f seconds, %zu samples.\n",
            recordedSeconds, recordedData.size());
    }
    return true;
}

/*****************************************************************************
 Callback that replay state.
*****************************************************************************/
void ReplayDeviceState()
{
    // 新しいCSV読み込み処理への移行期間中は、
    // 安全性検査が未実装のため実機再生を禁止する。
    constexpr bool ENABLE_REPLAY = false;

    if (!ENABLE_REPLAY)
    {
        if (strcmp(Language, "ja") == 0)
        {
            fprintf(stderr,
                "安全性検査が未実装のため、"
                "現在は再生できません。\n");
        }
        else
        {
            fprintf(stderr,
                "Replay is disabled until "
                "safety validation is implemented.\n");
        }

        return;
    }

    DWORD now, time_replay_start, time_next;

    int i;
    int i_resample;

    if (!ReplayReady) { // replay data not loaded successfully
        if (strcmp(Language, "ja") == 0) {
            fprintf(stderr, "再生データが読み込まれていません。\n");
            fprintf(stderr, "Lコマンドで再生データを読み込んでください。\n");
        }
        else {
            fprintf(stderr, "replay data not loaded successfully.\n");
            fprintf(stderr, "Please confirm replay data loaded by L command.\n");
        }
        return;
    }

    // guide to initial gravity well position
    if (strcmp(Language, "ja") == 0) {
        fprintf(stderr, "再生モードを開始します。\n");
        fprintf(stderr, "スタイラスをキャリブレーション位置から外し、手に持ってください。\n");
        fprintf(stderr, "これからスタイラスを開始位置まで案内します。\n");
        fprintf(stderr, "準備ができたら、何かキーを押してください。\n");
    }
    else {
        fprintf(stderr, "Replay mode :\n");
        fprintf(stderr, "   Please remove stylus from calibration well, and hold any position.\n");
        fprintf(stderr, "   When you got ready, press any key.");
    }

    fflush(stdin);
    getch();

    if (strcmp(Language, "ja") == 0) {
    }
    else {
        fprintf(stderr, "Now I guide you to the starting position.\n");
    }

    wellPos[0] = replay_position_resample[0][0];
    wellPos[1] = replay_position_resample[0][1];
    wellPos[2] = replay_position_resample[0][2];
    ReplayMode = true;

    if (strcmp(Language, "ja") == 0) {
        fprintf(stderr, "スタイラスが開始位置まで移動したら、何かキーを押してください。\n");
    }
    else {
        fprintf(stderr, "When your stylus moved to start position, press any key.\n");
    }

    fflush(stdin);
    getch();

    if (strcmp(Language, "ja") == 0) {
        printf("3秒後に再生を開始します。\n");
    }
    else {
        printf("Replay starts after 3 sec.count.");
    }

    for (i = 3; i > 0; --i) {
        printf("%d   ", i);
        Sleep(1000);
    }

    if (strcmp(Language, "ja") == 0) {
        printf("開始します。\n");
    }
    else {
        printf("...go!\n");
    }

    // replay
    now = time_replay_start = timeGetTime();

    for (i_resample = 1; i_resample < (end_idx_resample - 1); ++i_resample) {
        time_next = time_replay_start + replay_timeidx_resample[i_resample];

        while (now < time_next) { // wait until next time
            now = timeGetTime();
        }

        // move gravity well
        memcpy(wellPos, replay_position_resample[i_resample],
            sizeof(hduVector3Dd));
    }

    if (strcmp(Language, "ja") == 0) {
        fprintf(stderr, "再生が終了しました。何かキーを押してください。\n");
    }
    else {
        fprintf(stderr, "press any key to quit replay mode.\n");
    }

    fflush(stdin);
    getch();

    ReplayMode = false;

    if (strcmp(Language, "ja") == 0) {
        fprintf(stderr, "再生モードを終了しました。\n");
    }
    else {
        fprintf(stderr, "replay mode disabled.\n");
    }

    return;
}

// 共通CSV読み込み関数の前方宣言
static bool readMotionCSV(const char* filename);

// Replay用データ準備・安全性検査関数の前方宣言
static bool prepareReplayData(
    const char* filename,
    const ReplaySafetyLimits& limits);

// Replay用データの準備と安全性検査を行う。
// 必要な検査がすべて合格した場合のみtrueを返す。
// この関数自体は実機再生を許可しない。
bool read_resampled_ReplayData(const char* filename)
{
    // 通常実行では実機用安全制限値を使用する。
    return prepareReplayData(filename, REPLAY_SAFETY_LIMITS);
}

// 文字列の前後にある空白・タブ・改行文字を除去する。
// 文字列内部の空白は変更しない。
static std::string trim(const std::string& str)
{
    const std::string whitespace = " \t\r\n";

    size_t first = str.find_first_not_of(whitespace);

    // 空文字列、または空白文字だけの場合
    if (first == std::string::npos)
    {
        return "";
    }

    size_t last = str.find_last_not_of(whitespace);

    return str.substr(first, last - first + 1);
}

// CSVの1行をカンマで分割する。
// 空欄も1つの列として保持する。
// 引用符を含むCSVの解析には対応しない。
static std::vector<std::string> splitCSVLine(
    const std::string& line)
{
    std::vector<std::string> fields;
    std::stringstream ss(line);
    std::string field;

    while (std::getline(ss, field, ','))
    {
        fields.push_back(field);
    }

    // 行末がカンマの場合、最後の空欄も保持する。
    if (!line.empty() && line.back() == ',')
    {
        fields.push_back("");
    }

    return fields;
}

// 指定された列名に対応する列番号を返す。
// 列番号は0から始まる。
// 見つからない場合は-1を返す。
static int findCSVColumn(
    const std::vector<std::string>& columns,
    const std::string& name)
{
    for (size_t i = 0; i < columns.size(); ++i)
    {
        if (trim(columns[i]) == name)
        {
            return static_cast<int>(i);
        }
    }

    return -1;
}

// CSVの文字列を実数値に変換する。
// 不正な文字列、変換可能範囲外の値、
// NaN、無限大の場合はfalseを返す。
static bool parseCSVDouble(
    const std::string& field,
    double& value)
{
    std::string str = trim(field);

    if (str.empty())
    {
        return false;
    }

    try
    {
        size_t pos = 0;
        double result = std::stod(str, &pos);

        // 文字列全体が数値として解釈されたか確認する。
        if (pos != str.size())
        {
            return false;
        }

        // NaNおよび無限大を拒否する。
        if (!std::isfinite(result))
        {
            return false;
        }

        value = result;
        return true;
    }
    catch (const std::invalid_argument&)
    {
        return false;
    }
    catch (const std::out_of_range&)
    {
        return false;
    }
}

// CSVの文字列を64ビット符号なし整数に変換する。
// 負数、小数、空欄、範囲外の値は拒否する。
static bool parseCSVUInt64(
    const std::string& field,
    uint64_t& value)
{
    std::string str = trim(field);

    if (str.empty())
    {
        return false;
    }

    // 10進数字以外の文字を拒否する。
    for (char c : str)
    {
        if (c < '0' || c > '9')
        {
            return false;
        }
    }

    try
    {
        size_t pos = 0;
        uint64_t result = std::stoull(str, &pos, 10);

        if (pos != str.size())
        {
            return false;
        }

        value = result;
        return true;
    }
    catch (const std::invalid_argument&)
    {
        return false;
    }
    catch (const std::out_of_range&)
    {
        return false;
    }
}

// CSVヘッダにおける各項目の列番号を管理する。
// -1は、その列が存在しないことを示す。
struct MotionCSVColumns
{
    // 必須列
    int time_ms = -1;
    int x_mm = -1;
    int y_mm = -1;
    int z_mm = -1;

    // 省略可能な列
    int gimbal1_rad = -1;
    int gimbal2_rad = -1;
    int gimbal3_rad = -1;
    int buttons = -1;
    int audio_freq_hz = -1;
    int audio_amplitude = -1;
};

// RnR CSVファイルのメタデータを管理する。
struct MotionCSVMetadata
{
    // 必須メタデータ
    std::string format;
    std::string version;

    // 省略可能なメタデータ
    std::string title;
    std::string device;
    std::string source;
    std::string created_at;

    // 公称サンプリング間隔 [ms]
    // 空文字列は未指定を示す。
    std::string nominal_interval_ms;

    // 音出力情報の補間方式
    // 未指定の場合は直前の値を保持する。
    std::string interpolation_audio_freq = "hold";
    std::string interpolation_audio_amplitude = "hold";
};

// 読み込んだCSVファイルのメタデータ
static MotionCSVMetadata rawMetadata;

// 読み込んだCSVファイルの列構成
// 省略された項目と値がゼロの項目を区別するために保持する。
static MotionCSVColumns rawColumns;

// CSVファイルの読み込みと形式検査が
// 正常に完了したことを示す。
static bool RawDataReady = false;

// リサンプリングが正常に完了し、
// replayDataが生成されたことを示す。
// 実機再生の安全性を保証するものではない。
static bool ResampledDataReady = false;

// Replay用データの安全性検査および
// 音声適合性検査が正常に完了したことを示す。
// 未検査または検査不合格の場合はfalseとする。
// このフラグ単独では実機再生を許可しない。
static bool ReplayDataValidated = false;

// メタデータ行をキーと値に分解する。
// 書式は "# key=value" とする。
// キーと値の前後にある空白は除去する。
static bool splitCSVMetadata(
    const std::string& line,
    std::string& key,
    std::string& value)
{
    std::string str = trim(line);

    // メタデータ行の先頭は '#' でなければならない。
    if (str.empty() || str[0] != '#')
    {
        return false;
    }

    // キーと値の区切り位置を取得する。
    size_t pos = str.find('=');

    if (pos == std::string::npos)
    {
        return false;
    }

    // '#' を除いた部分からキーを取得する。
    key = trim(str.substr(1, pos - 1));

    // 最初の '=' より後ろを値として取得する。
    value = trim(str.substr(pos + 1));

    // 空のキーは許容しない。
    return !key.empty();
}

// メタデータのキーと値を構造体に格納する。
// 同じキーが複数回出現した場合は拒否する。
// 未知のキーは将来の仕様拡張に備えて無視する。
static bool setCSVMetadata(
    const std::string& key,
    const std::string& value,
    MotionCSVMetadata& metadata,
    std::set<std::string>& seenKeys)
{
    // キーの重複を検査する。
    if (!seenKeys.insert(key).second)
    {
        return false;
    }

    if (key == "format")
        metadata.format = value;
    else if (key == "version")
        metadata.version = value;
    else if (key == "title")
        metadata.title = value;
    else if (key == "device")
        metadata.device = value;
    else if (key == "source")
        metadata.source = value;
    else if (key == "created_at")
        metadata.created_at = value;
    else if (key == "nominal_interval_ms")
        metadata.nominal_interval_ms = value;
    else if (key == "interpolation_audio_freq")
        metadata.interpolation_audio_freq = value;
    else if (key == "interpolation_audio_amplitude")
        metadata.interpolation_audio_amplitude = value;

    return true;
}

// メタデータがRnR CSV Version 1.0の仕様に
// 適合しているか検査する。
static bool validateCSVMetadata(
    const MotionCSVMetadata& metadata)
{
    // ファイル形式とバージョンを検査する。
    if (metadata.format != "RnR" ||
        metadata.version != "1.0")
    {
        return false;
    }

    // 公称サンプリング間隔 [ms]
    // 指定されている場合は正の数値を要求する。
    if (!metadata.nominal_interval_ms.empty())
    {
        double interval = 0.0;

        if (!parseCSVDouble(
            metadata.nominal_interval_ms, interval))
        {
            return false;
        }

        if (interval <= 0.0)
        {
            return false;
        }
    }

    // 音の周波数の補間方式を検査する。
    if (metadata.interpolation_audio_freq != "hold" &&
        metadata.interpolation_audio_freq != "linear")
    {
        return false;
    }

    // 音の振幅の補間方式を検査する。
    if (metadata.interpolation_audio_amplitude != "hold" &&
        metadata.interpolation_audio_amplitude != "linear")
    {
        return false;
    }

    return true;
}


// CSVヘッダを解析し、各項目の列番号を設定する。
// 列名の重複、空の列名、必須列の欠落を拒否する。
static bool parseCSVHeader(
    const std::vector<std::string>& fields,
    MotionCSVColumns& columns)
{
    // 列名の重複および空欄を検査する。
    for (size_t i = 0; i < fields.size(); ++i)
    {
        std::string name = trim(fields[i]);

        if (name.empty())
        {
            return false;
        }

        for (size_t j = 0; j < i; ++j)
        {
            if (name == trim(fields[j]))
            {
                return false;
            }
        }
    }

    // 必須列の列番号を取得する。
    columns.time_ms = findCSVColumn(fields, "time_ms");
    columns.x_mm = findCSVColumn(fields, "x_mm");
    columns.y_mm = findCSVColumn(fields, "y_mm");
    columns.z_mm = findCSVColumn(fields, "z_mm");

    // 必須列が1つでも欠落していれば読み込みを拒否する。
    if (columns.time_ms < 0 ||
        columns.x_mm < 0 ||
        columns.y_mm < 0 ||
        columns.z_mm < 0)
    {
        return false;
    }

    // 省略可能な列の列番号を取得する。
    columns.gimbal1_rad = findCSVColumn(fields, "gimbal1_rad");
    columns.gimbal2_rad = findCSVColumn(fields, "gimbal2_rad");
    columns.gimbal3_rad = findCSVColumn(fields, "gimbal3_rad");
    columns.buttons = findCSVColumn(fields, "buttons");
    columns.audio_freq_hz = findCSVColumn(fields, "audio_freq_hz");
    columns.audio_amplitude = findCSVColumn(fields, "audio_amplitude");

    return true;
}

// 1サンプル分の運動データがCSV仕様に
// 適合しているか検査する。
// 時刻の検査および実機再生の安全性検査は別途行う。
static bool validateMotionSample(
    const MotionSample& sample)
{
    // XYZ座標 [mm] の有限値検査
    for (int axis = 0; axis < 3; ++axis)
    {
        if (!std::isfinite(sample.position[axis]))
        {
            return false;
        }
    }

    // ジンバル角度 [rad] の有限値検査
    for (int axis = 0; axis < 3; ++axis)
    {
        if (!std::isfinite(sample.gimbalAngles[axis]))
        {
            return false;
        }
    }

    // ボタン状態（ビットマスク）
    if (sample.buttons > 3)
    {
        return false;
    }

    // 音声周波数 [Hz]
    if (!std::isfinite(sample.audio_freq_hz) ||
        sample.audio_freq_hz < 0.0)
    {
        return false;
    }

    // 音声振幅（無次元、0.0～1.0）
    if (!std::isfinite(sample.audio_amplitude) ||
        sample.audio_amplitude < 0.0 ||
        sample.audio_amplitude > 1.0)
    {
        return false;
    }

    return true;
}

// CSVのデータ行から運動データを生成する。
// 必須項目の欠落や不正な数値を拒否する。
// fieldsにはヘッダと同じ列数が必要である。
static bool parseCSVSample(
    const std::vector<std::string>& fields,
    const MotionCSVColumns& columns,
    size_t expectedColumnCount,
    MotionSample& sample)
{
    // ヘッダとデータ行の列数が一致するか検査する。
    if (fields.size() != expectedColumnCount)
    {
        return false;
    }

    // 全メンバを初期状態に戻す。
    sample = MotionSample{};

    // 時刻 [ms]
    if (!parseCSVUInt64(
        fields[columns.time_ms], sample.time_ms))
    {
        return false;
    }

    // X座標 [mm]
    if (!parseCSVDouble(
        fields[columns.x_mm], sample.position[0]))
    {
        return false;
    }

    // Y座標 [mm]
    if (!parseCSVDouble(
        fields[columns.y_mm], sample.position[1]))
    {
        return false;
    }

    // Z座標 [mm]
    if (!parseCSVDouble(
        fields[columns.z_mm], sample.position[2]))
    {
        return false;
    }

    // ジンバル角度 [rad]
// 対応する列が存在する場合だけ読み込む。
// 列が存在しない場合は初期値を維持する。

    if (columns.gimbal1_rad >= 0)
    {
        if (!parseCSVDouble(
            fields[columns.gimbal1_rad],
            sample.gimbalAngles[0]))
        {
            return false;
        }
    }

    if (columns.gimbal2_rad >= 0)
    {
        if (!parseCSVDouble(
            fields[columns.gimbal2_rad],
            sample.gimbalAngles[1]))
        {
            return false;
        }
    }

    if (columns.gimbal3_rad >= 0)
    {
        if (!parseCSVDouble(
            fields[columns.gimbal3_rad],
            sample.gimbalAngles[2]))
        {
            return false;
        }
    }

    // ボタン状態（ビットマスク）
// ボタン1とボタン2の組み合わせのみ許容する。
    if (columns.buttons >= 0)
    {
        uint64_t buttons = 0;

        if (!parseCSVUInt64(
            fields[columns.buttons], buttons))
        {
            return false;
        }

        // 有効な値は0～3である。
        if (buttons > 3)
        {
            return false;
        }

        sample.buttons = static_cast<uint32_t>(buttons);
    }

    // 音の周波数 [Hz]
// 負の周波数は許容しない。
    if (columns.audio_freq_hz >= 0)
    {
        if (!parseCSVDouble(
            fields[columns.audio_freq_hz],
            sample.audio_freq_hz))
        {
            return false;
        }

    }

    // 音の振幅（0.0～1.0の正規化値）
    if (columns.audio_amplitude >= 0)
    {
        if (!parseCSVDouble(
            fields[columns.audio_amplitude],
            sample.audio_amplitude))
        {
            return false;
        }

    }

    // 数値変換後のサンプルを共通検査関数で検査する。
    return validateMotionSample(sample);
}

// 新しいサンプルの時刻がCSV仕様に適合するか検査する。
// 最初の時刻は0msとし、以降は厳密な単調増加を要求する。
// サンプルの時刻 [ms] がCSV仕様に適合するか検査する。
// previousがnullptrの場合は先頭サンプルとして扱う。
static bool validateCSVSampleTime(
    const MotionSample* previous,
    const MotionSample& sample)
{
    // 最初のサンプルは時刻0msでなければならない。
    if (previous == nullptr)
    {
        return sample.time_ms == 0;
    }

    // 直前のサンプルより時刻が進んでいることを確認する。
    return sample.time_ms > previous->time_ms;
}

// RnR CSV Version 1.0形式のファイルを読み込む。
// CSV形式の妥当性を検査する。
// 実機再生の安全性検査は別の関数で行う。
static bool readMotionCSV(const char* filename)
try
{
    // 古いデータによる誤再生を防止する。
    ReplayReady = false;

    // データ変更前に以前の安全性検査結果を無効化する。
    // 読み込みに失敗した場合も検査済み状態を残さない。
    ReplayDataValidated = false;

    ResampledDataReady = false;
    RawDataReady = false;

    // 前回の読み込み結果を初期化する。
    rawData.clear();
    replayData.clear();

    rawMetadata = MotionCSVMetadata{};
    rawColumns = MotionCSVColumns{};

    // CSVファイルを開く。
    std::ifstream file(filename);

    if (!file.is_open())
    {
        fprintf(stderr,
            "Cannot open file: %s\n", filename);

        return false;
    }

    std::string line;
    std::set<std::string> seenKeys;
    size_t lineNumber = 0;
    bool headerFound = false;

    // メタデータを読み込み、最初のヘッダ行を取得する。
    while (std::getline(file, line))
    {
        ++lineNumber;
        line = trim(line);

        // 空行は読み飛ばす。
        if (line.empty())
        {
            continue;
        }

        // '#' で始まる行をメタデータとして解析する。
        if (line[0] == '#')
        {
            std::string key;
            std::string value;

            if (!splitCSVMetadata(line, key, value) ||
                !setCSVMetadata(
                    key, value, rawMetadata, seenKeys))
            {
                fprintf(stderr,
                    "Invalid metadata at line %zu.\n",
                    lineNumber);

                return false;
            }
        }
        else
        {
            // 最初の非メタデータ行をヘッダ行とする。
            headerFound = true;
            break;
        }
    }

    // ヘッダ行が存在することを確認する。
    if (!headerFound)
    {
        fprintf(stderr, "CSV header not found.\n");
        return false;
    }

    // メタデータがCSV仕様に適合するか検査する。
    if (!validateCSVMetadata(rawMetadata))
    {
        fprintf(stderr, "Invalid CSV metadata.\n");
        return false;
    }

    // ヘッダ行をカンマで分割する。
    std::vector<std::string> headerFields =
        splitCSVLine(line);

    // 列名を解析し、各項目の列番号を取得する。
    // 必須列の欠落や列名の重複があれば読み込みを中止する。
    if (!parseCSVHeader(headerFields, rawColumns))
    {
        fprintf(stderr,
            "Invalid CSV header at line %zu.\n",
            lineNumber);

        return false;
    }

    // データ行の列数検査に使用する。
    const size_t expectedColumnCount =
        headerFields.size();

    // CSVのデータ行を1行ずつ読み込む。
    while (std::getline(file, line))
    {
        ++lineNumber;
        line = trim(line);

        // 空行は読み飛ばす。
        if (line.empty())
        {
            continue;
        }

        // データ行をカンマで分割する。
        std::vector<std::string> fields =
            splitCSVLine(line);

        MotionSample sample;

        // 各項目の数値および値域を検査する。
        if (!parseCSVSample(
            fields, rawColumns,
            expectedColumnCount, sample))
        {
            fprintf(stderr,
                "Invalid CSV data at line %zu.\n",
                lineNumber);

            rawData.clear();
            return false;
        }

        // 時刻の単調増加を検査する。
        if (!validateCSVSampleTime(
            rawData.empty() ? nullptr : &rawData.back(),
            sample))
        {
            fprintf(stderr,
                "Invalid timestamp at line %zu.\n",
                lineNumber);

            rawData.clear();
            return false;
        }

        // 検査に合格したサンプルを格納する。
        rawData.push_back(sample);
    }

    // ファイルの読み込みが正常に終了したか検査する。
    // EOFへの到達は正常終了として扱う。
    if (file.bad() || !file.eof())
    {
        fprintf(stderr, "CSV file read error.\n");

        rawData.clear();
        return false;
    }

    // 運動データが1点も存在しない場合は拒否する。
    if (rawData.empty())
    {
        fprintf(stderr, "CSV contains no motion data.\n");

        return false;
    }

    // CSVの読み込みと形式検査が正常に完了した。
    RawDataReady = true;

    // 実機再生の安全性検査は未実施であるため、
    // 再生許可は与えない。
    ReplayReady = false;

    // 読み込み結果を利用者に通知する。
    if (strcmp(Language, "ja") == 0)
    {
        fprintf(stderr,
            "CSVデータを読み込みました。%zu点。\n",
            rawData.size());
    }
    else
    {
        fprintf(stderr,
            "CSV data loaded. %zu samples.\n",
            rawData.size());
    }

    // ファイル名はVerboseモードでのみ表示する。
    if (VerboseMode)
    {
        fprintf(stderr,
            "Source file: %s\n", filename);
    }

    return true;
}

catch (const std::bad_alloc&)
{
    // メモリ確保失敗時は読み込み結果を破棄し、
    // 実機再生を禁止する。
    RawDataReady = false;
    ReplayReady = false;

    // データ破棄に伴い、準備状態と検査結果を無効化する。
    ResampledDataReady = false;
    ReplayDataValidated = false;

    rawData.clear();
    replayData.clear();

    if (strcmp(Language, "ja") == 0)
    {
        fprintf(stderr,
            "メモリ確保に失敗しました。"
            "CSV読み込みを中止します。\n");
    }
    else
    {
        fprintf(stderr,
            "Memory allocation failed. "
            "CSV loading cancelled.\n");
    }

    return false;
}

// 運動データ全体がCSV仕様に適合するか検査する。
// 実機再生の安全性検査は含まない。
static bool validateMotionData(
    const std::vector<MotionSample>& data)
{
    // 空のデータは許容しない。
    if (data.empty())
    {
        fprintf(stderr,
            "No motion data.\n");

        return false;
    }

    const MotionSample* previous = nullptr;

    for (size_t i = 0; i < data.size(); ++i)
    {
        const MotionSample& sample = data[i];

        // 時刻 [ms] の検査
        if (!validateCSVSampleTime(previous, sample))
        {
            fprintf(stderr,
                "Invalid timestamp at sample %zu.\n",
                i + 1);

            return false;
        }

        // サンプル内の数値検査
        if (!validateMotionSample(sample))
        {
            fprintf(stderr,
                "Invalid motion data at sample %zu.\n",
                i + 1);

            return false;
        }

        previous = &sample;
    }

    return true;
}

// 指定されたCSVファイルの読み込みを検証する。
// Touchの運動制御は行わない。
static void testReadMotionCSV(
    const char* filename = FNAME_REC)
{
    bool result = readMotionCSV(filename);

    fprintf(stderr, "\n--- CSV Load Test ---\n");

    fprintf(stderr, "Result: %s\n",
        result ? "true" : "false");

    fprintf(stderr, "RawDataReady: %s\n",
        RawDataReady ? "true" : "false");

    fprintf(stderr, "ReplayReady: %s\n",
        ReplayReady ? "true" : "false");

    fprintf(stderr, "Samples: %zu\n",
        rawData.size());

    if (result && !rawData.empty())
    {
        fprintf(stderr, "First time: %llu ms\n",
            static_cast<unsigned long long>(
                rawData.front().time_ms));

        fprintf(stderr, "Last time: %llu ms\n",
            static_cast<unsigned long long>(
                rawData.back().time_ms));

        // 詳細表示モードでは、最初のサンプルの
        // 各メンバが正しく読み込まれたか確認する。
        if (VerboseMode)
        {
            const MotionSample& s = rawData.front();

            fprintf(stderr, "\n--- First Sample ---\n");

            // 位置 [mm]
            fprintf(stderr, "X: %.17g\n", s.position[0]);
            fprintf(stderr, "Y: %.17g\n", s.position[1]);
            fprintf(stderr, "Z: %.17g\n", s.position[2]);

            // ジンバル角度 [rad]
            fprintf(stderr, "Gimbal1: %.17g\n",
                s.gimbalAngles[0]);
            fprintf(stderr, "Gimbal2: %.17g\n",
                s.gimbalAngles[1]);
            fprintf(stderr, "Gimbal3: %.17g\n",
                s.gimbalAngles[2]);

            // ボタン状態（ビットマスク）
            fprintf(stderr, "Buttons: %u\n",
                static_cast<unsigned int>(s.buttons));

            // 音の周波数 [Hz] と正規化振幅
            fprintf(stderr, "Audio frequency: %.17g Hz\n",
                s.audio_freq_hz);
            fprintf(stderr, "Audio amplitude: %.17g\n",
                s.audio_amplitude);

            // 任意列の存在有無を表示する。
            // 列番号が-1の場合、その列は存在しない。
            fprintf(stderr, "\n--- Optional Columns ---\n");

            fprintf(stderr, "Gimbal1: %s\n",
                rawColumns.gimbal1_rad >= 0 ? "present" : "absent");

            fprintf(stderr, "Gimbal2: %s\n",
                rawColumns.gimbal2_rad >= 0 ? "present" : "absent");

            fprintf(stderr, "Gimbal3: %s\n",
                rawColumns.gimbal3_rad >= 0 ? "present" : "absent");

            fprintf(stderr, "Buttons: %s\n",
                rawColumns.buttons >= 0 ? "present" : "absent");

            fprintf(stderr, "Audio frequency: %s\n",
                rawColumns.audio_freq_hz >= 0 ? "present" : "absent");

            fprintf(stderr, "Audio amplitude: %s\n",
                rawColumns.audio_amplitude >= 0 ? "present" : "absent");

        }
    }

    fprintf(stderr, "--- End of Test ---\n");
}


// Recordで保存したCSVファイルを読み込む。
// CSV形式の検査を行い、rawDataに格納する。
// この段階では実機再生を許可しない。
void read_RecordData()
{
    readMotionCSV(FNAME_REC);
}


// RAW運動データをCSVファイルから読み込む。
// 時刻の単位はCSV Version 1.0に従い[ms]とする。
// 読み込んだデータはrawDataに格納する。
// この段階では実機再生を許可しない。
void read_raw_ReplayData()
{
    readMotionCSV(FNAME_REPLAY);
}



// rawDataからリサンプリング済みの
// replayDataを生成する。
// 実機再生の安全性検査は別の関数で行う。
bool resampleReplayData()
{
    // 前回の処理結果と再生許可を無効化する。
    ReplayReady = false;

    // リサンプリングによって検査対象データが変化するため、
    // 以前の安全性検査結果を無効化する。
    // 処理に失敗した場合も検査済み状態を残さない。
    ReplayDataValidated = false;

    ResampledDataReady = false;
    replayData.clear();

    // CSV読み込みと形式検査が完了しているか確認する。
    if (!RawDataReady || rawData.empty())
    {
        fprintf(stderr,
            "Valid RAW data is not available.\n");

        return false;
    }

    // リサンプリングの基本時間間隔 [ms]
    const uint64_t interval_ms = INTV_RESAMPLE_REPLAY_MS;

    // 元データの最終時刻 [ms]
    const uint64_t endTime_ms = rawData.back().time_ms;

    // 基本時間間隔で生成される区間数
    const uint64_t intervals = endTime_ms / interval_ms;

    // 点数計算時の整数オーバーフローと
    // 過大なメモリ消費を防止する。
    if (intervals >= MAX_RESAMPLED_SAMPLES)
    {
        fprintf(stderr,
            "Resampling sample limit exceeded.\n");

        return false;
    }

    // 開始時刻0msのサンプルを含めた点数
    uint64_t sampleCount = intervals + 1;

    // 最終時刻が基本時間間隔の整数倍でない場合、
    // 元データの終点を追加する。
    if (endTime_ms % interval_ms != 0)
    {
        ++sampleCount;
    }

    // 終点の追加後も生成点数の上限を検査する。
    if (sampleCount > MAX_RESAMPLED_SAMPLES)
    {
        fprintf(stderr,
            "Resampling sample limit exceeded.\n");

        return false;
    }

    // リサンプリング対象となる時刻 [ms] の一覧。
    // 基本サンプリング時刻に加えて、
    // 音声・ボタンの変化時刻も格納する。
    std::vector<uint64_t> targetTimes_ms;

    // 基本生成点数に必要なメモリを事前に確保する。
    // 音声・ボタンの変化時刻に対応する追加点は、
    // 後続の処理で扱う。
    try
    {
        targetTimes_ms.reserve(
            static_cast<size_t>(sampleCount));

        replayData.reserve(
            static_cast<size_t>(sampleCount));
    }
    catch (const std::bad_alloc&)
    {
        fprintf(stderr,
            "Memory allocation failed. "
            "Resampling cancelled.\n");

        return false;
    }

    // 基本サンプリング時刻 [ms] の一覧を生成する。
    for (uint64_t i = 0; i < sampleCount; ++i)
    {
        if (i == sampleCount - 1)
        {
            targetTimes_ms.push_back(endTime_ms);
        }
        else
        {
            targetTimes_ms.push_back(i * interval_ms);
        }
    }

    // 音声・ボタンの変化時刻 [ms] を追加する。
    try
    {
        for (size_t i = 1; i < rawData.size(); ++i)
        {
            const MotionSample& prev = rawData[i - 1];
            const MotionSample& curr = rawData[i];

            // ボタン状態の変化を検出する。
            const bool buttonsChanged =
                curr.buttons != prev.buttons;

            // 音声周波数の変化を検出する。
            const bool freqChanged =
                curr.audio_freq_hz != prev.audio_freq_hz;

            // 音声振幅の変化を検出する。
            const bool amplitudeChanged =
                curr.audio_amplitude != prev.audio_amplitude;

            // 音声に線形補間が指定されているか確認する。
            const bool audioLinear =
                rawMetadata.interpolation_audio_freq == "linear" ||
                rawMetadata.interpolation_audio_amplitude == "linear";

            // 線形補間の場合は、補間区間の境界を保存するため、
            // 値の変化にかかわらずRAWデータの時刻を追加する。
            if (buttonsChanged ||
                freqChanged ||
                amplitudeChanged ||
                audioLinear)
            {
                // 基本サンプリング時刻と重複する場合は、
                // 追加する必要がない。
                if (curr.time_ms % interval_ms == 0 ||
                    curr.time_ms == endTime_ms)
                {
                    continue;
                }

                // 追加時刻を含めた生成点数の上限検査。
                // 過大なメモリ消費を防止する。
                if (targetTimes_ms.size() >=
                    MAX_RESAMPLED_SAMPLES)
                {
                    fprintf(stderr,
                        "Resampling sample limit exceeded.\n");

                    return false;
                }

                targetTimes_ms.push_back(curr.time_ms);
            }
        }
    }
    catch (const std::bad_alloc&)
    {
        fprintf(stderr,
            "Memory allocation failed. "
            "Resampling cancelled.\n");

        return false;
    }


    // サンプリング時刻 [ms] を昇順に並べ替える。
    std::sort(
        targetTimes_ms.begin(),
        targetTimes_ms.end());

    // 重複するサンプリング時刻を削除する。
    targetTimes_ms.erase(
        std::unique(
            targetTimes_ms.begin(),
            targetTimes_ms.end()),
        targetTimes_ms.end());

    // 補間に使用するRAWデータの左側のインデックス。
    size_t leftIndex = 0;


    // 登録された各時刻について補間処理を行う。
    for (const uint64_t targetTime_ms : targetTimes_ms)
    {

        // 目標時刻以下で最も新しいRAWデータを探索する。
        // 配列の範囲外を参照しないようにする。
        while (leftIndex + 1 < rawData.size() &&
            rawData[leftIndex + 1].time_ms <= targetTime_ms)
        {
            ++leftIndex;
        }

        // 補間に使用する右側のインデックス。
        size_t rightIndex = leftIndex;

        // 次のRAWデータが存在する場合は、
        // その点を補間の右側とする。
        if (leftIndex + 1 < rawData.size())
        {
            rightIndex = leftIndex + 1;
        }

        // 補間に使用する左右のRAWデータを参照する。
        const MotionSample& left = rawData[leftIndex];
        const MotionSample& right = rawData[rightIndex];

        // 線形補間係数（無次元）
        double alpha = 0.0;

        // 左右の時刻が異なる場合だけ補間係数を計算する。
        // 最終点などでのゼロ除算を防止する。
        if (right.time_ms > left.time_ms)
        {
            alpha =
                static_cast<double>(
                    targetTime_ms - left.time_ms)
                /
                static_cast<double>(
                    right.time_ms - left.time_ms);
        }

        // リサンプリング後の1点分のデータを生成する。
        MotionSample sample{};

        // サンプリング時刻 [ms]
        sample.time_ms = targetTime_ms;

        // XYZ座標 [mm] を線形補間する。
        for (int axis = 0; axis < 3; ++axis)
        {
            sample.position[axis] =
                (1.0 - alpha) * left.position[axis]
                + alpha * right.position[axis];

        }

        // ボタン状態は直前のRAWデータの値を保持する。
        // ボタン状態は離散値なので線形補間しない。
        sample.buttons = left.buttons;

        // 音声周波数 [Hz] の補間
        if (rawMetadata.interpolation_audio_freq == "linear")
        {
            sample.audio_freq_hz =
                (1.0 - alpha) * left.audio_freq_hz
                + alpha * right.audio_freq_hz;
        }
        else
        {
            // 直前値保持
            sample.audio_freq_hz = left.audio_freq_hz;
        }

        // 音声振幅（無次元、0.0～1.0）の補間
        if (rawMetadata.interpolation_audio_amplitude == "linear")
        {
            sample.audio_amplitude =
                (1.0 - alpha) * left.audio_amplitude
                + alpha * right.audio_amplitude;
        }
        else
        {
            // 直前値保持
            sample.audio_amplitude = left.audio_amplitude;
        }


        // ジンバル角度 [rad] は暫定的に直前値を保持する。
        // 角度の周期性を考慮した補間方式は今後検討する。
        // 現在は実機の再生制御には使用しない。
        for (int axis = 0; axis < 3; ++axis)
        {
            sample.gimbalAngles[axis] =
                left.gimbalAngles[axis];
        }

        // 生成されたサンプルがCSV仕様に適合するか検査する。
        if (!validateMotionSample(sample))
        {
            replayData.clear();

            fprintf(stderr,
                "Invalid resampled motion sample.\n");

            return false;
        }

        // 生成点数が上限を超えないことを確認する。
        if (replayData.size() >= MAX_RESAMPLED_SAMPLES)
        {
            replayData.clear();

            fprintf(stderr,
                "Resampling sample limit exceeded.\n");

            return false;
        }

        // 生成したサンプルを末尾に追加する。
        try
        {
            replayData.push_back(sample);
        }
        catch (const std::bad_alloc&)
        {
            // メモリ確保に失敗した場合は、
            // 生成途中のデータをすべて破棄する。
            replayData.clear();

            fprintf(stderr,
                "Memory allocation failed. "
                "Resampling cancelled.\n");

            return false;
        }
    }

    // 追加時刻を含む目標時刻一覧の点数と、
// 実際の生成点数が一致するか確認する。
    if (replayData.size() != targetTimes_ms.size())
    {
        replayData.clear();

        fprintf(stderr,
            "Resampled sample count mismatch.\n");

        return false;
    }

    // RAWデータと終了時刻 [ms] が一致することを確認する。
    if (replayData.empty() ||
        replayData.back().time_ms != endTime_ms)
    {
        replayData.clear();

        fprintf(stderr,
            "Invalid resampled end time.\n");

        return false;
    }

    // 生成された運動データ全体の妥当性を検査する。
    if (!validateMotionData(replayData))
    {
        replayData.clear();

        return false;
    }


    // リサンプリングの正常完了を記録する。
    ResampledDataReady = true;

    // 安全性検査は未実施のため、
    // 実機再生は許可しない。
    ReplayReady = false;

    // 生成結果を利用者に通知する。
    if (strcmp(Language, "ja") == 0)
    {
        fprintf(stderr,
            "リサンプリングが完了しました。%zu点。\n",
            replayData.size());
    }
    else
    {
        fprintf(stderr,
            "Resampling completed. %zu samples.\n",
            replayData.size());
    }

    return true;
}

// 安全可動範囲の設定値を検査する。
// 全上下限が有限であり、各軸に正の幅があることを要求する。
// 実機の物理的な可動範囲との適合性は別途確認する。
static bool validateReplayWorkspaceLimits(
    const ReplayWorkspace& workspace)
{
    return
        std::isfinite(workspace.minX_mm) &&
        std::isfinite(workspace.maxX_mm) &&
        std::isfinite(workspace.minY_mm) &&
        std::isfinite(workspace.maxY_mm) &&
        std::isfinite(workspace.minZ_mm) &&
        std::isfinite(workspace.maxZ_mm) &&
        workspace.minX_mm < workspace.maxX_mm &&
        workspace.minY_mm < workspace.maxY_mm &&
        workspace.minZ_mm < workspace.maxZ_mm;
}

// Replay軌道の事前検査に使用する安全制限値の
// 設定状態および数値の妥当性を検査する。
// 未設定・不正値を拒否し、自動補正は行わない。
// 安全可動範囲の検査は本関数の現行実装には含まない。
static bool validateReplaySafetyLimits(
    const ReplaySafetyLimits& limits)
{
    // 必須項目の未設定を拒否する。
    if (!limits.maxSampleCount.has_value() ||
        !limits.maxDuration_ms.has_value() ||
        !limits.maxRawInterval_ms.has_value() ||
        !limits.maxStepDistance_mm.has_value() ||
        !limits.maxSpeed_mm_s.has_value() ||
        !limits.maxAcceleration_mm_s2.has_value() ||
        !limits.workspace.has_value()) {
        return false;
    }

    // 最大データ点数の妥当性を検査する。
    // 2点以上かつ既存のメモリ保護上限以下とする。
    if (*limits.maxSampleCount < 2 ||
        *limits.maxSampleCount > MAX_RESAMPLED_SAMPLES)
    {
        return false;
    }

    // 時間に関する制限値は正値を要求する。
    if (*limits.maxDuration_ms == 0 ||
        *limits.maxRawInterval_ms == 0)
    {
        return false;
    }

    // 隣接点間距離の上限 [mm]
    if (!std::isfinite(*limits.maxStepDistance_mm) ||
        *limits.maxStepDistance_mm <= 0.0)
    {
        return false;
    }

    // 移動速度の上限 [mm/s]
    if (!std::isfinite(*limits.maxSpeed_mm_s) ||
        *limits.maxSpeed_mm_s <= 0.0)
    {
        return false;
    }

    // 加速度の上限 [mm/s^2]
    if (!std::isfinite(*limits.maxAcceleration_mm_s2) ||
        *limits.maxAcceleration_mm_s2 <= 0.0)
    {
        return false;
    }

    // 安全可動範囲の不正な設定値を拒否する。
    if (!validateReplayWorkspaceLimits(*limits.workspace))
    {
        return false;
    }

    return true;
}

// RAWデータの時刻・点数に関する事前安全性検査を行う。
// データおよび安全制限値の変更・自動補正は行わない。
// 座標・速度・加速度・音声の検査は別途行う。
static bool validateRawReplayTiming(
    const std::vector<MotionSample>& data,
    const ReplaySafetyLimits& limits)
{
    // 未設定・不正な安全制限値の使用を拒否する。
    if (!validateReplaySafetyLimits(limits))
    {
        return false;
    }

    // 点数を検査する。
    // front()やback()を使用する前に空データも排除する。
    if (data.size() < 2 ||
        data.size() > *limits.maxSampleCount)
    {
        return false;
    }

    // 開始時刻と時刻の単調増加を検査する。
    // CSV形式検査と同じ判定関数を再利用する。
    const MotionSample* previous = nullptr;

    for (const MotionSample& sample : data)
    {
        if (!validateCSVSampleTime(previous, sample))
        {
            return false;
        }

        if (previous != nullptr)
        {
            // 単調増加を確認した後に減算することで、
            // 符号なし整数のアンダーフローを防止する。
            const uint64_t interval_ms =
                sample.time_ms - previous->time_ms;

            // RAW専用の追加の最小間隔は設けない。
            if (interval_ms > *limits.maxRawInterval_ms)
            {
                return false;
            }
        }

        previous = &sample;
    }

    // 開始時刻が0msであるため、
    // 最終サンプルの時刻が記録時間に相当する。
    const uint64_t duration_ms = data.back().time_ms;

    if (duration_ms == 0 ||
        duration_ms > *limits.maxDuration_ms)
    {
        return false;
    }

    return true;
}

// リサンプリング後のデータの時刻・点数を検査する。
// データおよび安全制限値の変更・自動補正は行わない。
// 座標・速度・加速度・音声の検査は別途行う。
static bool validateResampledReplayTiming(
    const std::vector<MotionSample>& data,
    const ReplaySafetyLimits& limits)
{
    // 未設定・不正な安全制限値の使用を拒否する。
    if (!validateReplaySafetyLimits(limits))
    {
        return false;
    }

    // データ点数を検査する。
    if (data.size() < 2 ||
        data.size() > *limits.maxSampleCount)
    {
        return false;
    }

    // 開始時刻と時刻の単調増加を検査する。
    const MotionSample* previous = nullptr;

    for (const MotionSample& sample : data)
    {
        if (!validateCSVSampleTime(previous, sample))
        {
            return false;
        }

        if (previous != nullptr)
        {
            // 単調増加の確認後に減算する。
            const uint64_t interval_ms =
                sample.time_ms - previous->time_ms;

            // イベント発生時刻や終端時刻を保持するため、
            // リサンプリング間隔未満の間隔も許容する。
            if (interval_ms < 1 ||
                interval_ms > INTV_RESAMPLE_REPLAY_MS)
            {
                return false;
            }
        }

        previous = &sample;
    }

    // 開始時刻が0msなので、
    // 最終サンプルの時刻が記録時間に相当する。
    const uint64_t duration_ms = data.back().time_ms;

    if (duration_ms == 0 ||
        duration_ms > *limits.maxDuration_ms)
    {
        return false;
    }

    return true;
}

// Touchを使用せずにリサンプリング後の
// 時刻・点数検査を検証する。
static bool testResampledReplayTiming()
{
    // 試験専用の安全制限値。
    // RAW最大間隔を5msとし、リサンプリング後の
    // 最大間隔とは独立していることを確認する。
    const ReplaySafetyLimits validLimits{
        5,
        30,
        5,
        1.0,
        10.0,
        100.0,
       TEST_REPLAY_WORKSPACE
    };

    size_t passed = 0;
    size_t failed = 0;

    // 指定された時刻列から試験用データを生成する。
    const auto makeData = [](
        const std::vector<uint64_t>& times)
        {
            std::vector<MotionSample> data(times.size());

            for (size_t i = 0; i < times.size(); ++i)
            {
                data[i].time_ms = times[i];
            }

            return data;
        };

    // 期待結果と実際の検査結果を比較する。
    const auto check = [&](
        const char* name,
        const std::vector<uint64_t>& times,
        const ReplaySafetyLimits& limits,
        bool expected)
        {
            const auto data = makeData(times);

            const bool actual =
                validateResampledReplayTiming(data, limits);

            const bool ok = (actual == expected);

            fprintf(stderr, "T%02zu %s: %s\n",
                passed + failed + 1,
                name,
                ok ? "PASS" : "FAIL");

            if (ok)
                ++passed;
            else
                ++failed;
        };

    // 正常な等間隔・不等間隔データ。
    check("Valid regular intervals",
        { 0, 10, 20 }, validLimits, true);

    check("Valid variable intervals",
        { 0, 3, 10, 17, 20 }, validLimits, true);

    // データ点数と境界値。
    check("Empty data",
        {}, validLimits, false);

    check("Single sample",
        { 0 }, validLimits, false);

    check("Maximum sample count",
        { 0, 2, 4, 6, 8 }, validLimits, true);

    check("Excessive sample count",
        { 0, 2, 4, 6, 8, 10 }, validLimits, false);

    // 開始時刻と単調増加。
    check("Nonzero start time",
        { 1, 5, 10 }, validLimits, false);

    check("Duplicate timestamp",
        { 0, 5, 5 }, validLimits, false);

    check("Reversed timestamp",
        { 0, 8, 3 }, validLimits, false);

    // 記録時間と境界値。
    check("Duration below limit",
        { 0, 10, 20, 29 }, validLimits, true);

    check("Maximum duration",
        { 0, 10, 20, 30 }, validLimits, true);

    check("Excessive duration",
        { 0, 10, 20, 30, 31 }, validLimits, false);

    // サンプル間隔と境界値。
    check("Minimum positive interval",
        { 0, 1 }, validLimits, true);

    check("Maximum resampled interval",
        { 0, 10 }, validLimits, true);

    check("Excessive resampled interval",
        { 0, 11 }, validLimits, false);

    // RAW最大間隔が適用されないことを確認する。
    check("Independent of RAW interval limit",
        { 0, 6 }, validLimits, true);

    // イベント時刻・終端時刻に相当する短い間隔。
    check("Short intermediate and final intervals",
        { 0, 9, 10, 20, 21 }, validLimits, true);

    // 安全制限値の妥当性。
    ReplaySafetyLimits limits = validLimits;
    limits.maxSampleCount.reset();

    check("Unset sample count limit",
        { 0, 5 }, limits, false);

    limits = validLimits;
    limits.maxDuration_ms = 0;

    check("Invalid duration limit",
        { 0, 5 }, limits, false);

    check("Unconfigured production limits",
        { 0, 5 }, REPLAY_SAFETY_LIMITS, false);

    // 符号なし整数型の極端な時刻。
    const uint64_t maxTime =
        (std::numeric_limits<uint64_t>::max)();

    check("Extreme timestamp",
        { 0, maxTime }, validLimits, false);

    fprintf(stderr,
        "Resampled Replay timing tests: "
        "%zu passed, %zu failed\n",
        passed, failed);

    return failed == 0 && passed == 21;
}

// Touchを使用せずにRAWデータの時刻・点数検査を検証する。
// 試験用制限値は実機用制限値とは独立させる。
static bool testRawReplayTiming()
{
    const ReplaySafetyLimits validLimits{
        5,
        30,
        10,
        1.0,
        10.0,
        100.0,
        TEST_REPLAY_WORKSPACE
    };

    size_t passed = 0;
    size_t failed = 0;

    // 指定された時刻列から試験用データを生成する。
    const auto makeData = [](
        const std::vector<uint64_t>& times)
        {
            std::vector<MotionSample> data(times.size());

            for (size_t i = 0; i < times.size(); ++i)
            {
                data[i].time_ms = times[i];
            }

            return data;
        };

    // 期待結果と実際の検査結果を比較する。
    const auto check = [&](
        const char* name,
        const std::vector<uint64_t>& times,
        const ReplaySafetyLimits& limits,
        bool expected)
        {
            const auto data = makeData(times);

            const bool actual =
                validateRawReplayTiming(data, limits);

            const bool ok = (actual == expected);

            fprintf(stderr, "R%02zu %s: %s\n",
                passed + failed + 1,
                name,
                ok ? "PASS" : "FAIL");

            if (ok)
                ++passed;
            else
                ++failed;
        };

    // 正常な不等間隔データ。
    check("Valid variable intervals",
        { 0, 3, 8, 15 }, validLimits, true);

    // データ点数と境界値。
    check("Empty data",
        {}, validLimits, false);

    check("Single sample",
        { 0 }, validLimits, false);

    check("Maximum sample count",
        { 0, 2, 4, 6, 8 }, validLimits, true);

    check("Excessive sample count",
        { 0, 2, 4, 6, 8, 10 }, validLimits, false);

    // 開始時刻と単調増加。
    check("Nonzero start time",
        { 1, 5, 10 }, validLimits, false);

    check("Duplicate timestamp",
        { 0, 5, 5 }, validLimits, false);

    check("Reversed timestamp",
        { 0, 8, 3 }, validLimits, false);

    // 記録時間と境界値。
    check("Duration below limit",
        { 0, 10, 20, 29 }, validLimits, true);

    check("Maximum duration",
        { 0, 10, 20, 30 }, validLimits, true);

    check("Excessive duration",
        { 0, 10, 20, 30, 31 }, validLimits, false);

    // サンプル間隔と境界値。
    check("Minimum positive interval",
        { 0, 1 }, validLimits, true);

    check("Maximum RAW interval",
        { 0, 10 }, validLimits, true);

    check("Excessive RAW interval",
        { 0, 11 }, validLimits, false);

    // 安全制限値の妥当性。
    ReplaySafetyLimits limits = validLimits;
    limits.maxRawInterval_ms.reset();

    check("Unset RAW interval limit",
        { 0, 5 }, limits, false);

    limits = validLimits;
    limits.maxDuration_ms = 0;

    check("Invalid duration limit",
        { 0, 5 }, limits, false);

    check("Unconfigured production limits",
        { 0, 5 }, REPLAY_SAFETY_LIMITS, false);

    // 符号なし整数型の極端な時刻を検査する。
    const uint64_t maxTime =
        (std::numeric_limits<uint64_t>::max)();

    check("Extreme timestamp",
        { 0, maxTime }, validLimits, false);

    // 最初の間隔を許容する制限値を使用し、
    // 極端な逆転時刻でも単調増加検査で拒否する。
    limits = validLimits;
    limits.maxDuration_ms = maxTime;
    limits.maxRawInterval_ms = maxTime;

    check("Extreme reversed timestamp",
        { 0, maxTime, 1 }, limits, false);

    fprintf(stderr,
        "RAW Replay timing tests: %zu passed, %zu failed\n",
        passed, failed);

    return failed == 0 && passed == 19;
}

// Touchを使用せずに安全制限値の妥当性検査を検証する。
// 試験用の数値は実機の安全性を保証するものではない。
static bool testReplaySafetyLimits()
{
    // 単体試験専用の正常値。
    const ReplaySafetyLimits validLimits{
        100,
        1000,
        10,
        1.0,
        10.0,
        100.0,
        TEST_REPLAY_WORKSPACE
    };

    size_t passed = 0;
    size_t failed = 0;

    // 期待結果と実際の検査結果を比較する。
    const auto check = [&](
        const char* name,
        const ReplaySafetyLimits& limits,
        bool expected)
        {
            const bool actual =
                validateReplaySafetyLimits(limits);

            const bool ok = (actual == expected);

            fprintf(stderr, "S%02zu %s: %s\n",
                passed + failed + 1,
                name,
                ok ? "PASS" : "FAIL");

            if (ok)
                ++passed;
            else
                ++failed;
        };

    // 正常値の受理。
    check("Valid limits", validLimits, true);

    // 各必須項目の未設定を独立して検査する。
    ReplaySafetyLimits limits = validLimits;
    limits.maxSampleCount.reset();
    check("Unset sample count", limits, false);

    limits = validLimits;
    limits.maxDuration_ms.reset();
    check("Unset duration", limits, false);

    limits = validLimits;
    limits.maxRawInterval_ms.reset();
    check("Unset RAW interval", limits, false);

    limits = validLimits;
    limits.maxStepDistance_mm.reset();
    check("Unset step distance", limits, false);

    limits = validLimits;
    limits.maxSpeed_mm_s.reset();
    check("Unset speed", limits, false);

    limits = validLimits;
    limits.maxAcceleration_mm_s2.reset();
    check("Unset acceleration", limits, false);

    // 最大データ点数の異常値と境界値。
    limits = validLimits;
    limits.maxSampleCount = 0;
    check("Zero sample count", limits, false);

    limits.maxSampleCount = 1;
    check("One sample count", limits, false);

    limits.maxSampleCount = MAX_RESAMPLED_SAMPLES + 1;
    check("Excessive sample count", limits, false);

    limits.maxSampleCount = 2;
    check("Minimum sample count", limits, true);

    limits.maxSampleCount = MAX_RESAMPLED_SAMPLES;
    check("Maximum sample count", limits, true);

    // 時間制限値の異常値と境界値。
    limits = validLimits;
    limits.maxDuration_ms = 0;
    check("Zero duration", limits, false);

    limits.maxDuration_ms = 1;
    check("Minimum duration", limits, true);

    limits = validLimits;
    limits.maxRawInterval_ms = 0;
    check("Zero RAW interval", limits, false);

    limits.maxRawInterval_ms = 1;
    check("Minimum RAW interval", limits, true);

    // 浮動小数点型の不正値。
    const double invalidValues[] = {
        0.0,
        -1.0,
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()
    };

    const char* invalidNames[] = {
        "Zero",
        "Negative",
        "NaN",
        "Positive infinity",
        "Negative infinity"
    };

    for (size_t i = 0; i < 5; ++i)
    {
        std::string name;

        limits = validLimits;
        limits.maxStepDistance_mm = invalidValues[i];
        name = std::string(invalidNames[i]) + " step distance";
        check(name.c_str(), limits, false);

        limits = validLimits;
        limits.maxSpeed_mm_s = invalidValues[i];
        name = std::string(invalidNames[i]) + " speed";
        check(name.c_str(), limits, false);

        limits = validLimits;
        limits.maxAcceleration_mm_s2 = invalidValues[i];
        name = std::string(invalidNames[i]) + " acceleration";
        check(name.c_str(), limits, false);
    }

    // 安全可動範囲の未設定を拒否する。
    limits = validLimits;
    limits.workspace.reset();
    check("Unset workspace", limits, false);

    // 各軸の上下限を独立して検査する。
    const char* axisNames[] = { "X", "Y", "Z" };

    double ReplayWorkspace::* minMembers[] = {
        &ReplayWorkspace::minX_mm,
        &ReplayWorkspace::minY_mm,
        &ReplayWorkspace::minZ_mm
    };

    double ReplayWorkspace::* maxMembers[] = {
        &ReplayWorkspace::maxX_mm,
        &ReplayWorkspace::maxY_mm,
        &ReplayWorkspace::maxZ_mm
    };

    for (size_t axis = 0; axis < 3; ++axis)
    {
        // 上下限の一致。
        limits = validLimits;
        auto& workspace = *limits.workspace;
        workspace.*minMembers[axis] =
            workspace.*maxMembers[axis];

        std::string name =
            std::string("Equal workspace bounds ") +
            axisNames[axis];
        check(name.c_str(), limits, false);

        // 上下限の逆転。
        workspace.*minMembers[axis] += 1.0;
        name = std::string("Reversed workspace bounds ") +
            axisNames[axis];
        check(name.c_str(), limits, false);

        // 各上下限のNaN・正負の無限大。
        for (size_t i = 2; i < 5; ++i)
        {
            limits = validLimits;
            (*limits.workspace).*minMembers[axis] =
                invalidValues[i];

            name = std::string(invalidNames[i]) +
                " workspace min " + axisNames[axis];
            check(name.c_str(), limits, false);

            limits = validLimits;
            (*limits.workspace).*maxMembers[axis] =
                invalidValues[i];

            name = std::string(invalidNames[i]) +
                " workspace max " + axisNames[axis];
            check(name.c_str(), limits, false);
        }
    }

    // 実機用制限値が未設定の間は必ず拒否する。
    check(" Unconfigured production limits",
        REPLAY_SAFETY_LIMITS, false);

    fprintf(stderr,
        "Replay safety limits tests: %zu passed, %zu failed\n",
        passed, failed);

    return failed == 0 && passed == 57;
}

// Replay用データの全XYZ座標が有限値であるか検査する。
// RAWおよびリサンプリング後のデータに共通して使用する。
static bool validateReplayPositions(
    const std::vector<MotionSample>& data)
{
    // 空のデータは許可しない。
    if (data.empty())
    {
        return false;
    }

    // 全サンプルのXYZ座標を検査する。
    for (const MotionSample& sample : data)
    {
        for (int axis = 0; axis < 3; ++axis)
        {
            if (!std::isfinite(sample.position[axis]))
            {
                return false;
            }
        }
    }

    return true;
}

// 単一サンプルのXYZ座標が安全可動範囲内にあるか検査する。
// 境界上の座標を許容し、許容誤差による範囲拡張は行わない。
// 不正な可動範囲設定値および非有限座標は拒否する。
// 入力データの変更・自動補正は行わない。
static bool isPositionInReplayWorkspace(
    const MotionSample& sample,
    const ReplayWorkspace& workspace)
{
    if (!validateReplayWorkspaceLimits(workspace))
    {
        return false;
    }

    const double x = sample.position[0];
    const double y = sample.position[1];
    const double z = sample.position[2];

    if (!std::isfinite(x) ||
        !std::isfinite(y) ||
        !std::isfinite(z))
    {
        return false;
    }

    return
        x >= workspace.minX_mm &&
        x <= workspace.maxX_mm &&
        y >= workspace.minY_mm &&
        y <= workspace.maxY_mm &&
        z >= workspace.minZ_mm &&
        z <= workspace.maxZ_mm;
}

// 全サンプルが安全可動範囲内にあるか検査する。
// RAWおよびリサンプリング後のデータに共通して使用する。
// 軸平行直方体は凸集合であるため、隣接点間の
// 線形補間経路も幾何学的には範囲内に収まる。
// 入力データの変更・自動補正は行わない。
static bool validateReplayWorkspace(
    const std::vector<MotionSample>& data,
    const ReplaySafetyLimits& limits)
{
    // 未設定または不正な安全制限値を拒否する。
    if (!validateReplaySafetyLimits(limits))
    {
        return false;
    }

    // 空データを拒否する。
    if (data.empty())
    {
        return false;
    }

    // 全サンプルの座標を検査する。
    const ReplayWorkspace& workspace = *limits.workspace;

    for (const MotionSample& sample : data)
    {
        if (!isPositionInReplayWorkspace(sample, workspace))
        {
            return false;
        }
    }

    return true;
}

// 隣接サンプル間の3次元ユークリッド距離を検査する。
// 入力データの変更・自動補正は行わない。
static bool validateReplayStepDistance(
    const std::vector<MotionSample>& data,
    const ReplaySafetyLimits& limits)
{
    // 未設定または不正な安全制限値を拒否する。
    if (!validateReplaySafetyLimits(limits))
    {
        return false;
    }

    // 距離検査には最低2サンプルが必要。
    if (data.size() < 2)
    {
        return false;
    }

    // 距離計算前に全座標の有限性を確認する。
    if (!validateReplayPositions(data))
    {
        return false;
    }

    const double maxDistance = *limits.maxStepDistance_mm;

    for (size_t i = 1; i < data.size(); ++i)
    {
        const double dx =
            data[i].position[0] - data[i - 1].position[0];
        const double dy =
            data[i].position[1] - data[i - 1].position[1];
        const double dz =
            data[i].position[2] - data[i - 1].position[2];

        // 座標差の計算で生じたオーバーフローを拒否する。
        if (!std::isfinite(dx) ||
            !std::isfinite(dy) ||
            !std::isfinite(dz))
        {
            return false;
        }

        // 中間計算のオーバーフローを抑制するためhypotを使用。
        const double distance = std::hypot(dx, dy, dz);

        // 非有限値および上限超過を拒否する。
        // 上限と等しい距離および距離0は許可する。
        if (!std::isfinite(distance) ||
            distance > maxDistance)
        {
            return false;
        }
    }

    return true;
}

// 隣接サンプル間の速度ベクトルと時間間隔を計算する。
// 速度検査・加速度検査で共通使用する。
// 異常値を検出した場合はfalseを返す。
// 出力引数は計算成功時のみ更新する。
static bool calculateReplayVelocity(
    const MotionSample& previous,
    const MotionSample& current,
    double& dt_s,
    double& vx,
    double& vy,
    double& vz)
{
    // 符号なし整数の減算前に時刻を検査する。
    if (!validateCSVSampleTime(&previous, current))
    {
        return false;
    }

    const uint64_t dt_ms =
        current.time_ms - previous.time_ms;

    const double interval =
        static_cast<double>(dt_ms) / 1000.0;

    if (!std::isfinite(interval) || interval <= 0.0)
    {
        return false;
    }

    // 座標差の非有限値を拒否する。
    const double dx =
        current.position[0] - previous.position[0];
    const double dy =
        current.position[1] - previous.position[1];
    const double dz =
        current.position[2] - previous.position[2];

    if (!std::isfinite(dx) ||
        !std::isfinite(dy) ||
        !std::isfinite(dz))
    {
        return false;
    }

    // 速度成分をmm/s単位で計算する。
    const double x = dx / interval;
    const double y = dy / interval;
    const double z = dz / interval;

    if (!std::isfinite(x) ||
        !std::isfinite(y) ||
        !std::isfinite(z))
    {
        return false;
    }

    // 全検査に成功した場合のみ結果を返す。
    dt_s = interval;
    vx = x;
    vy = y;
    vz = z;

    return true;
}

// 隣接サンプル間の速度の大きさを検査する。
// RAW・リサンプリング済みデータの双方に使用可能。
// 入力データの変更・自動補正は行わない。
static bool validateReplaySpeed(
    const std::vector<MotionSample>& data,
    const ReplaySafetyLimits& limits)
{
    // 未設定または不正な安全制限値を拒否する。
    if (!validateReplaySafetyLimits(limits))
    {
        return false;
    }

    // 速度検査には最低2サンプルが必要。
    if (data.size() < 2)
    {
        return false;
    }

    // 全座標の有限性を確認する。
    if (!validateReplayPositions(data))
    {
        return false;
    }

    // 最初のサンプルの時刻を検査する。
    if (!validateCSVSampleTime(nullptr, data.front()))
    {
        return false;
    }

    const double maxSpeed = *limits.maxSpeed_mm_s;

    for (size_t  i = 1; i < data.size(); ++i)
    {
        const MotionSample& previous = data[i - 1];
        const MotionSample& current = data[i];

        // 共通関数で時間間隔と速度ベクトルを計算する。
        // 時刻異常・演算異常があれば拒否する。
        double dt_s = 0.0;
        double vx = 0.0;
        double vy = 0.0;
        double vz = 0.0;

        if (!calculateReplayVelocity(
            previous, current,
            dt_s, vx, vy, vz))
        {
            return false;
        }

        // 速度ベクトルの大きさを求める。
        const double speed = std::hypot(vx, vy, vz);

        // 非有限値および速度上限超過を拒否する。
        // 静止状態と上限一致は許可する。
        if (!std::isfinite(speed) ||
            speed > maxSpeed)
        {
            return false;
        }
    }

    return true;
}

// Replay軌道の内部加速度を検査する。
// 開始時・終了時の加減速は実行時制御で扱う。
static bool validateReplayAcceleration(
    const std::vector<MotionSample>& data,
    const ReplaySafetyLimits& limits)
{
    // 未設定または不正な安全制限値を拒否する。
    if (!validateReplaySafetyLimits(limits))
    {
        return false;
    }

    // 加速度検査には最低3サンプルが必要。
    if (data.size() < 3)
    {
        return false;
    }

    // 全座標の有限性を確認する。
    if (!validateReplayPositions(data))
    {
        return false;
    }

    // 開始時刻を検査する。
    if (!validateCSVSampleTime(nullptr, data.front()))
    {
        return false;
    }

    const double maxAcceleration =
        *limits.maxAcceleration_mm_s2;

    // 最初の区間の速度ベクトルを計算する。
    double previous_dt = 0.0;
    double previous_vx = 0.0;
    double previous_vy = 0.0;
    double previous_vz = 0.0;

    if (!calculateReplayVelocity(
        data[0], data[1],
        previous_dt,
        previous_vx, previous_vy, previous_vz))
    {
        return false;
    }

    for (size_t i = 2; i < data.size(); ++i)
    {
        // 次の区間の速度ベクトルを計算する。
        double dt = 0.0;
        double vx = 0.0;
        double vy = 0.0;
        double vz = 0.0;

        if (!calculateReplayVelocity(
            data[i - 1], data[i],
            dt, vx, vy, vz))
        {
            return false;
        }

        // 隣接する時間間隔の平均値を求める。
        // 不等間隔サンプリングにも対応する。
        const double mean_dt =
            previous_dt / 2.0 + dt / 2.0;

        if (!std::isfinite(mean_dt) || mean_dt <= 0.0)
        {
            return false;
        }

        // 速度ベクトルの差分を計算する。
        const double dvx = vx - previous_vx;
        const double dvy = vy - previous_vy;
        const double dvz = vz - previous_vz;

        // 速度差の演算オーバーフローを拒否する。
        if (!std::isfinite(dvx) ||
            !std::isfinite(dvy) ||
            !std::isfinite(dvz))
        {
            return false;
        }

        // XYZ加速度成分をmm/s^2単位で計算する。
        const double ax = dvx / mean_dt;
        const double ay = dvy / mean_dt;
        const double az = dvz / mean_dt;

        if (!std::isfinite(ax) ||
            !std::isfinite(ay) ||
            !std::isfinite(az))
        {
            return false;
        }

        // 加速度の大きさを求める。
        const double acceleration =
            std::hypot(ax, ay, az);

        // 非有限値および上限超過を拒否する。
        // 加速度ゼロと上限一致は許容する。
        if (!std::isfinite(acceleration) ||
            acceleration > maxAcceleration)
        {
            return false;
        }

        // 次の検査に備えて現在の区間を保持する。
        previous_dt = dt;
        previous_vx = vx;
        previous_vy = vy;
        previous_vz = vz;
    }

    return true;
}

// Replay加速度検査のオフライン単体試験。
// Touchの初期化・力覚出力は行わない。
static bool testReplayAcceleration()
{
    // 試験専用の制限値。実機には使用しない。
    const ReplaySafetyLimits limits{
    100, 1000, 10, 5.0, 100.0, 1000.0,
    TEST_REPLAY_WORKSPACE
    };

    const double nan =
        std::numeric_limits<double>::quiet_NaN();
    const double inf =
        std::numeric_limits<double>::infinity();
    const double largest =
        (std::numeric_limits<double>::max)();

    // 試験用サンプルを生成する。
    auto point = [](uint64_t t,
        double x,
        double y = 0.0,
        double z = 0.0)
        {
            MotionSample sample{};
            sample.time_ms = t;
            sample.position[0] = x;
            sample.position[1] = y;
            sample.position[2] = z;
            return sample;
        };

    int passed = 0;
    int failed = 0;

    auto check = [&](const char* name,
        bool actual,
        bool expected)
        {
            const bool ok = actual == expected;

            printf("%s: %s\n",
                name, ok ? "PASS" : "FAIL");

            if (ok)
                ++passed;
            else
                ++failed;
        };

    // 基本的な入力条件。
    check("A01 Empty",
        validateReplayAcceleration({}, limits), false);

    check("A02 Single sample",
        validateReplayAcceleration(
            { point(0, 0) }, limits), false);

    check("A03 Two samples",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0) }, limits), false);

    // 静止・等速運動。
    check("A04 Stationary",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0),
             point(200, 0) }, limits), true);

    check("A05 Constant velocity",
        validateReplayAcceleration(
            { point(0, 0), point(100, 1),
             point(200, 2) }, limits), true);

    // 加速度の上限判定。
    // 1秒間隔を使用し、境界値の丸め誤差を避ける。
    check("A06 Below limit",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 500) }, limits), true);

    check("A07 At limit",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 1000) }, limits), true);

    check("A08 Above limit",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 1001) }, limits), false);

    // 多次元の加速度ノルム。
    check("A09 Two-dimensional boundary",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 600, 800) }, limits), true);

    check("A10 Three-dimensional boundary",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 600, 480, 640) }, limits), true);

    check("A11 Three-dimensional excessive",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 700, 700, 700) }, limits), false);

    // 方向転換と減速。
    check("A12 Direction reversal",
        validateReplayAcceleration(
            { point(0, 0), point(100, 10),
             point(200, 0) }, limits), false);

    check("A13 Negative acceleration",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 1000),
             point(2000, 1000) }, limits), true);

    // 不等間隔サンプリング。
    check("A14 Unequal intervals constant velocity",
        validateReplayAcceleration(
            { point(0, 0), point(100, 1),
             point(300, 3) }, limits), true);

    check("A15 Unequal intervals below limit",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(3000, 2400) }, limits), true);

    check("A16 Unequal intervals above limit",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(3000, 3600) }, limits), false);

    check("A17 Excessive later interval",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 0), point(3000, 1001) },
            limits), false);

    // 時刻異常。
    check("A18 Nonzero initial time",
        validateReplayAcceleration(
            { point(1, 0), point(100, 0),
             point(200, 0) }, limits), false);

    check("A19 Duplicate timestamp",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0),
             point(100, 0) }, limits), false);

    check("A20 Reversed timestamp",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0),
             point(50, 0) }, limits), false);

    // 非有限座標。
    check("A21 NaN coordinate",
        validateReplayAcceleration(
            { point(0, 0), point(100, nan),
             point(200, 0) }, limits), false);

    check("A22 Positive infinity",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0, inf),
             point(200, 0) }, limits), false);

    check("A23 Negative infinity",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0, 0, -inf),
             point(200, 0) }, limits), false);

    // 演算オーバーフロー。
    check("A24 Coordinate difference overflow",
        validateReplayAcceleration(
            { point(0, -largest), point(1000, largest),
             point(2000, 0) }, limits), false);

    check("A25 Velocity component overflow",
        validateReplayAcceleration(
            { point(0, 0), point(1, largest),
             point(2, 0) }, limits), false);

    check("A26 Velocity difference overflow",
        validateReplayAcceleration(
            { point(0, 0), point(1000, largest),
             point(2000, 0) }, limits), false);

    check("A27 Acceleration component overflow",
        validateReplayAcceleration(
            { point(0, 0), point(1, 0),
             point(2, 1.0e305) }, limits), false);

    // ノルムのオーバーフロー。
    ReplaySafetyLimits wideLimits = limits;
    wideLimits.maxAcceleration_mm_s2 = largest;

    check("A28 Acceleration norm overflow",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, largest, largest, largest) },
            wideLimits), false);

    // 巨大でも有限な加速度ノルム。
    check("A29 Large finite acceleration",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 0),
             point(2000, 1.0e200, 1.0e200) },
            wideLimits), true);

    // 距離・速度の上限検査からの独立性。
    check("A30 Speed and distance independence",
        validateReplayAcceleration(
            { point(0, 0), point(1000, 1000),
             point(2000, 2000) }, limits), true);

    // 安全制限値の異常。
    ReplaySafetyLimits invalid = limits;
    invalid.maxAcceleration_mm_s2.reset();

    check("A31 Unset acceleration limit",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0),
             point(200, 0) }, invalid), false);

    invalid = limits;
    invalid.maxAcceleration_mm_s2 = 0.0;

    check("A32 Zero acceleration limit",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0),
             point(200, 0) }, invalid), false);

    invalid = limits;
    invalid.maxAcceleration_mm_s2 = nan;

    check("A33 NaN acceleration limit",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0),
             point(200, 0) }, invalid), false);

    check("A34 Production limits unset",
        validateReplayAcceleration(
            { point(0, 0), point(100, 0),
             point(200, 0) }, REPLAY_SAFETY_LIMITS),
        false);

    printf("Replay acceleration tests: %d passed, %d failed\n",
        passed, failed);

    return failed == 0 && passed == 34;
}

// Replay用速度検査のオフライン単体試験。
// Touchの初期化や力覚出力は行わない。
static bool testReplaySpeed()
{
    // 試験専用の制限値。実機には使用しない。
    const ReplaySafetyLimits limits{
    100, 1000, 10, 5.0, 100.0, 1000.0,
    TEST_REPLAY_WORKSPACE
    };

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    const double largest =
        (std::numeric_limits<double>::max)();

    int passed = 0;
    int failed = 0;

    // 試験用サンプルを生成する。
    const auto point = [](
        uint64_t time_ms,
        double x,
        double y = 0.0,
        double z = 0.0)
        {
            MotionSample sample{};
            sample.time_ms = time_ms;
            sample.position[0] = x;
            sample.position[1] = y;
            sample.position[2] = z;
            return sample;
        };

    // 実際の検査結果と期待値を比較する。
    const auto check = [&](
        const char* name,
        bool actual,
        bool expected)
        {
            const bool ok = actual == expected;

            printf("%s: %s\n",
                name, ok ? "PASS" : "FAIL");

            if (ok)
            {
                ++passed;
            }
            else
            {
                ++failed;
            }
        };

    // 基本動作。
    check("V01 Empty",
        validateReplaySpeed({}, limits), false);

    check("V02 Single sample",
        validateReplaySpeed({
            point(0, 0)
            }, limits), false);

    check("V03 Stationary",
        validateReplaySpeed({
            point(0, 0), point(10, 0)
            }, limits), true);

    check("V04 Below speed limit",
        validateReplaySpeed({
            point(0, 0), point(10, 0.5)
            }, limits), true);

    check("V05 At speed limit",
        validateReplaySpeed({
            point(0, 0), point(10, 1)
            }, limits), true);

    check("V06 Above speed limit",
        validateReplaySpeed({
            point(0, 0), point(10, 2)
            }, limits), false);

    // 多次元の速度ベクトル。
    check("V07 Two-dimensional boundary",
        validateReplaySpeed({
            point(0, 0), point(50, 3, 4)
            }, limits), true);

    check("V08 Three-dimensional boundary",
        validateReplaySpeed({
            point(0, 0), point(30, 2, 2, 1)
            }, limits), true);

    check("V09 Three-dimensional excessive",
        validateReplaySpeed({
            point(0, 0), point(10, 1, 1, 1)
            }, limits), false);

    check("V10 Negative direction",
        validateReplaySpeed({
            point(0, 0), point(10, -1)
            }, limits), true);

    // 時間間隔の影響。
    check("V11 Short interval",
        validateReplaySpeed({
            point(0, 0), point(1, 1)
            }, limits), false);

    check("V12 Long interval",
        validateReplaySpeed({
            point(0, 0), point(100, 1)
            }, limits), true);

    check("V13 Unequal intervals",
        validateReplaySpeed({
            point(0, 0),
            point(10, 0.5),
            point(30, 1.5)
            }, limits), true);

    check("V14 Excessive later interval",
        validateReplaySpeed({
            point(0, 0),
            point(10, 0.5),
            point(11, 1.5)
            }, limits), false);

    // 不正な時刻。
    check("V15 Nonzero initial time",
        validateReplaySpeed({
            point(1, 0), point(11, 1)
            }, limits), false);

    check("V16 Duplicate timestamp",
        validateReplaySpeed({
            point(0, 0), point(0, 0)
            }, limits), false);

    check("V17 Reversed timestamp",
        validateReplaySpeed({
            point(0, 0),
            point(10, 0),
            point(9, 0)
            }, limits), false);

    // 不正な座標。
    check("V18 NaN coordinate",
        validateReplaySpeed({
            point(0, 0), point(10, nan)
            }, limits), false);

    check("V19 Positive infinity",
        validateReplaySpeed({
            point(0, 0), point(10, 0, inf)
            }, limits), false);

    check("V20 Negative infinity",
        validateReplaySpeed({
            point(0, 0), point(10, 0, 0, -inf)
            }, limits), false);

    // 演算オーバーフロー。
    check("V21 Coordinate difference overflow",
        validateReplaySpeed({
            point(0, -largest),
            point(10, largest)
            }, limits), false);

    check("V22 Velocity component overflow",
        validateReplaySpeed({
            point(0, 0), point(1, largest)
            }, limits), false);

    check("V23 Velocity norm overflow",
        validateReplaySpeed({
            point(0, 0),
            point(1000, largest, largest, largest)
            }, limits), false);

    // 不必要な中間演算オーバーフローを回避できるか。
    ReplaySafetyLimits wideLimits = limits;
    wideLimits.maxSpeed_mm_s = largest;

    check("V24 Large finite velocity",
        validateReplaySpeed({
            point(0, 0),
            point(1000, 1.0e200, 1.0e200)
            }, wideLimits), true);

    // 距離検査とは独立していること。
    check("V25 Distance limit independence",
        validateReplaySpeed({
            point(0, 0), point(1000, 10)
            }, limits), true);

    // 浮動小数点数の境界。
    check("V26 Immediately below limit",
        validateReplaySpeed({
            point(0, 0),
            point(1000, std::nextafter(100.0, 0.0))
            }, limits), true);

    check("V27 Immediately above limit",
        validateReplaySpeed({
            point(0, 0),
            point(1000, std::nextafter(100.0, inf))
            }, limits), false);

    // 不正な安全制限値。
    ReplaySafetyLimits invalidLimits = limits;
    invalidLimits.maxSpeed_mm_s.reset();

    check("V28 Unset speed limit",
        validateReplaySpeed({
            point(0, 0), point(10, 0)
            }, invalidLimits), false);

    invalidLimits = limits;
    invalidLimits.maxSpeed_mm_s = 0.0;

    check("V29 Zero speed limit",
        validateReplaySpeed({
            point(0, 0), point(10, 0)
            }, invalidLimits), false);

    invalidLimits = limits;
    invalidLimits.maxSpeed_mm_s = nan;

    check("V30 NaN speed limit",
        validateReplaySpeed({
            point(0, 0), point(10, 0)
            }, invalidLimits), false);

    invalidLimits = limits;
    invalidLimits.maxAcceleration_mm_s2.reset();

    check("V31 Other limit unset",
        validateReplaySpeed({
            point(0, 0), point(10, 0)
            }, invalidLimits), false);

    check("V32 Production limits unset",
        validateReplaySpeed({
            point(0, 0), point(10, 0)
            }, REPLAY_SAFETY_LIMITS), false);

    printf(
        "Replay speed tests: %d passed, %d failed\n",
        passed, failed);

    return failed == 0 && passed == 32;
}

// 安全可動範囲検査のオフライン単体試験。
// 実機への接続および力覚出力は行わない。
static bool testReplayWorkspace()
{
    int passed = 0;
    int failed = 0;

    const ReplayWorkspace workspace =
        TEST_REPLAY_WORKSPACE;

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    auto point = [](double x, double y, double z)
        {
            MotionSample sample{};
            sample.position[0] = x;
            sample.position[1] = y;
            sample.position[2] = z;
            return sample;
        };

    auto check = [&](const char* name, bool result)
        {
            printf("W%02d %s: %s\n",
                passed + failed + 1,
                name, result ? "PASS" : "FAIL");

            if (result)
                ++passed;
            else
                ++failed;
        };

    const auto origin = point(0, 0, 0);

    // 直方体内部の座標。
    check("Origin",
        isPositionInReplayWorkspace(origin, workspace));

    check("Interior position",
        isPositionInReplayWorkspace(
            point(10, 20, 30), workspace));

    // 各軸について下限・内部・上限を組み合わせる。
    // 原点以外の26点で全境界面・辺・頂点を検査する。
    const double xs[] = {
        workspace.minX_mm, 0.0, workspace.maxX_mm
    };
    const double ys[] = {
        workspace.minY_mm, 0.0, workspace.maxY_mm
    };
    const double zs[] = {
        workspace.minZ_mm, 0.0, workspace.maxZ_mm
    };

    for (int x = 0; x < 3; ++x)
    {
        for (int y = 0; y < 3; ++y)
        {
            for (int z = 0; z < 3; ++z)
            {
                if (x == 1 && y == 1 && z == 1)
                    continue;

                char name[64];
                sprintf_s(name, sizeof(name),
                    "Boundary (%d,%d,%d)", x, y, z);

                check(name,
                    isPositionInReplayWorkspace(
                        point(xs[x], ys[y], zs[z]),
                        workspace));
            }
        }
    }

    // 各軸方向の範囲外座標と境界直外の座標。
    const double lower[] = {
        workspace.minX_mm,
        workspace.minY_mm,
        workspace.minZ_mm
    };
    const double upper[] = {
        workspace.maxX_mm,
        workspace.maxY_mm,
        workspace.maxZ_mm
    };

    for (int axis = 0; axis < 3; ++axis)
    {
        MotionSample sample = origin;
        char name[64];

        sample.position[axis] = lower[axis] - 1.0;
        sprintf_s(name, sizeof(name),
            "Below lower bound axis %d", axis);
        check(name,
            !isPositionInReplayWorkspace(sample, workspace));

        sample.position[axis] = upper[axis] + 1.0;
        sprintf_s(name, sizeof(name),
            "Above upper bound axis %d", axis);
        check(name,
            !isPositionInReplayWorkspace(sample, workspace));

        sample.position[axis] =
            std::nextafter(lower[axis], -inf);
        sprintf_s(name, sizeof(name),
            "Immediately below bound axis %d", axis);
        check(name,
            !isPositionInReplayWorkspace(sample, workspace));

        sample.position[axis] =
            std::nextafter(upper[axis], inf);
        sprintf_s(name, sizeof(name),
            "Immediately above bound axis %d", axis);
        check(name,
            !isPositionInReplayWorkspace(sample, workspace));
    }

    // 各座標成分のNaN・正負の無限大。
    const double invalidValues[] = { nan, inf, -inf };

    for (int axis = 0; axis < 3; ++axis)
    {
        for (int i = 0; i < 3; ++i)
        {
            MotionSample sample = origin;
            sample.position[axis] = invalidValues[i];

            char name[64];
            sprintf_s(name, sizeof(name),
                "Nonfinite coordinate axis %d type %d",
                axis, i);

            check(name,
                !isPositionInReplayWorkspace(sample, workspace));
        }
    }

    // 不正な可動範囲設定値を直接渡した場合も拒否する。
    double ReplayWorkspace::* minMembers[] = {
        &ReplayWorkspace::minX_mm,
        &ReplayWorkspace::minY_mm,
        &ReplayWorkspace::minZ_mm
    };

    double ReplayWorkspace::* maxMembers[] = {
        &ReplayWorkspace::maxX_mm,
        &ReplayWorkspace::maxY_mm,
        &ReplayWorkspace::maxZ_mm
    };

    for (int axis = 0; axis < 3; ++axis)
    {
        ReplayWorkspace invalid = workspace;
        char name[64];

        invalid.*minMembers[axis] =
            invalid.*maxMembers[axis];

        sprintf_s(name, sizeof(name),
            "Equal bounds axis %d", axis);
        check(name,
            !isPositionInReplayWorkspace(origin, invalid));

        invalid.*minMembers[axis] += 1.0;

        sprintf_s(name, sizeof(name),
            "Reversed bounds axis %d", axis);
        check(name,
            !isPositionInReplayWorkspace(origin, invalid));

        for (int i = 0; i < 3; ++i)
        {
            invalid = workspace;
            invalid.*minMembers[axis] = invalidValues[i];

            sprintf_s(name, sizeof(name),
                "Nonfinite lower bound axis %d type %d",
                axis, i);
            check(name,
                !isPositionInReplayWorkspace(origin, invalid));

            invalid = workspace;
            invalid.*maxMembers[axis] = invalidValues[i];

            sprintf_s(name, sizeof(name),
                "Nonfinite upper bound axis %d type %d",
                axis, i);
            check(name,
                !isPositionInReplayWorkspace(origin, invalid));
        }
    }

    // 全サンプル検査用の仮設定値。
    // 実機用の安全制限値ではない。
    const ReplaySafetyLimits limits{
        100, 1000, 10, 5.0, 100.0, 1000.0,
        workspace
    };

    const auto inside = point(10, 20, 30);
    const auto outside = point(
        workspace.maxX_mm + 1.0, 0, 0);

    check("Empty data",
        !validateReplayWorkspace({}, limits));

    check("Single inside sample",
        validateReplayWorkspace({ origin }, limits));

    check("All samples inside",
        validateReplayWorkspace(
            { origin, inside, origin }, limits));

    check("Boundary endpoints",
        validateReplayWorkspace({
            point(xs[0], ys[0], zs[0]),
            point(xs[2], ys[2], zs[2])
            }, limits));

    check("First sample outside",
        !validateReplayWorkspace(
            { outside, origin, inside }, limits));

    check("Middle sample outside",
        !validateReplayWorkspace(
            { origin, outside, inside }, limits));

    check("Last sample outside",
        !validateReplayWorkspace(
            { origin, inside, outside }, limits));

    check("Nonfinite sample",
        !validateReplayWorkspace(
            { origin, point(0, nan, 0) }, limits));

    ReplaySafetyLimits invalidLimits = limits;
    invalidLimits.workspace.reset();

    check("Unset workspace",
        !validateReplayWorkspace(
            { origin }, invalidLimits));

    invalidLimits = limits;
    invalidLimits.workspace->minX_mm =
        invalidLimits.workspace->maxX_mm;

    check("Invalid workspace",
        !validateReplayWorkspace(
            { origin }, invalidLimits));

    printf("Replay workspace tests: %d passed, %d failed\n",
        passed, failed);

    return failed == 0 && passed == 83;
}

// Replay用座標・隣接サンプル間距離のオフライン単体試験。
// Touchの初期化や力覚出力は行わない。
static bool testReplayGeometry()
{
    int passed = 0;
    int failed = 0;

    // 試験専用の制限値。実機用の安全制限値ではない。
    const ReplaySafetyLimits limits{
    100, 1000, 10, 5.0, 100.0, 1000.0,
    TEST_REPLAY_WORKSPACE
    };

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    const double largest =
        (std::numeric_limits<double>::max)();

    // 指定したXYZ座標を持つ試験用サンプルを生成する。
    auto point = [](double x, double y, double z)
        {
            MotionSample sample{};
            sample.position[0] = x;
            sample.position[1] = y;
            sample.position[2] = z;
            return sample;
        };

    // 試験結果を集計する。
    auto check = [&](const char* name, bool result)
        {
            printf("%s: %s\n", name, result ? "PASS" : "FAIL");

            if (result)
            {
                ++passed;
            }
            else
            {
                ++failed;
            }
        };

    const auto origin = point(0.0, 0.0, 0.0);

    // 座標の有限性検査。
    check("G01 Empty positions",
        !validateReplayPositions({}));

    check("G02 Single finite position",
        validateReplayPositions({ origin }));

    check("G03 Multiple finite positions",
        validateReplayPositions({
            origin, point(1, 2, 3)
            }));

    check("G04 Largest finite coordinates",
        validateReplayPositions({
            point(largest, -largest, largest)
            }));

    check("G05 X coordinate: NaN",
        !validateReplayPositions({ point(nan, 0, 0) }));

    check("G06 X coordinate: positive infinity",
        !validateReplayPositions({ point(inf, 0, 0) }));

    check("G07 X coordinate: negative infinity",
        !validateReplayPositions({ point(-inf, 0, 0) }));

    check("G08 Y coordinate: NaN",
        !validateReplayPositions({ point(0, nan, 0) }));

    check("G09 Y coordinate: positive infinity",
        !validateReplayPositions({ point(0, inf, 0) }));

    check("G10 Y coordinate: negative infinity",
        !validateReplayPositions({ point(0, -inf, 0) }));

    check("G11 Z coordinate: NaN",
        !validateReplayPositions({ point(0, 0, nan) }));

    check("G12 Z coordinate: positive infinity",
        !validateReplayPositions({ point(0, 0, inf) }));

    check("G13 Z coordinate: negative infinity",
        !validateReplayPositions({ point(0, 0, -inf) }));

    // 隣接サンプル間距離の基本検査。
    check("G14 Empty distance data",
        !validateReplayStepDistance({}, limits));

    check("G15 Single distance sample",
        !validateReplayStepDistance({ origin }, limits));

    check("G16 Repeated position",
        validateReplayStepDistance({
            origin, origin
            }, limits));

    check("G17 Distance below limit",
        validateReplayStepDistance({
            origin, point(4, 0, 0)
            }, limits));

    check("G18 Distance at limit",
        validateReplayStepDistance({
            origin, point(5, 0, 0)
            }, limits));

    check("G19 Distance above limit",
        !validateReplayStepDistance({
            origin, point(6, 0, 0)
            }, limits));

    // 多次元距離と方向の検査。
    check("G20 Two-dimensional distance at limit",
        validateReplayStepDistance({
            origin, point(3, 4, 0)
            }, limits));

    check("G21 Three-dimensional distance below limit",
        validateReplayStepDistance({
            origin, point(2, 2, 1)
            }, limits));

    check("G22 Three-dimensional distance above limit",
        !validateReplayStepDistance({
            origin, point(3, 3, 3)
            }, limits));

    check("G23 Negative direction",
        validateReplayStepDistance({
            origin, point(-5, 0, 0)
            }, limits));

    // 浮動小数点数の境界値検査。
    check("G24 Distance just below limit",
        validateReplayStepDistance({
            origin,
            point(std::nextafter(5.0, 0.0), 0, 0)
            }, limits));

    check("G25 Distance just above limit",
        !validateReplayStepDistance({
            origin,
            point(std::nextafter(5.0, inf), 0, 0)
            }, limits));

    // 全隣接区間が検査されることを確認する。
    check("G26 Multiple valid steps",
        validateReplayStepDistance({
            origin, point(5, 0, 0), point(10, 0, 0)
            }, limits));

    check("G27 Invalid later step",
        !validateReplayStepDistance({
            origin, point(1, 0, 0), point(7, 0, 0)
            }, limits));

    check("G28 Nonfinite coordinate in distance data",
        !validateReplayStepDistance({
            origin, point(nan, 0, 0)
            }, limits));

    // オーバーフロー検査専用の制限値。
    ReplaySafetyLimits wideLimits = limits;
    wideLimits.maxStepDistance_mm = largest;

    check("G29 Coordinate difference overflow",
        !validateReplayStepDistance({
            point(-largest, 0, 0),
            point(largest, 0, 0)
            }, wideLimits));

    check("G30 Distance overflow",
        !validateReplayStepDistance({
            origin, point(largest, largest, largest)
            }, wideLimits));

    check("G31 Large finite distance",
        validateReplayStepDistance({
            origin, point(1e200, 1e200, 0)
            }, wideLimits));

    // 不正な安全制限値を拒否することを確認する。
    ReplaySafetyLimits invalid = limits;
    invalid.maxStepDistance_mm.reset();

    check("G32 Unset distance limit",
        !validateReplayStepDistance({
            origin, origin
            }, invalid));

    invalid = limits;
    invalid.maxStepDistance_mm = 0.0;

    check("G33 Zero distance limit",
        !validateReplayStepDistance({
            origin, origin
            }, invalid));

    invalid = limits;
    invalid.maxStepDistance_mm = nan;

    check("G34 NaN distance limit",
        !validateReplayStepDistance({
            origin, origin
            }, invalid));

    invalid = limits;
    invalid.maxSpeed_mm_s.reset();

    check("G35 Other safety limit unset",
        !validateReplayStepDistance({
            origin, origin
            }, invalid));

    // 実機用制限値が未設定の場合は必ず拒否する。
    check("G36 Production limits unset",
        !validateReplayStepDistance({
            origin, origin
            }, REPLAY_SAFETY_LIMITS));

    printf("Replay geometry tests: %d passed, %d failed\n",
        passed, failed);

    return failed == 0 && passed == 36;
}

// RAWおよびリサンプリング後の音声適合性を検査する。
// 初期Replayでは無音と既定の固定音声のみを許容する。
// データの変更・自動補正は行わない。
static bool validateReplayAudio(
    const std::vector<MotionSample>& data,
    const MotionCSVMetadata& metadata,
    const MotionCSVColumns& columns)
{
    constexpr double supportedFrequency = 440.0;
    constexpr double supportedAmplitude = 3000.0 / 32767.0;

    if (data.empty())
    {
        return false;
    }

    const bool hasFrequency = columns.audio_freq_hz >= 0;
    const bool hasAmplitude = columns.audio_amplitude >= 0;

    // 音声情報が存在する場合はゼロ次ホールドに限定する。
    if (hasFrequency || hasAmplitude)
    {
        if (metadata.interpolation_audio_freq != "hold" ||
            metadata.interpolation_audio_amplitude != "hold")
        {
            return false;
        }
    }

    for (const MotionSample& sample : data)
    {
        const double frequency = sample.audio_freq_hz;
        const double amplitude = sample.audio_amplitude;

        // NaN・無限大を拒否する。
        if (!std::isfinite(frequency) ||
            !std::isfinite(amplitude))
        {
            return false;
        }

        // 省略された列の値は0でなければならない。
        if ((!hasFrequency && frequency != 0.0) ||
            (!hasAmplitude && amplitude != 0.0))
        {
            return false;
        }

        // 無音状態。
        if (frequency == 0.0 && amplitude == 0.0)
        {
            continue;
        }

        // 既定の固定音声。
        // CSV保存時にdoubleの復元精度を確保しているため、
        // 許容誤差を設けず完全一致で比較する。
        if (frequency == supportedFrequency &&
            amplitude == supportedAmplitude)
        {
            continue;
        }

        // 現行Replayが対応していない音声状態を拒否する。
        return false;
    }

    return true;
}

// Replay音声適合性検査のオフライン単体試験。
// Touchおよび音声出力デバイスは使用しない。
static bool testReplayAudio()
{
    constexpr double amplitude = 3000.0 / 32767.0;

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    const MotionCSVMetadata metadata{};

    MotionCSVColumns bothColumns{};
    bothColumns.audio_freq_hz = 4;
    bothColumns.audio_amplitude = 5;

    MotionCSVColumns frequencyOnly = bothColumns;
    frequencyOnly.audio_amplitude = -1;

    MotionCSVColumns amplitudeOnly = bothColumns;
    amplitudeOnly.audio_freq_hz = -1;

    const MotionCSVColumns noColumns{};

    MotionCSVMetadata linearFrequency = metadata;
    linearFrequency.interpolation_audio_freq = "linear";

    MotionCSVMetadata linearAmplitude = metadata;
    linearAmplitude.interpolation_audio_amplitude = "linear";

    MotionCSVMetadata invalidMetadata = metadata;
    invalidMetadata.interpolation_audio_freq = "unknown";

    // 試験用サンプルを生成する。
    auto makeSample = [](double f, double a)
        {
            MotionSample sample{};
            sample.audio_freq_hz = f;
            sample.audio_amplitude = a;
            return sample;
        };

    const MotionSample silence = makeSample(0.0, 0.0);
    const MotionSample tone = makeSample(440.0, amplitude);

    size_t passed = 0;
    size_t failed = 0;

    // 検査結果と期待値を比較する。
    auto check = [&](
        const char* name,
        const std::vector<MotionSample>& data,
        const MotionCSVMetadata& md,
        const MotionCSVColumns& columns,
        bool expected)
        {
            const bool result =
                validateReplayAudio(data, md, columns);

            const bool ok = result == expected;

            fprintf(stderr, "A%02zu %s: %s\n",
                passed + failed + 1,
                name,
                ok ? "PASS" : "FAIL");

            if (ok)
                ++passed;
            else
                ++failed;
        };

    // 正常系。
    check("Silence", { silence },
        metadata, bothColumns, true);

    check("Fixed tone", { tone },
        metadata, bothColumns, true);

    check("Audio transitions", { silence, tone, silence },
        metadata, bothColumns, true);

    // 空データ。
    check("Empty data", {},
        metadata, bothColumns, false);

    // 非対応の音声状態。
    check("Frequency without amplitude",
        { makeSample(440.0, 0.0) },
        metadata, bothColumns, false);

    check("Amplitude without frequency",
        { makeSample(0.0, amplitude) },
        metadata, bothColumns, false);

    check("Unsupported frequency",
        { makeSample(441.0, amplitude) },
        metadata, bothColumns, false);

    check("Unsupported amplitude",
        { makeSample(440.0, 0.1) },
        metadata, bothColumns, false);

    check("Rounded amplitude",
        { makeSample(440.0, 0.09156) },
        metadata, bothColumns, false);

    check("Negative frequency",
        { makeSample(-440.0, amplitude) },
        metadata, bothColumns, false);

    check("Negative amplitude",
        { makeSample(440.0, -amplitude) },
        metadata, bothColumns, false);

    check("Excessive amplitude",
        { makeSample(440.0, 1.1) },
        metadata, bothColumns, false);

    // 非有限値。
    check("NaN frequency",
        { makeSample(nan, amplitude) },
        metadata, bothColumns, false);

    check("NaN amplitude",
        { makeSample(440.0, nan) },
        metadata, bothColumns, false);

    check("Positive infinite frequency",
        { makeSample(inf, amplitude) },
        metadata, bothColumns, false);

    check("Negative infinite frequency",
        { makeSample(-inf, amplitude) },
        metadata, bothColumns, false);

    check("Positive infinite amplitude",
        { makeSample(440.0, inf) },
        metadata, bothColumns, false);

    check("Negative infinite amplitude",
        { makeSample(440.0, -inf) },
        metadata, bothColumns, false);

    // 音声列の省略。
    check("Both columns absent", { silence },
        metadata, noColumns, true);

    check("Frequency column only", { silence },
        metadata, frequencyOnly, true);

    check("Amplitude column only", { silence },
        metadata, amplitudeOnly, true);

    check("Unexpected frequency in absent column",
        { tone }, metadata, amplitudeOnly, false);

    check("Unexpected amplitude in absent column",
        { tone }, metadata, frequencyOnly, false);

    check("Unexpected tone without columns",
        { tone }, metadata, noColumns, false);

    check("Nonzero frequency with amplitude omitted",
        { makeSample(440.0, 0.0) },
        metadata, frequencyOnly, false);

    check("Nonzero amplitude with frequency omitted",
        { makeSample(0.0, amplitude) },
        metadata, amplitudeOnly, false);

    // 補間方式。
    check("Linear frequency interpolation", { tone },
        linearFrequency, bothColumns, false);

    check("Linear amplitude interpolation", { tone },
        linearAmplitude, bothColumns, false);

    check("Linear interpolation with silence", { silence },
        linearFrequency, bothColumns, false);

    check("Linear interpolation without audio columns",
        { silence }, linearFrequency, noColumns, true);

    check("Unsupported interpolation", { tone },
        invalidMetadata, bothColumns, false);

    // ボタン状態と音声状態の独立性。
    MotionSample silentButtonPressed = silence;
    silentButtonPressed.buttons = 2;

    check("Silence with button pressed",
        { silentButtonPressed },
        metadata, bothColumns, true);

    MotionSample toneButtonReleased = tone;
    toneButtonReleased.buttons = 0;

    check("Tone with button released",
        { toneButtonReleased },
        metadata, bothColumns, true);

    // 後続サンプルの異常も拒否する。
    check("Invalid later sample",
        { silence, tone, makeSample(441.0, amplitude) },
        metadata, bothColumns, false);

    // 完全一致比較の境界。
    check("Adjacent floating-point amplitude",
        { makeSample(440.0, std::nextafter(amplitude, inf)) },
        metadata, bothColumns, false);

    check("Adjacent floating-point frequency",
        { makeSample(std::nextafter(440.0, inf), amplitude) },
        metadata, bothColumns, false);

    check("Negative zero",
        { makeSample(-0.0, -0.0) },
        metadata, bothColumns, true);

    fprintf(stderr,
        "Replay audio tests: %zu passed, %zu failed\n",
        passed, failed);

    return failed == 0 && passed == 37;
}

// Replay用データの準備と安全性検査を統括する。
// 必要な検査がすべて合格した場合のみtrueを返す。
// この関数は実機再生の許可を行わない。
static bool prepareReplayData(
    const char* filename,
    const ReplaySafetyLimits& limits) {
    // 以前の検査結果と再生許可を無効化する。
    ReplayDataValidated = false;
    ReplayReady = false;

    // 安全制限値が未設定または不正な場合は、
    // CSV読み込みに進まず準備処理を中止する。
    if (!validateReplaySafetyLimits(limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "Replay用安全制限値が未設定または不正です。"
            : "Replay safety limits are unset or invalid.");

        return false;
    }

    // CSV読み込みと形式検査を行う。
    if (!readMotionCSV(filename))
    {
        return false;
    }

    // RAW時刻・点数・総時間を検査する。
    // 加速度検査に必要な最低3点を要求する。
    if (rawData.size() < 3 ||
        !validateRawReplayTiming(rawData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "RAW時刻・点数・総時間の安全検査に失敗しました。"
            : "RAW validation failed: timing, sample count or duration.");

        return false;
    }

    // RAW音出力の適合性を検査する。
    if (!validateReplayAudio(rawData, rawMetadata, rawColumns))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "RAW音出力の適合性検査に失敗しました。"
            : "RAW validation failed: unsupported audio.");

        return false;
    }

    // RAW座標の有限性を検査する。
    if (!validateReplayPositions(rawData))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "RAW座標の有限性検査に失敗しました。"
            : "RAW validation failed: invalid coordinates.");

        return false;
    }

    // RAW座標が安全可動範囲内にあることを確認する。
    if (!validateReplayWorkspace(rawData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "RAW座標が安全可動範囲外です。"
            : "RAW validation failed: workspace limit.");

        return false;
    }

    // RAW隣接点間距離を検査する。
    if (!validateReplayStepDistance(rawData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "RAW隣接点間距離の安全検査に失敗しました。"
            : "RAW validation failed: step distance.");

        return false;
    }

    // RAW移動速度を検査する。
    if (!validateReplaySpeed(rawData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "RAW移動速度の安全検査に失敗しました。"
            : "RAW validation failed: speed.");

        return false;
    }

    // RAW加速度を検査する。
    if (!validateReplayAcceleration(rawData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "RAW加速度の安全検査に失敗しました。"
            : "RAW validation failed: acceleration.");

        return false;
    }

    // Replay用データを生成する。
    if (!resampleReplayData())
    {
        return false;
    }

    // リサンプリング後の時刻・点数・総時間を検査する。
    // 加速度検査に必要な最低3点を要求する。
    if (replayData.size() < 3 ||
        !validateResampledReplayTiming(replayData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "リサンプリング後の時刻・点数・総時間の安全検査に失敗しました。"
            : "Resampled validation failed: timing, sample count or duration.");

        return false;
    }

    // リサンプリング後の音出力適合性を検査する。
    if (!validateReplayAudio(replayData, rawMetadata, rawColumns))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "リサンプリング後の音出力の適合性検査に失敗しました。"
            : "Resampled validation failed: unsupported audio.");

        return false;
    }

    // リサンプリング後の座標の有限性を検査する。
    if (!validateReplayPositions(replayData))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "リサンプリング後の座標の有限性検査に失敗しました。"
            : "Resampled validation failed: invalid coordinates.");

        return false;
    }

    // リサンプリング後の座標が安全可動範囲内にあることを確認する。
    if (!validateReplayWorkspace(replayData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "リサンプリング後の座標が安全可動範囲外です。"
            : "Resampled validation failed: workspace limit.");

        return false;
    }

    // リサンプリング後の隣接点間距離を検査する。
    if (!validateReplayStepDistance(replayData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "リサンプリング後の隣接点間距離の安全検査に失敗しました。"
            : "Resampled validation failed: step distance.");

        return false;
    }

    // リサンプリング後の移動速度を検査する。
    if (!validateReplaySpeed(replayData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "リサンプリング後の移動速度の安全検査に失敗しました。"
            : "Resampled validation failed: speed.");

        return false;
    }

    // リサンプリング後の加速度を検査する。
    if (!validateReplayAcceleration(replayData, limits))
    {
        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "リサンプリング後の加速度の安全検査に失敗しました。"
            : "Resampled validation failed: acceleration.");

        return false;
    }

    // 全安全検査に合格したことを記録する。
    // データ検査合格は実機Replayの許可を意味しない。
    ReplayDataValidated = true;
    ReplayReady = false;

    fprintf(stderr, "%s\n",
        strcmp(Language, "ja") == 0
        ? "Replayデータの安全検査に合格しました。"
        : "Replay data passed safety validation.");

    return true;
}

// Touchを使用せずにReplay準備処理を検証する。
// 全試験に合格した場合のみtrueを返す。
static bool testPrepareReplayData()
{
    // P13: Replay状態管理機構の初期状態を検証する。
    const bool passed13 =
        replayState.dataLifetime ==
        ReplayDataLifetime::Unpublished &&
        replayState.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Idle &&
        replayState.publishedSession.load(
            std::memory_order_seq_cst) == 0 &&
        replayState.startSession.load(
            std::memory_order_seq_cst) == 0 &&
        replayState.playSession.load(
            std::memory_order_seq_cst) == 0 &&
        replayState.stopSession.load(
            std::memory_order_seq_cst) == 0 &&
        replayState.releasedSession.load(
            std::memory_order_seq_cst) == 0 &&
        !ReplayDataValidated &&
        !ReplayReady;

    fprintf(stderr, "P13 Initial Replay state: %s\n",
        passed13 ? "PASS" : "FAIL");

    // P14: データ寿命状態に応じた変更可否を検証する。
    // 実機制御用の状態に影響しない独立した試験用変数を使用する。
    ReplayStateManagement testState;

    const bool unpublishedModifiable =
        testState.canModifyData();

    testState.dataLifetime =
        ReplayDataLifetime::Published;

    const bool publishedProtected =
        !testState.canModifyData();

    testState.dataLifetime =
        ReplayDataLifetime::Quarantined;

    const bool quarantinedProtected =
        !testState.canModifyData();

    const bool passed14 =
        unpublishedModifiable &&
        publishedProtected &&
        quarantinedProtected;

    fprintf(stderr, "P14 Replay data modification guard: %s\n",
        passed14 ? "PASS" : "FAIL");

    // P15: データ公開時の正常遷移と不正遷移の拒否。
    ReplayStateManagement publishState;

    // 安全性検査不合格時は公開を拒否する。
    const bool invalidPublishRejected =
        !publishState.tryPublishData(false) &&
        publishState.canModifyData();

    // 安全性検査合格時は公開を許可する。
    const bool validPublishAccepted =
        publishState.tryPublishData(true) &&
        publishState.dataLifetime ==
        ReplayDataLifetime::Published &&
        !publishState.canModifyData();

    // 公開済みデータの再公開を拒否する。
    const bool duplicatePublishRejected =
        !publishState.tryPublishData(true) &&
        publishState.dataLifetime ==
        ReplayDataLifetime::Published &&
        !publishState.canModifyData();

    // 隔離状態からの公開を拒否する。
    ReplayStateManagement quarantineState;
    quarantineState.dataLifetime =
        ReplayDataLifetime::Quarantined;

    const bool quarantinedPublishRejected =
        !quarantineState.tryPublishData(true) &&
        quarantineState.dataLifetime ==
        ReplayDataLifetime::Quarantined &&
        !quarantineState.canModifyData();

    const bool passed15 =
        invalidPublishRejected &&
        validPublishAccepted &&
        duplicatePublishRejected &&
        quarantinedPublishRejected;

    fprintf(stderr, "P15 Replay data publication transition: %s\n",
        passed15 ? "PASS" : "FAIL");

    // P16: 参照終了確認に基づく凍結解除。
    ReplayStateManagement releaseState;

    // 未公開状態からの解除を拒否する。
    const bool unpublishedReleaseRejected =
        !releaseState.tryReleaseData() &&
        releaseState.canModifyData();

    // 正常に公開する。
    const bool releaseTestPublished =
        releaseState.tryPublishData(true) &&
        releaseState.publishedSession.load(
            std::memory_order_seq_cst) == 1;

    // 参照終了通知がない場合は解除を拒否する。
    const bool unconfirmedReleaseRejected =
        !releaseState.tryReleaseData() &&
        releaseState.dataLifetime ==
        ReplayDataLifetime::Published &&
        !releaseState.canModifyData();

    // 異なるセッションの参照終了通知を模擬する。
    releaseState.releasedSession.store(
        2, std::memory_order_seq_cst);

    const bool mismatchedReleaseRejected =
        !releaseState.tryReleaseData() &&
        releaseState.dataLifetime ==
        ReplayDataLifetime::Published &&
        !releaseState.canModifyData();

    // 正しいセッションの参照終了通知を模擬する。
    releaseState.releasedSession.store(
        1, std::memory_order_seq_cst);

    const bool matchingReleaseAccepted =
        releaseState.tryReleaseData() &&
        releaseState.canModifyData();

    // 凍結解除後も同一プロセス内の再公開を拒否する。
    const bool republishRejected =
        !releaseState.tryPublishData(true) &&
        releaseState.canModifyData() &&
        releaseState.publishedSession.load(
            std::memory_order_seq_cst) == 1;

    const bool passed16 =
        unpublishedReleaseRejected &&
        releaseTestPublished &&
        unconfirmedReleaseRejected &&
        mismatchedReleaseRejected &&
        matchingReleaseAccepted &&
        republishRejected;

    fprintf(stderr, "P16 Replay data release transition: %s\n",
        passed16 ? "PASS" : "FAIL");

    // P17: 隔離状態への遷移と参照終了確認による復帰。
    ReplayStateManagement isolationState;

    // 未公開状態からの隔離を拒否する。
    const bool unpublishedQuarantineRejected =
        !isolationState.tryQuarantineData() &&
        isolationState.canModifyData();

    // 正常に公開する。
    const bool isolationTestPublished =
        isolationState.tryPublishData(true);

    // 公開済みデータを隔離する。
    const bool quarantineAccepted =
        isolationState.tryQuarantineData() &&
        isolationState.dataLifetime ==
        ReplayDataLifetime::Quarantined &&
        !isolationState.canModifyData();

    // 重複隔離を拒否する。
    const bool duplicateQuarantineRejected =
        !isolationState.tryQuarantineData() &&
        isolationState.dataLifetime ==
        ReplayDataLifetime::Quarantined &&
        !isolationState.canModifyData();

    // 隔離中の再公開を拒否する。
    const bool isolationPublishRejected =
        !isolationState.tryPublishData(true) &&
        isolationState.dataLifetime ==
        ReplayDataLifetime::Quarantined &&
        !isolationState.canModifyData();

    // 参照終了未確認時は隔離を維持する。
    const bool isolationReleaseRejected =
        !isolationState.tryReleaseData() &&
        isolationState.dataLifetime ==
        ReplayDataLifetime::Quarantined &&
        !isolationState.canModifyData();

    // 異なるセッションの参照終了通知を模擬する。
    isolationState.releasedSession.store(
        2, std::memory_order_seq_cst);

    const bool isolationMismatchRejected =
        !isolationState.tryReleaseData() &&
        isolationState.dataLifetime ==
        ReplayDataLifetime::Quarantined &&
        !isolationState.canModifyData();

    // 正しいセッションの参照終了通知を模擬する。
    isolationState.releasedSession.store(
        1, std::memory_order_seq_cst);

    const bool isolationReleaseAccepted =
        isolationState.tryReleaseData() &&
        isolationState.canModifyData();

    const bool passed17 =
        unpublishedQuarantineRejected &&
        isolationTestPublished &&
        quarantineAccepted &&
        duplicateQuarantineRejected &&
        isolationPublishRejected &&
        isolationReleaseRejected &&
        isolationMismatchRejected &&
        isolationReleaseAccepted;

    fprintf(stderr, "P17 Replay data quarantine transition: %s\n",
        passed17 ? "PASS" : "FAIL");

    // P18: 開始要求の正常系・異常系。
    ReplayStateManagement startTestState;

    // 未公開状態での開始要求を拒否する。
    const bool unpublishedStartRejected =
        !startTestState.tryRequestStart(1, true) &&
        !startTestState.hasPendingStartRequest(1) &&
        startTestState.canModifyData();

    // データ公開だけでは開始要求は成立しない。
    const bool publicationOnly =
        startTestState.tryPublishData(true) &&
        !startTestState.hasPendingStartRequest(1) &&
        !startTestState.canModifyData() &&
        startTestState.progress.load(
            std::memory_order_seq_cst) == ReplayProgress::Idle;

    // 無効な番号と開始許可のない要求を拒否する。
    const bool invalidStartRejected =
        !startTestState.tryRequestStart(0, true) &&
        !startTestState.tryRequestStart(2, true) &&
        !startTestState.tryRequestStart(1, false) &&
        startTestState.startSession.load(
            std::memory_order_seq_cst) == 0;

    // 正しい番号と開始許可による要求を受理する。
    const bool validStartAccepted =
        startTestState.tryRequestStart(1, true) &&
        startTestState.hasPendingStartRequest(1) &&
        !startTestState.hasPendingStartRequest(0) &&
        !startTestState.hasPendingStartRequest(2) &&
        !startTestState.canModifyData() &&
        startTestState.progress.load(
            std::memory_order_seq_cst) == ReplayProgress::Idle;

    // 重複要求を拒否する。
    const bool duplicateStartRejected =
        !startTestState.tryRequestStart(1, true) &&
        startTestState.hasPendingStartRequest(1);

    // 隔離状態での新規開始要求を拒否する。
    ReplayStateManagement quarantineStartState;

    const bool quarantinedStartRejected =
        quarantineStartState.tryPublishData(true) &&
        quarantineStartState.tryQuarantineData() &&
        !quarantineStartState.tryRequestStart(1, true) &&
        !quarantineStartState.hasPendingStartRequest(1) &&
        !quarantineStartState.canModifyData();

    const bool passed18 =
        unpublishedStartRejected &&
        publicationOnly &&
        invalidStartRejected &&
        validStartAccepted &&
        duplicateStartRejected &&
        quarantinedStartRejected;

    fprintf(stderr, "P18 Replay start request: %s\n",
        passed18 ? "PASS" : "FAIL");

    // P19: 停止要求の正常系・異常系。
    ReplayStateManagement stopTestState;

    // 未公開状態での停止要求を拒否する。
    const bool unpublishedStopRejected =
        !stopTestState.tryRequestStop(1) &&
        !stopTestState.hasPendingStopRequest(1) &&
        stopTestState.canModifyData();

    const bool stopTestPublished =
        stopTestState.tryPublishData(true) &&
        !stopTestState.hasPendingStopRequest(1);

    // 無効なセッション番号による停止要求を拒否する。
    const bool invalidStopRejected =
        !stopTestState.tryRequestStop(0) &&
        !stopTestState.tryRequestStop(2) &&
        stopTestState.stopSession.load(
            std::memory_order_seq_cst) == 0;

    // 開始要求前でも停止要求を受理する。
    const bool validStopAccepted =
        stopTestState.tryRequestStop(1) &&
        stopTestState.hasPendingStopRequest(1) &&
        !stopTestState.hasPendingStopRequest(0) &&
        !stopTestState.hasPendingStopRequest(2) &&
        !stopTestState.canModifyData() &&
        stopTestState.progress.load(
            std::memory_order_seq_cst) == ReplayProgress::Idle;

    // 重複要求を拒否し、既存の停止要求を維持する。
    const bool duplicateStopRejected =
        !stopTestState.tryRequestStop(1) &&
        stopTestState.hasPendingStopRequest(1);

    // 停止要求だけでは凍結を解除しない。
    const bool stopOnlyReleaseRejected =
        !stopTestState.tryReleaseData() &&
        !stopTestState.canModifyData();

    // 隔離状態でも停止要求を受理する。
    ReplayStateManagement quarantineStopState;

    const bool quarantinedStopAccepted =
        quarantineStopState.tryPublishData(true) &&
        quarantineStopState.tryQuarantineData() &&
        quarantineStopState.tryRequestStop(1) &&
        quarantineStopState.hasPendingStopRequest(1) &&
        !quarantineStopState.canModifyData();

    const bool passed19 =
        unpublishedStopRejected &&
        stopTestPublished &&
        invalidStopRejected &&
        validStopAccepted &&
        duplicateStopRejected &&
        stopOnlyReleaseRejected &&
        quarantinedStopAccepted;

    fprintf(stderr, "P19 Replay stop request: %s\n",
        passed19 ? "PASS" : "FAIL");

    // P20: 停止要求の優先と再開防止。
    ReplayStateManagement stopFirstState;

    // 開始要求前に停止要求を発行する。
    const bool stopFirstAccepted =
        stopFirstState.tryPublishData(true) &&
        stopFirstState.tryRequestStop(1);

    // 停止要求後の開始要求を拒否する。
    const bool startAfterStopRejected =
        !stopFirstState.tryRequestStart(1, true) &&
        !stopFirstState.hasPendingStartRequest(1) &&
        stopFirstState.hasPendingStopRequest(1) &&
        !stopFirstState.canModifyData();

    // 開始要求後に停止要求を発行する。
    ReplayStateManagement startFirstState;

    const bool startFirstAccepted =
        startFirstState.tryPublishData(true) &&
        startFirstState.tryRequestStart(1, true) &&
        startFirstState.hasPendingStartRequest(1);

    // 両方の要求が存在する場合は停止要求を優先する。
    const bool stopPriorityConfirmed =
        startFirstState.tryRequestStop(1) &&
        startFirstState.startSession.load(
            std::memory_order_seq_cst) == 1 &&
        startFirstState.stopSession.load(
            std::memory_order_seq_cst) == 1 &&
        startFirstState.hasPendingStopRequest(1) &&
        !startFirstState.hasPendingStartRequest(1) &&
        !startFirstState.canModifyData();

    // 停止要求後も参照終了までは凍結を維持する。
    const bool frozenUntilRelease =
        !startFirstState.tryReleaseData() &&
        !startFirstState.canModifyData();

    // 正しいセッションの参照終了通知を模擬する。
    startFirstState.releasedSession.store(
        1, std::memory_order_seq_cst);

    const bool releasedRequestsRejected =
        !startFirstState.hasPendingStartRequest(1) &&
        !startFirstState.hasPendingStopRequest(1) &&
        !startFirstState.tryRequestStart(1, true) &&
        !startFirstState.tryRequestStop(1) &&
        !startFirstState.canModifyData();

    // 凍結解除後も終了済みセッションを再開しない。
    const bool closedSessionRejected =
        startFirstState.tryReleaseData() &&
        startFirstState.canModifyData() &&
        !startFirstState.tryRequestStart(1, true) &&
        !startFirstState.tryRequestStop(1) &&
        !startFirstState.hasPendingStartRequest(1) &&
        !startFirstState.hasPendingStopRequest(1);

    const bool passed20 =
        stopFirstAccepted &&
        startAfterStopRejected &&
        startFirstAccepted &&
        stopPriorityConfirmed &&
        frozenUntilRelease &&
        releasedRequestsRejected &&
        closedSessionRejected;

    fprintf(stderr, "P20 Replay stop priority: %s\n",
        passed20 ? "PASS" : "FAIL");

    // P21: 不一致の参照終了通知に対する安全性。
    ReplayStateManagement mismatchState;

    const bool mismatchPublished =
        mismatchState.tryPublishData(true);

    // 不一致の参照終了通知を模擬する。
    mismatchState.releasedSession.store(
        2, std::memory_order_seq_cst);

    // 不正な通知による開始と凍結解除を拒否する。
    const bool mismatchStartRejected =
        !mismatchState.tryRequestStart(1, true) &&
        !mismatchState.hasPendingStartRequest(1) &&
        !mismatchState.tryReleaseData() &&
        !mismatchState.canModifyData();

    // 不一致の通知があっても停止要求を発行・検出する。
    const bool mismatchStopAccepted =
        mismatchState.tryRequestStop(1) &&
        mismatchState.hasPendingStopRequest(1) &&
        !mismatchState.hasPendingStartRequest(1) &&
        !mismatchState.canModifyData();

    // 隔離後も停止要求とデータ凍結を維持する。
    const bool mismatchQuarantineProtected =
        mismatchState.tryQuarantineData() &&
        mismatchState.hasPendingStopRequest(1) &&
        !mismatchState.tryRequestStart(1, true) &&
        !mismatchState.tryReleaseData() &&
        !mismatchState.canModifyData();

    // 正しい参照終了通知を模擬する。
    mismatchState.releasedSession.store(
        1, std::memory_order_seq_cst);

    const bool p21MatchingReleaseAccepted =
        !mismatchState.hasPendingStopRequest(1) &&
        !mismatchState.hasPendingStartRequest(1) &&
        mismatchState.tryReleaseData() &&
        mismatchState.canModifyData() &&
        !mismatchState.tryRequestStart(1, true);

    // 停止要求発行後に不一致の通知が届く場合も検証する。
    ReplayStateManagement lateMismatchState;

    const bool lateMismatchPrepared =
        lateMismatchState.tryPublishData(true) &&
        lateMismatchState.tryRequestStart(1, true) &&
        lateMismatchState.tryRequestStop(1);

    lateMismatchState.releasedSession.store(
        2, std::memory_order_seq_cst);

    const bool lateMismatchProtected =
        lateMismatchState.hasPendingStopRequest(1) &&
        !lateMismatchState.hasPendingStartRequest(1) &&
        !lateMismatchState.tryReleaseData() &&
        !lateMismatchState.canModifyData();

    // 隔離状態で不一致の通知がある場合も停止要求を許可する。
    ReplayStateManagement quarantineMismatchState;

    const bool quarantineMismatchPrepared =
        quarantineMismatchState.tryPublishData(true) &&
        quarantineMismatchState.tryQuarantineData();

    quarantineMismatchState.releasedSession.store(
        2, std::memory_order_seq_cst);

    const bool quarantineMismatchStopAccepted =
        quarantineMismatchState.tryRequestStop(1) &&
        quarantineMismatchState.hasPendingStopRequest(1) &&
        !quarantineMismatchState.hasPendingStartRequest(1) &&
        !quarantineMismatchState.tryReleaseData() &&
        !quarantineMismatchState.canModifyData();

    const bool passed21 =
        mismatchPublished &&
        mismatchStartRejected &&
        mismatchStopAccepted &&
        mismatchQuarantineProtected &&
        p21MatchingReleaseAccepted &&
        lateMismatchPrepared &&
        lateMismatchProtected &&
        quarantineMismatchPrepared &&
        quarantineMismatchStopAccepted;

    fprintf(stderr, "P21 Mismatched release notification: %s\n",
        passed21 ? "PASS" : "FAIL");

    // P22: 参照終了通知の発行条件とデータ寿命管理。
    ReplayStateManagement p22State;

    const bool p22UnpublishedRejected =
        !p22State.tryNotifyReleased(1, true);

    const bool p22Prepared =
        p22State.tryPublishData(true) &&
        p22State.tryRequestStop(1);

    // Idle状態では通知を拒否する。
    const bool p22IdleRejected =
        !p22State.tryNotifyReleased(1, true);

    // 停止処理への遷移を模擬する。
    p22State.progress.store(
        ReplayProgress::Stopping,
        std::memory_order_seq_cst);

    // 不正な番号と参照終了未確認を拒否する。
    const bool p22InvalidRejected =
        !p22State.tryNotifyReleased(0, true) &&
        !p22State.tryNotifyReleased(2, true) &&
        !p22State.tryNotifyReleased(1, false) &&
        p22State.releasedSession.load(
            std::memory_order_seq_cst) == 0 &&
        p22State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Stopping &&
        !p22State.tryReleaseData() &&
        !p22State.canModifyData();

    // 正しい参照終了通知を発行する。
    const bool p22NotificationAccepted =
        p22State.tryNotifyReleased(1, true) &&
        p22State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Stopped &&
        p22State.releasedSession.load(
            std::memory_order_seq_cst) == 1 &&
        !p22State.canModifyData();

    // 重複通知と再開始を拒否する。
    const bool p22ClosedProtected =
        !p22State.tryNotifyReleased(1, true) &&
        !p22State.tryRequestStart(1, true) &&
        !p22State.hasPendingStartRequest(1) &&
        !p22State.hasPendingStopRequest(1);

    // メイン側で通知を確認して凍結を解除する。
    const bool p22ReleaseAccepted =
        p22State.tryReleaseData() &&
        p22State.canModifyData() &&
        !p22State.tryPublishData(true);

    const bool passed22 =
        p22UnpublishedRejected &&
        p22Prepared &&
        p22IdleRejected &&
        p22InvalidRejected &&
        p22NotificationAccepted &&
        p22ClosedProtected &&
        p22ReleaseAccepted;

    fprintf(stderr, "P22 Replay release notification: %s\n",
        passed22 ? "PASS" : "FAIL");

    // P23: 正常なReplay進行状態の遷移。
    ReplayStateManagement p23State;

    const bool p23UnpublishedRejected =
        !p23State.tryEnterGuiding(1);

    const bool p23Published =
        p23State.tryPublishData(true) &&
        !p23State.tryEnterGuiding(1) &&
        p23State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Idle &&
        !p23State.canModifyData();

    const bool p23Guiding =
        p23State.tryRequestStart(1, true) &&
        p23State.tryEnterGuiding(1) &&
        p23State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Guiding &&
        !p23State.tryEnterGuiding(1) &&
        !p23State.tryEnterPlaying(1, true, true);

    // 利用者による再生許可要求を模擬する。
    p23State.playSession.store(
        1, std::memory_order_seq_cst);

    const bool p23Playing =
        p23State.tryEnterPlaying(1, true, true) &&
        p23State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Playing &&
        !p23State.tryEnterPlaying(1, true, true) &&
        !p23State.canModifyData();

    const bool p23Stopping =
        p23State.tryEnterStoppingByCompletion(1, true) &&
        p23State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Stopping &&
        !p23State.tryReleaseData() &&
        !p23State.canModifyData();

    const bool p23Stopped =
        p23State.tryNotifyReleased(1, true) &&
        p23State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Stopped &&
        !p23State.tryEnterGuiding(1) &&
        !p23State.tryEnterPlaying(1, true, true) &&
        !p23State.canModifyData();

    const bool p23Released =
        p23State.tryReleaseData() &&
        p23State.canModifyData();

    const bool passed23 =
        p23UnpublishedRejected &&
        p23Published &&
        p23Guiding &&
        p23Playing &&
        p23Stopping &&
        p23Stopped &&
        p23Released;

    fprintf(stderr, "P23 Replay normal progress transitions: %s\n",
        passed23 ? "PASS" : "FAIL");

    // P24: 停止要求の優先処理と再開禁止。
    ReplayStateManagement p24IdleState;

    const bool p24IdleStop =
        p24IdleState.tryPublishData(true) &&
        p24IdleState.tryRequestStart(1, true) &&
        p24IdleState.tryRequestStop(1) &&
        !p24IdleState.tryEnterGuiding(1) &&
        !p24IdleState.tryEnterStoppingByRequest(0) &&
        !p24IdleState.tryEnterStoppingByRequest(2) &&
        p24IdleState.tryEnterStoppingByRequest(1) &&
        p24IdleState.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Stopping &&
        !p24IdleState.tryEnterGuiding(1) &&
        !p24IdleState.tryReleaseData() &&
        !p24IdleState.canModifyData();

    ReplayStateManagement p24GuidingState;

    const bool p24GuidingPrepared =
        p24GuidingState.tryPublishData(true) &&
        p24GuidingState.tryRequestStart(1, true) &&
        p24GuidingState.tryEnterGuiding(1);

    // 再生許可要求を模擬する。
    p24GuidingState.playSession.store(
        1, std::memory_order_seq_cst);

    const bool p24GuidingStop =
        p24GuidingState.tryRequestStop(1) &&
        !p24GuidingState.tryEnterPlaying(1, true, true) &&
        p24GuidingState.tryEnterStoppingByRequest(1) &&
        p24GuidingState.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Stopping &&
        !p24GuidingState.tryEnterPlaying(1, true, true) &&
        !p24GuidingState.tryEnterStoppingByRequest(1) &&
        !p24GuidingState.canModifyData();

    ReplayStateManagement p24PlayingState;

    const bool p24PlayingPrepared =
        p24PlayingState.tryPublishData(true) &&
        p24PlayingState.tryRequestStart(1, true) &&
        p24PlayingState.tryEnterGuiding(1);

    // 再生許可要求を模擬する。
    p24PlayingState.playSession.store(
        1, std::memory_order_seq_cst);

    const bool p24PlayingStop =
        p24PlayingState.tryEnterPlaying(1, true, true) &&
        p24PlayingState.tryRequestStop(1) &&
        p24PlayingState.tryEnterStoppingByRequest(1) &&
        p24PlayingState.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Stopping &&
        !p24PlayingState.tryEnterGuiding(1) &&
        !p24PlayingState.tryEnterPlaying(1, true, true) &&
        !p24PlayingState.tryReleaseData() &&
        !p24PlayingState.canModifyData();

    const bool passed24 =
        p24IdleStop &&
        p24GuidingPrepared &&
        p24GuidingStop &&
        p24PlayingPrepared &&
        p24PlayingStop;

    fprintf(stderr, "P24 Replay stop progress transitions: %s\n",
        passed24 ? "PASS" : "FAIL");

    // P25: 各進行状態からの異常検出と停止処理。
    const ReplayProgress p25SourceStates[] = {
        ReplayProgress::Idle,
        ReplayProgress::Guiding,
        ReplayProgress::Playing,
        ReplayProgress::Stopping
    };

    bool passed25 = true;

    for (const ReplayProgress source : p25SourceStates)
    {
        ReplayStateManagement state;

        const bool prepared =
            state.tryPublishData(true);

        // 異常検出直前の進行状態を模擬する。
        state.progress.store(
            source, std::memory_order_seq_cst);

        const bool invalidRejected =
            !state.tryEnterFault(0, true) &&
            !state.tryEnterFault(2, true) &&
            !state.tryEnterFault(1, false) &&
            state.progress.load(
                std::memory_order_seq_cst) == source;

        const bool faultAccepted =
            state.tryEnterFault(1, true) &&
            state.progress.load(
                std::memory_order_seq_cst) ==
            ReplayProgress::Fault &&
            !state.tryEnterFault(1, true) &&
            !state.tryEnterGuiding(1) &&
            !state.tryEnterPlaying(1, true, true) &&
            !state.tryNotifyReleased(1, true) &&
            !state.tryReleaseData() &&
            !state.canModifyData();

        const bool stoppingRejected =
            !state.tryEnterStoppingFromFault(0, true) &&
            !state.tryEnterStoppingFromFault(2, true) &&
            !state.tryEnterStoppingFromFault(1, false) &&
            state.progress.load(
                std::memory_order_seq_cst) ==
            ReplayProgress::Fault;

        const bool stoppingAccepted =
            state.tryEnterStoppingFromFault(1, true) &&
            state.progress.load(
                std::memory_order_seq_cst) ==
            ReplayProgress::Stopping &&
            !state.tryEnterStoppingFromFault(1, true) &&
            !state.tryReleaseData() &&
            !state.canModifyData();

        const bool stoppedProtected =
            state.tryNotifyReleased(1, true) &&
            state.progress.load(
                std::memory_order_seq_cst) ==
            ReplayProgress::Stopped &&
            !state.tryEnterFault(1, true) &&
            !state.tryEnterGuiding(1) &&
            !state.tryEnterPlaying(1, true, true) &&
            !state.canModifyData() &&
            state.tryReleaseData() &&
            state.canModifyData();

        passed25 =
            passed25 &&
            prepared &&
            invalidRejected &&
            faultAccepted &&
            stoppingRejected &&
            stoppingAccepted &&
            stoppedProtected;
    }

    fprintf(stderr, "P25 Replay fault progress transitions: %s\n",
        passed25 ? "PASS" : "FAIL");

    // P26: 不正な進行状態遷移の拒否。
    ReplayStateManagement p26State;

    const bool p26UnpublishedRejected =
        !p26State.tryEnterFault(1, true) &&
        !p26State.tryEnterStoppingByRequest(1) &&
        !p26State.tryEnterPlaying(1, true, true) &&
        !p26State.tryEnterStoppingByCompletion(1, true) &&
        !p26State.tryEnterStoppingFromFault(1, true);

    const bool p26IdleRejected =
        p26State.tryPublishData(true) &&
        !p26State.tryEnterStoppingByRequest(1) &&
        !p26State.tryEnterStoppingByCompletion(1, true) &&
        !p26State.tryEnterStoppingFromFault(1, true) &&
        p26State.tryRequestStart(1, true) &&
        !p26State.tryEnterGuiding(0) &&
        !p26State.tryEnterGuiding(2);

    // 再生許可要求を模擬する。
    p26State.playSession.store(
        1, std::memory_order_seq_cst);

    const bool p26GuidingPrepared =
        !p26State.tryEnterPlaying(1, true, true) &&
        p26State.tryEnterGuiding(1);

    const bool p26GuidingRejected =
        !p26State.tryEnterPlaying(0, true, true) &&
        !p26State.tryEnterPlaying(2, true, true) &&
        !p26State.tryEnterPlaying(1, false, true) &&
        !p26State.tryEnterPlaying(1, true, false) &&
        !p26State.tryEnterStoppingByRequest(1) &&
        !p26State.tryEnterStoppingByCompletion(1, true) &&
        !p26State.tryEnterStoppingFromFault(1, true);

    // 不一致の再生許可番号を模擬する。
    p26State.playSession.store(
        2, std::memory_order_seq_cst);

    const bool p26MismatchRejected =
        !p26State.tryEnterPlaying(1, true, true) &&
        p26State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Guiding;

    // 正しい再生許可番号を模擬する。
    p26State.playSession.store(
        1, std::memory_order_seq_cst);

    const bool p26PlayingRejected =
        p26State.tryEnterPlaying(1, true, true) &&
        !p26State.tryEnterStoppingByCompletion(0, true) &&
        !p26State.tryEnterStoppingByCompletion(2, true) &&
        !p26State.tryEnterStoppingByCompletion(1, false) &&
        !p26State.tryEnterStoppingByRequest(1) &&
        !p26State.tryEnterStoppingFromFault(1, true) &&
        p26State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Playing &&
        !p26State.tryReleaseData() &&
        !p26State.canModifyData();

    const bool passed26 =
        p26UnpublishedRejected &&
        p26IdleRejected &&
        p26GuidingPrepared &&
        p26GuidingRejected &&
        p26MismatchRejected &&
        p26PlayingRejected;

    fprintf(stderr, "P26 Invalid progress transitions: %s\n",
        passed26 ? "PASS" : "FAIL");

    // P27: 利用者による再生許可要求の管理。
    ReplayStateManagement p27State;

    const bool p27UnpublishedRejected =
        !p27State.tryRequestPlay(1, true);

    const bool p27IdleRejected =
        p27State.tryPublishData(true) &&
        !p27State.tryRequestPlay(1, true) &&
        p27State.tryRequestStart(1, true) &&
        !p27State.tryRequestPlay(1, true);

    const bool p27GuidingPrepared =
        p27State.tryEnterGuiding(1);

    const bool p27InvalidRejected =
        !p27State.tryRequestPlay(0, true) &&
        !p27State.tryRequestPlay(2, true) &&
        !p27State.tryRequestPlay(1, false) &&
        p27State.playSession.load(
            std::memory_order_seq_cst) == 0 &&
        !p27State.tryEnterPlaying(1, true, true);

    const bool p27PermissionAccepted =
        p27State.tryRequestPlay(1, true) &&
        p27State.playSession.load(
            std::memory_order_seq_cst) == 1 &&
        p27State.progress.load(
            std::memory_order_seq_cst) ==
        ReplayProgress::Guiding &&
        !p27State.tryRequestPlay(1, true) &&
        !p27State.tryEnterPlaying(1, false, true) &&
        !p27State.tryEnterPlaying(1, true, false) &&
        !p27State.canModifyData();

    const bool p27PlayingAccepted =
        p27State.tryEnterPlaying(1, true, true) &&
        !p27State.tryRequestPlay(1, true) &&
        p27State.tryEnterStoppingByCompletion(1, true) &&
        !p27State.tryRequestPlay(1, true) &&
        p27State.tryNotifyReleased(1, true) &&
        !p27State.tryRequestPlay(1, true) &&
        p27State.tryReleaseData() &&
        !p27State.tryRequestPlay(1, true);

    const bool passed27 =
        p27UnpublishedRejected &&
        p27IdleRejected &&
        p27GuidingPrepared &&
        p27InvalidRejected &&
        p27PermissionAccepted &&
        p27PlayingAccepted;

    fprintf(stderr, "P27 Replay play permission request: %s\n",
        passed27 ? "PASS" : "FAIL");

    // P28: 再生許可要求に対する停止要求の優先と安全性。
    ReplayStateManagement p28StopFirstState;

    const bool p28StopFirst =
        p28StopFirstState.tryPublishData(true) &&
        p28StopFirstState.tryRequestStart(1, true) &&
        p28StopFirstState.tryEnterGuiding(1) &&
        p28StopFirstState.tryRequestStop(1) &&
        !p28StopFirstState.tryRequestPlay(1, true) &&
        p28StopFirstState.playSession.load(
            std::memory_order_seq_cst) == 0 &&
        !p28StopFirstState.tryEnterPlaying(1, true, true) &&
        p28StopFirstState.tryEnterStoppingByRequest(1) &&
        !p28StopFirstState.canModifyData();

    ReplayStateManagement p28PlayFirstState;

    const bool p28PlayFirst =
        p28PlayFirstState.tryPublishData(true) &&
        p28PlayFirstState.tryRequestStart(1, true) &&
        p28PlayFirstState.tryEnterGuiding(1) &&
        p28PlayFirstState.tryRequestPlay(1, true) &&
        p28PlayFirstState.tryRequestStop(1) &&
        !p28PlayFirstState.tryEnterPlaying(1, true, true) &&
        p28PlayFirstState.tryEnterStoppingByRequest(1) &&
        !p28PlayFirstState.tryRequestPlay(1, true) &&
        !p28PlayFirstState.canModifyData();

    ReplayStateManagement p28QuarantineState;

    const bool p28QuarantineProtected =
        p28QuarantineState.tryPublishData(true) &&
        p28QuarantineState.tryRequestStart(1, true) &&
        p28QuarantineState.tryEnterGuiding(1) &&
        p28QuarantineState.tryQuarantineData() &&
        !p28QuarantineState.tryRequestPlay(1, true) &&
        p28QuarantineState.playSession.load(
            std::memory_order_seq_cst) == 0 &&
        !p28QuarantineState.canModifyData();

    ReplayStateManagement p28FaultState;

    const bool p28FaultProtected =
        p28FaultState.tryPublishData(true) &&
        p28FaultState.tryRequestStart(1, true) &&
        p28FaultState.tryEnterGuiding(1) &&
        p28FaultState.tryEnterFault(1, true) &&
        !p28FaultState.tryRequestPlay(1, true) &&
        !p28FaultState.tryEnterPlaying(1, true, true) &&
        !p28FaultState.canModifyData();

    const bool passed28 =
        p28StopFirst &&
        p28PlayFirst &&
        p28QuarantineProtected &&
        p28FaultProtected;

    fprintf(stderr, "P28 Replay play permission safety: %s\n",
        passed28 ? "PASS" : "FAIL");

    // P29: 異常情報の通知・取得・保持。
    ReplayStateManagement p29State;

    uint64_t p29Session = 99;
    ReplayFaultCode p29Code = ReplayFaultCode::DeviceError;

    const bool p29Initial =
        !p29State.hasFaultNotification() &&
        !p29State.getFaultNotification(p29Session, p29Code) &&
        p29Session == 0 &&
        p29Code == ReplayFaultCode::None &&
        !p29State.tryEnterFault(1, true);

    const bool p29InvalidRejected =
        p29State.tryPublishData(true) &&
        !p29State.tryEnterFault(0, true) &&
        !p29State.tryEnterFault(2, true) &&
        !p29State.tryEnterFault(0x100000000ULL, true) &&
        !p29State.tryEnterFault(1, false) &&
        !p29State.tryEnterFault(
            1, true, ReplayFaultCode::None) &&
        !p29State.tryEnterFault(
            1, true, static_cast<ReplayFaultCode>(99)) &&
        !p29State.hasFaultNotification() &&
        p29State.progress.load(
            std::memory_order_seq_cst) == ReplayProgress::Idle;

    const bool p29NotificationAccepted =
        p29State.tryEnterFault(
            1, true, ReplayFaultCode::DeviceError) &&
        p29State.hasFaultNotification() &&
        p29State.getFaultNotification(p29Session, p29Code) &&
        p29Session == 1 &&
        p29Code == ReplayFaultCode::DeviceError &&
        p29State.progress.load(
            std::memory_order_seq_cst) == ReplayProgress::Fault &&
        !p29State.canModifyData() &&
        !p29State.tryReleaseData();

    const bool p29NotificationRetained =
        p29State.tryEnterStoppingFromFault(1, true) &&
        p29State.getFaultNotification(p29Session, p29Code) &&
        p29Session == 1 &&
        p29Code == ReplayFaultCode::DeviceError &&
        p29State.tryEnterFault(
            1, true, ReplayFaultCode::SafetyViolation) &&
        p29State.getFaultNotification(p29Session, p29Code) &&
        p29Session == 1 &&
        p29Code == ReplayFaultCode::DeviceError &&
        p29State.tryEnterStoppingFromFault(1, true) &&
        p29State.tryNotifyReleased(1, true) &&
        p29State.tryReleaseData() &&
        p29State.getFaultNotification(p29Session, p29Code) &&
        p29Session == 1 &&
        p29Code == ReplayFaultCode::DeviceError;

    const bool passed29 =
        p29Initial &&
        p29InvalidRejected &&
        p29NotificationAccepted &&
        p29NotificationRetained;

    fprintf(stderr, "P29 Replay fault notification: %s\n",
        passed29 ? "PASS" : "FAIL");

    // P30: 異常通知後の開始禁止・停止要求・隔離。
    ReplayStateManagement p30IdleState;

    const bool p30StartBlocked =
        p30IdleState.tryPublishData(true) &&
        p30IdleState.tryEnterFault(
            1, true, ReplayFaultCode::DeviceError) &&
        !p30IdleState.tryRequestStart(1, true) &&
        !p30IdleState.hasPendingStartRequest(1) &&
        !p30IdleState.tryEnterGuiding(1) &&
        p30IdleState.tryRequestStop(1) &&
        p30IdleState.hasPendingStopRequest(1) &&
        !p30IdleState.tryReleaseData() &&
        !p30IdleState.canModifyData();

    ReplayStateManagement p30StartState;

    const bool p30PendingStartBlocked =
        p30StartState.tryPublishData(true) &&
        p30StartState.tryRequestStart(1, true) &&
        p30StartState.hasPendingStartRequest(1) &&
        p30StartState.tryEnterFault(1, true) &&
        !p30StartState.hasPendingStartRequest(1) &&
        !p30StartState.tryEnterGuiding(1) &&
        p30StartState.tryRequestStop(1) &&
        p30StartState.hasPendingStopRequest(1);

    ReplayStateManagement p30PlayState;

    const bool p30PendingPlayBlocked =
        p30PlayState.tryPublishData(true) &&
        p30PlayState.tryRequestStart(1, true) &&
        p30PlayState.tryEnterGuiding(1) &&
        p30PlayState.tryRequestPlay(1, true) &&
        p30PlayState.tryEnterFault(
            1, true, ReplayFaultCode::SafetyViolation) &&
        !p30PlayState.tryRequestPlay(1, true) &&
        !p30PlayState.tryEnterPlaying(1, true, true) &&
        p30PlayState.tryRequestStop(1) &&
        p30PlayState.hasPendingStopRequest(1);

    uint64_t p30Session = 0;
    ReplayFaultCode p30Code = ReplayFaultCode::None;

    const bool p30QuarantineProtected =
        p30PlayState.tryQuarantineData() &&
        !p30PlayState.canModifyData() &&
        !p30PlayState.tryReleaseData() &&
        !p30PlayState.tryRequestStart(1, true) &&
        !p30PlayState.tryRequestPlay(1, true) &&
        p30PlayState.hasPendingStopRequest(1) &&
        p30PlayState.tryEnterStoppingFromFault(1, true) &&
        !p30PlayState.tryReleaseData() &&
        p30PlayState.hasPendingStopRequest(1) &&
        p30PlayState.tryNotifyReleased(1, true) &&
        !p30PlayState.hasPendingStopRequest(1) &&
        !p30PlayState.canModifyData() &&
        p30PlayState.tryReleaseData() &&
        p30PlayState.canModifyData() &&
        p30PlayState.getFaultNotification(p30Session, p30Code) &&
        p30Session == 1 &&
        p30Code == ReplayFaultCode::SafetyViolation &&
        !p30PlayState.tryPublishData(true) &&
        !p30PlayState.tryRequestStart(1, true) &&
        !p30PlayState.tryEnterGuiding(1);

    const bool passed30 =
        p30StartBlocked &&
        p30PendingStartBlocked &&
        p30PendingPlayBlocked &&
        p30QuarantineProtected;

    fprintf(stderr, "P30 Replay fault safety: %s\n",
        passed30 ? "PASS" : "FAIL");

    // P31: 運動状態共有機構の初期状態。
    ReplayMotionSharing p31Sharing;
    ReplayMotionSnapshot p31Snapshot = {};

    const bool passed31 =
        p31Sharing.tryRead(p31Snapshot) &&
        !p31Snapshot.valid &&
        p31Snapshot.updateSequence == 0 &&
        p31Snapshot.updatedAt == 0 &&
        p31Snapshot.elapsedTimeMs == 0 &&
        p31Snapshot.sampleIndex == 0 &&
        p31Snapshot.currentPosition[0] == 0.0 &&
        p31Snapshot.currentPosition[1] == 0.0 &&
        p31Snapshot.currentPosition[2] == 0.0 &&
        p31Snapshot.targetPosition[0] == 0.0 &&
        p31Snapshot.targetPosition[1] == 0.0 &&
        p31Snapshot.targetPosition[2] == 0.0;

    fprintf(stderr, "P31 Replay motion initial state: %s\n",
        passed31 ? "PASS" : "FAIL");

    // P32: 運動状態の書き込み・読み出し・連続更新。
    ReplayMotionSharing p32Sharing;
    ReplayMotionSnapshot p32Source = {};
    ReplayMotionSnapshot p32Result = {};

    p32Source.currentPosition[0] = 10.0;
    p32Source.currentPosition[1] = 20.0;
    p32Source.currentPosition[2] = 30.0;

    p32Source.targetPosition[0] = 40.0;
    p32Source.targetPosition[1] = 50.0;
    p32Source.targetPosition[2] = 60.0;

    p32Source.elapsedTimeMs = 100;
    p32Source.sampleIndex = 5;

    const bool p32FirstUpdate =
        p32Sharing.tryWrite(p32Source) &&
        p32Sharing.tryRead(p32Result) &&
        p32Result.valid &&
        p32Result.updateSequence == 1 &&
        p32Result.currentPosition[0] == 10.0 &&
        p32Result.currentPosition[1] == 20.0 &&
        p32Result.currentPosition[2] == 30.0 &&
        p32Result.targetPosition[0] == 40.0 &&
        p32Result.targetPosition[1] == 50.0 &&
        p32Result.targetPosition[2] == 60.0 &&
        p32Result.elapsedTimeMs == 100 &&
        p32Result.sampleIndex == 5;

    const uint64_t p32FirstUpdatedAt = p32Result.updatedAt;

    p32Source.currentPosition[0] = 11.0;
    p32Source.targetPosition[0] = 41.0;
    p32Source.elapsedTimeMs = 200;
    p32Source.sampleIndex = 10;

    const bool p32SecondUpdate =
        p32Sharing.tryWrite(p32Source) &&
        p32Sharing.tryRead(p32Result) &&
        p32Result.valid &&
        p32Result.updateSequence == 2 &&
        p32Result.updatedAt >= p32FirstUpdatedAt &&
        p32Result.currentPosition[0] == 11.0 &&
        p32Result.targetPosition[0] == 41.0 &&
        p32Result.elapsedTimeMs == 200 &&
        p32Result.sampleIndex == 10;

    // 読み出しだけでは更新番号が変化しない。
    const bool p32ReadOnly =
        p32Sharing.tryRead(p32Result) &&
        p32Result.updateSequence == 2;

    const bool passed32 =
        p32FirstUpdate &&
        p32SecondUpdate &&
        p32ReadOnly;

    fprintf(stderr, "P32 Replay motion updates: %s\n",
        passed32 ? "PASS" : "FAIL");

    // P33: ロック競合時の非待機動作。
    ReplayMotionSharing p33Sharing;
    ReplayMotionSnapshot p33Source = {};
    ReplayMotionSnapshot p33Result = {};

    p33Source.currentPosition[0] = 10.0;

    const bool p33InitialWrite =
        p33Sharing.tryWrite(p33Source);

    p33Source.currentPosition[0] = 20.0;
    p33Result.currentPosition[0] = -1.0;

    bool p33WriteRejected = false;
    bool p33ReadRejected = false;

    // メイン側で排他ロックを保持する。
    AcquireSRWLockExclusive(&p33Sharing.lock);

    // 別スレッドから非待機型のアクセスを試みる。
    std::thread p33Worker([&]()
        {
            p33WriteRejected =
                !p33Sharing.tryWrite(p33Source);

            p33ReadRejected =
                !p33Sharing.tryRead(p33Result);
        });

    // ロック保持中に試験用スレッドが終了できることを確認する。
    p33Worker.join();

    ReleaseSRWLockExclusive(&p33Sharing.lock);

    // 読み出し失敗時に取得先が変更されていないこと。
    const bool p33DestinationPreserved =
        p33Result.currentPosition[0] == -1.0 &&
        !p33Result.valid &&
        p33Result.updateSequence == 0;

    // 書き込み失敗時に共有データが変更されていないこと。
    const bool p33SnapshotPreserved =
        p33Sharing.tryRead(p33Result) &&
        p33Result.valid &&
        p33Result.currentPosition[0] == 10.0 &&
        p33Result.updateSequence == 1;

    // ロック解放後は正常に更新できること。
    const bool p33Recovered =
        p33Sharing.tryWrite(p33Source) &&
        p33Sharing.tryRead(p33Result) &&
        p33Result.valid &&
        p33Result.currentPosition[0] == 20.0 &&
        p33Result.updateSequence == 2;

    const bool passed33 =
        p33InitialWrite &&
        p33WriteRejected &&
        p33ReadRejected &&
        p33DestinationPreserved &&
        p33SnapshotPreserved &&
        p33Recovered;

    fprintf(stderr, "P33 Replay motion lock contention: %s\n",
        passed33 ? "PASS" : "FAIL");

    // P34: 生存監視の初期状態・開始・終了。
    ReplayWatchdog p34Watchdog;

    const bool p34Initial =
        p34Watchdog.checkMainHeartbeat(0, 100) ==
        ReplayHeartbeatStatus::Inactive &&
        p34Watchdog.checkServoHeartbeat(0, 100) ==
        ReplayHeartbeatStatus::Inactive &&
        !p34Watchdog.updateMainHeartbeat(0) &&
        !p34Watchdog.updateServoHeartbeat(0);

    const bool p34Started =
        !p34Watchdog.tryStartMonitoring(
            ReplayWatchdog::UNINITIALIZED) &&
        p34Watchdog.tryStartMonitoring(0) &&
        !p34Watchdog.tryStartMonitoring(1) &&
        p34Watchdog.checkMainHeartbeat(0, 100) ==
        ReplayHeartbeatStatus::Uninitialized &&
        p34Watchdog.checkServoHeartbeat(0, 100) ==
        ReplayHeartbeatStatus::Uninitialized;

    p34Watchdog.stopMonitoring();

    const bool p34Stopped =
        p34Watchdog.checkMainHeartbeat(200, 100) ==
        ReplayHeartbeatStatus::Inactive &&
        p34Watchdog.checkServoHeartbeat(200, 100) ==
        ReplayHeartbeatStatus::Inactive &&
        !p34Watchdog.updateMainHeartbeat(200) &&
        !p34Watchdog.updateServoHeartbeat(200) &&
        !p34Watchdog.tryStartMonitoring(200);

    const bool passed34 =
        p34Initial &&
        p34Started &&
        p34Stopped;

    fprintf(stderr, "P34 Replay watchdog lifecycle: %s\n",
        passed34 ? "PASS" : "FAIL");

    // P35: 双方向の正常な生存通知。
    ReplayWatchdog p35Watchdog;

    const bool p35Started =
        p35Watchdog.tryStartMonitoring(1000);

    const bool p35MainUpdated =
        p35Watchdog.updateMainHeartbeat(1010) &&
        p35Watchdog.checkMainHeartbeat(1020, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p35Watchdog.checkServoHeartbeat(1020, 100) ==
        ReplayHeartbeatStatus::Uninitialized;

    const bool p35ServoUpdated =
        p35Watchdog.updateServoHeartbeat(1030) &&
        p35Watchdog.checkMainHeartbeat(1040, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p35Watchdog.checkServoHeartbeat(1040, 100) ==
        ReplayHeartbeatStatus::Alive;

    const bool p35Repeated =
        p35Watchdog.updateMainHeartbeat(1050) &&
        p35Watchdog.updateServoHeartbeat(1060) &&
        p35Watchdog.mainHeartbeat.load(
            std::memory_order_seq_cst) == 1050 &&
        p35Watchdog.servoHeartbeat.load(
            std::memory_order_seq_cst) == 1060 &&
        p35Watchdog.checkMainHeartbeat(1070, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p35Watchdog.checkServoHeartbeat(1070, 100) ==
        ReplayHeartbeatStatus::Alive;

    const bool passed35 =
        p35Started &&
        p35MainUpdated &&
        p35ServoUpdated &&
        p35Repeated;

    fprintf(stderr, "P35 Replay heartbeat updates: %s\n",
        passed35 ? "PASS" : "FAIL");

    // P36: 更新停止とタイムアウト境界。
    ReplayWatchdog p36Watchdog;

    const bool p36Started =
        p36Watchdog.tryStartMonitoring(1000);

    // 生存通知が一度も届かない場合。
    const bool p36Uninitialized =
        p36Watchdog.checkMainHeartbeat(1099, 100) ==
        ReplayHeartbeatStatus::Uninitialized &&
        p36Watchdog.checkServoHeartbeat(1099, 100) ==
        ReplayHeartbeatStatus::Uninitialized &&
        p36Watchdog.checkMainHeartbeat(1100, 100) ==
        ReplayHeartbeatStatus::TimedOut &&
        p36Watchdog.checkServoHeartbeat(1100, 100) ==
        ReplayHeartbeatStatus::TimedOut;

    const bool p36Updated =
        p36Watchdog.updateMainHeartbeat(1110) &&
        p36Watchdog.updateServoHeartbeat(1110);

    // メイン側だけ更新が停止した場合。
    const bool p36MainTimeout =
        p36Watchdog.updateServoHeartbeat(1200) &&
        p36Watchdog.checkMainHeartbeat(1209, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p36Watchdog.checkMainHeartbeat(1210, 100) ==
        ReplayHeartbeatStatus::TimedOut &&
        p36Watchdog.checkServoHeartbeat(1210, 100) ==
        ReplayHeartbeatStatus::Alive;

    // サーボ側だけ更新が停止した場合。
    const bool p36ServoTimeout =
        p36Watchdog.updateMainHeartbeat(1290) &&
        p36Watchdog.checkServoHeartbeat(1299, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p36Watchdog.checkServoHeartbeat(1300, 100) ==
        ReplayHeartbeatStatus::TimedOut &&
        p36Watchdog.checkMainHeartbeat(1300, 100) ==
        ReplayHeartbeatStatus::Alive;

    // 判定用時刻の取得後に相手側が更新した場合。
    const bool p36NewerHeartbeat =
        p36Watchdog.updateServoHeartbeat(1310) &&
        p36Watchdog.checkServoHeartbeat(1309, 100) ==
        ReplayHeartbeatStatus::Alive;

    const bool passed36 =
        p36Started &&
        p36Uninitialized &&
        p36Updated &&
        p36MainTimeout &&
        p36ServoTimeout &&
        p36NewerHeartbeat;

    fprintf(stderr, "P36 Replay heartbeat timeout: %s\n",
        passed36 ? "PASS" : "FAIL");

    // P37: 運動状態共有と生存監視の独立性。
    ReplayWatchdog p37Watchdog;
    ReplayMotionSharing p37Sharing;
    ReplayMotionSnapshot p37Source = {};

    const bool p37Started =
        p37Watchdog.tryStartMonitoring(1000) &&
        p37Watchdog.updateMainHeartbeat(1000) &&
        p37Watchdog.updateServoHeartbeat(1000);

    bool p37WriteRejected = false;
    bool p37ServoUpdated = false;

    // 運動状態共有のロック競合を発生させる。
    AcquireSRWLockExclusive(&p37Sharing.lock);

    std::thread p37Worker([&]()
        {
            p37WriteRejected =
                !p37Sharing.tryWrite(p37Source);

            // 運動状態を共有できなくても生存通知を更新する。
            p37ServoUpdated =
                p37Watchdog.updateServoHeartbeat(1090);
        });

    p37Worker.join();

    ReleaseSRWLockExclusive(&p37Sharing.lock);

    ReplayMotionSnapshot p37Result = {};

    const bool p37Independent =
        p37Sharing.tryRead(p37Result) &&
        !p37Result.valid &&
        p37Result.updateSequence == 0 &&
        p37Watchdog.checkServoHeartbeat(1100, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p37Watchdog.checkMainHeartbeat(1100, 100) ==
        ReplayHeartbeatStatus::TimedOut;

    const bool passed37 =
        p37Started &&
        p37WriteRejected &&
        p37ServoUpdated &&
        p37Independent;

    fprintf(stderr, "P37 Replay watchdog independence: %s\n",
        passed37 ? "PASS" : "FAIL");

    // P38: メイン側の生存通知停止と異常通知の連携。
    ReplayWatchdog p38Watchdog;
    ReplayStateManagement p38State;

    const bool p38Prepared =
        p38State.tryPublishData(true) &&
        p38State.tryRequestStart(1, true) &&
        p38State.tryEnterGuiding(1) &&
        p38State.tryRequestPlay(1, true) &&
        p38Watchdog.tryStartMonitoring(1000) &&
        p38Watchdog.updateMainHeartbeat(1000) &&
        p38Watchdog.updateServoHeartbeat(1000);

    // サーボ側は動作しているがメイン側が停止した場合。
    const bool p38FaultDetected =
        p38Watchdog.updateServoHeartbeat(1100) &&
        p38Watchdog.checkMainHeartbeat(1100, 100) ==
        ReplayHeartbeatStatus::TimedOut &&
        p38State.tryEnterFault(
            1, true, ReplayFaultCode::MainHeartbeatLost);

    uint64_t p38Session = 0;
    ReplayFaultCode p38Code = ReplayFaultCode::None;

    const bool p38FaultNotified =
        p38State.getFaultNotification(p38Session, p38Code) &&
        p38Session == 1 &&
        p38Code == ReplayFaultCode::MainHeartbeatLost;

    // 生存通知が再開してもReplayの開始を許可しない。
    const bool p38RestartBlocked =
        p38Watchdog.updateMainHeartbeat(1110) &&
        p38Watchdog.checkMainHeartbeat(1110, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p38State.hasFaultNotification() &&
        !p38State.tryRequestStart(1, true) &&
        !p38State.tryRequestPlay(1, true) &&
        !p38State.tryEnterPlaying(1, true, true);

    // 異常通知後も停止要求を受け付ける。
    const bool p38StopAccepted =
        p38State.tryRequestStop(1) &&
        p38State.hasPendingStopRequest(1) &&
        p38State.tryEnterStoppingFromFault(1, true) &&
        !p38State.tryReleaseData() &&
        !p38State.canModifyData();

    const bool passed38 =
        p38Prepared &&
        p38FaultDetected &&
        p38FaultNotified &&
        p38RestartBlocked &&
        p38StopAccepted;

    fprintf(stderr, "P38 Replay watchdog fault safety: %s\n",
        passed38 ? "PASS" : "FAIL");

    // P39: サーボ側の生存通知停止と停止要求の連携。
    ReplayWatchdog p39Watchdog;
    ReplayStateManagement p39State;

    const bool p39Prepared =
        p39State.tryPublishData(true) &&
        p39State.tryRequestStart(1, true) &&
        p39State.tryEnterGuiding(1) &&
        p39State.tryRequestPlay(1, true) &&
        p39Watchdog.tryStartMonitoring(1000) &&
        p39Watchdog.updateMainHeartbeat(1000) &&
        p39Watchdog.updateServoHeartbeat(1000);

    // メイン側がサーボ側の更新停止を検出する。
    const bool p39StopRequested =
        p39Watchdog.updateMainHeartbeat(1100) &&
        p39Watchdog.checkServoHeartbeat(1100, 100) ==
        ReplayHeartbeatStatus::TimedOut &&
        p39State.tryRequestStop(1) &&
        p39State.hasPendingStopRequest(1);

    // 参照終了が確認できないためデータを隔離する。
    const bool p39Quarantined =
        p39State.tryQuarantineData() &&
        !p39State.canModifyData() &&
        !p39State.tryReleaseData();

    // サーボ側の生存通知が回復しても停止要求を維持する。
    const bool p39RestartBlocked =
        p39Watchdog.updateServoHeartbeat(1110) &&
        p39Watchdog.checkServoHeartbeat(1110, 100) ==
        ReplayHeartbeatStatus::Alive &&
        p39State.hasPendingStopRequest(1) &&
        !p39State.tryRequestStart(1, true) &&
        !p39State.tryRequestPlay(1, true) &&
        !p39State.tryEnterPlaying(1, true, true);

    // サーボ側が停止要求を処理する。
    const bool p39Stopping =
        p39State.tryEnterStoppingByRequest(1) &&
        p39State.hasPendingStopRequest(1) &&
        !p39State.canModifyData() &&
        !p39State.tryReleaseData();

    const bool passed39 =
        p39Prepared &&
        p39StopRequested &&
        p39Quarantined &&
        p39RestartBlocked &&
        p39Stopping;

    fprintf(stderr, "P39 Replay watchdog stop safety: %s\n",
        passed39 ? "PASS" : "FAIL");

    // オフライン試験専用の仮想安全制限値。
    // 実機用の安全制限値ではない。
    const ReplaySafetyLimits limits{
        100, 1000, 10, 5.0, 100.0, 1000.0,
        TEST_REPLAY_WORKSPACE
    };

    // P01: 正常CSVからのデータ生成。
    const bool result01 =
        prepareReplayData("tests/replay/valid_raw.csv", limits);

    const bool passed01 =
        result01 &&
        RawDataReady &&
        ResampledDataReady &&
        !rawData.empty() &&
        !replayData.empty() &&
        ReplayDataValidated &&
        !ReplayReady;

    fprintf(stderr, "P01 Valid CSV: %s\n",
        passed01 ? "PASS" : "FAIL");

    // P02: CSV読み込み失敗。
    // 以前の検査済み状態を試験専用に模擬する。
    ReplayDataValidated = true;

    const bool result02 = prepareReplayData("", limits);

    const bool passed02 =
        !result02 &&
        !RawDataReady &&
        !ResampledDataReady &&
        !ReplayDataValidated &&
        !ReplayReady;

    fprintf(stderr, "P02 CSV load failure: %s\n",
        passed02 ? "PASS" : "FAIL");

    // P03: CSV読み込み成功後のRAW時刻安全検査による拒否。
    ReplayDataValidated = true;

    const bool result03 =
        prepareReplayData("tests/resample/excessive_samples.csv", limits);

    const bool passed03 =
        !result03 &&
        RawDataReady &&
        !ResampledDataReady &&
        !ReplayDataValidated &&
        !ReplayReady;

    fprintf(stderr, "P03 RAW timing rejection: %s\n",
        passed03 ? "PASS" : "FAIL");

    // P04: 正常データ準備後に異常CSVを読み込む。
    const bool result04a =
        prepareReplayData("tests/replay/valid_raw.csv", limits);

    const bool prepared04 =
        result04a &&
        RawDataReady &&
        ResampledDataReady &&
        ReplayDataValidated &&
        !ReplayReady;

    const bool result04b =
        prepareReplayData("tests/csv/invalid_version.csv", limits);

    const bool passed04 =
        prepared04 &&
        !result04b &&
        !RawDataReady &&
        !ResampledDataReady &&
        !ReplayDataValidated &&
        !ReplayReady;

    fprintf(stderr, "P04 Stale state invalidation: %s\n",
        passed04 ? "PASS" : "FAIL");

    // P05: 正常データの安全検査合格後、
// 実機用安全制限値が未設定の場合の拒否を確認する。
    const bool result05a =
        prepareReplayData("tests/replay/valid_raw.csv", limits);

    const bool prepared05 =
        result05a &&
        RawDataReady &&
        ResampledDataReady &&
        ReplayDataValidated &&
        !ReplayReady;

    const bool result05b =
        read_resampled_ReplayData(
            "tests/replay/valid_raw.csv");

    // 旧データと準備フラグが残存していても、
    // 安全検査合格状態と再生許可は無効化される。
    const bool passed05 =
        prepared05 &&
        !result05b &&
        RawDataReady &&
        ResampledDataReady &&
        !ReplayDataValidated &&
        !ReplayReady;

    fprintf(stderr, "P05 Replay entry point: %s\n",
        passed05 ? "PASS" : "FAIL");

    // RAW安全検査で異常データが拒否され、
    // リサンプリングに進まないことを確認する。
    const auto testRawRejection =
        [&](const char* label, const char* filename)
        {
            ReplayDataValidated = true;

            const bool result =
                prepareReplayData(filename, limits);

            const bool passed =
                !result &&
                RawDataReady &&
                !ResampledDataReady &&
                !ReplayDataValidated &&
                !ReplayReady;

            fprintf(stderr, "%s: %s\n",
                label, passed ? "PASS" : "FAIL");

            return passed;
        };

    const bool passed06 = testRawRejection(
        "P06 RAW interval rejection",
        "tests/replay/invalid_interval.csv");

    const bool passed07 = testRawRejection(
        "P07 RAW audio rejection",
        "tests/replay/invalid_audio.csv");

    const bool passed08 = testRawRejection(
        "P08 RAW workspace rejection",
        "tests/replay/invalid_workspace.csv");

    const bool passed09 = testRawRejection(
        "P09 RAW distance rejection",
        "tests/replay/invalid_distance.csv");

    const bool passed10 = testRawRejection(
        "P10 RAW speed rejection",
        "tests/replay/invalid_speed.csv");

    const bool passed11 = testRawRejection(
        "P11 RAW acceleration rejection",
        "tests/replay/invalid_acceleration.csv");

    // P12: RAW検査合格後、リサンプリングによって
    // 最小点数を下回るデータが拒否されることを確認する。
    ReplayDataValidated = true;

    const bool result12 =
        prepareReplayData(
            "tests/replay/invalid_resampled_count.csv", limits);

    const bool passed12 =
        !result12 &&
        RawDataReady &&
        ResampledDataReady &&
        rawData.size() == 3 &&
        replayData.size() == 2 &&
        !ReplayDataValidated &&
        !ReplayReady;

    fprintf(stderr, "P12 Resampled count rejection: %s\n",
        passed12 ? "PASS" : "FAIL");

    // 試験専用の模擬状態を残さない。
    ReplayDataValidated = false;
    ReplayReady = false;

    const bool allPassed =
        passed01 &&
        passed02 &&
        passed03 &&
        passed04 &&
        passed05 &&
        passed06 &&
        passed07 &&
        passed08 &&
        passed09 &&
        passed10 &&
        passed11 &&
        passed12 &&
        passed13 &&
        passed14 &&
        passed15 &&
        passed16 &&
        passed17 &&
        passed18 &&
        passed19 &&
        passed20 &&
        passed21 &&
        passed22 &&
        passed23 &&
        passed24 &&
        passed25 &&
        passed26 &&
        passed27 &&
        passed28 &&
        passed29 &&
        passed30 &&
        passed31 &&
        passed32 &&
        passed33 &&
        passed34 &&
        passed35 &&
        passed36 &&
        passed37 &&
        passed38 &&
        passed39;

    fprintf(stderr, "All prepareReplayData tests: %s\n",
        allPassed ? "PASS" : "FAIL");

    return allPassed;
}

// Touchを使用せずにCSV読み込みと
// リサンプリングを検証する。
static bool testResampleCSV(const char* filename)
{
    // 初期状態では安全性検査が未実施であり、
    // 実機再生も許可されていないことを確認する。
    const bool initialState =
        !ReplayDataValidated && !ReplayReady;

    fprintf(stderr, "Initial Replay state: %s\n",
        initialState ? "PASS" : "FAIL");

    // 試験専用：以前の検査済み状態を模擬する。
    // 通常運用ではtrueへの遷移を許可しない。
    ReplayDataValidated = true;

    // CSV読み込みによる検査結果の無効化を確認する。
    const bool readResult = readMotionCSV(filename);
    const bool readInvalidated =
        !ReplayDataValidated && !ReplayReady;

    fprintf(stderr, "CSV load invalidation: %s\n",
        readInvalidated ? "PASS" : "FAIL");

    bool resampleResult = false;
    bool resampleInvalidated = false;

    if (readResult)
    {
        // 試験専用：検査済み状態を再度模擬する。
        ReplayDataValidated = true;

        resampleResult = resampleReplayData();

        resampleInvalidated =
            !ReplayDataValidated && !ReplayReady;

        fprintf(stderr, "Resampling invalidation: %s\n",
            resampleInvalidated ? "PASS" : "FAIL");
    }

    // 試験終了後に模擬状態を残さない。
    ReplayDataValidated = false;

    const bool result =
        initialState &&
        readResult &&
        readInvalidated &&
        resampleResult &&
        resampleInvalidated;


    // 処理結果と各状態フラグを表示する。
    fprintf(stderr, "Result: %s\n",
        result ? "PASS" : "FAIL");

    fprintf(stderr, "RawDataReady: %s\n",
        RawDataReady ? "true" : "false");

    fprintf(stderr, "ResampledDataReady: %s\n",
        ResampledDataReady ? "true" : "false");

    fprintf(stderr, "ReplayReady: %s\n",
        ReplayReady ? "true" : "false");

    // 入力点数と生成点数を表示する。
    fprintf(stderr, "RAW samples: %zu\n",
        rawData.size());

    fprintf(stderr, "Resampled samples: %zu\n",
        replayData.size());

    // 詳細表示モードでは生成された各サンプルを表示する。
    // 大量出力を防ぐため、100点以下の場合に限定する。
    if (result && VerboseMode &&
        replayData.size() <= 100)
    {
        fprintf(stderr,
            "time_ms,x_mm,y_mm,z_mm,"
            "gimbal1_rad,gimbal2_rad,gimbal3_rad,"
            "buttons,audio_freq_hz,audio_amplitude\n");

        for (const MotionSample& sample : replayData)
        {
            fprintf(stderr,
                "%llu,%.6f,%.6f,%.6f,"
                "%.6f,%.6f,%.6f,%u,%.6f,%.6f\n",
                static_cast<unsigned long long>(
                    sample.time_ms),
                sample.position[0],
                sample.position[1],
                sample.position[2],
                sample.gimbalAngles[0],
                sample.gimbalAngles[1],
                sample.gimbalAngles[2],
                static_cast<unsigned int>(sample.buttons),
                sample.audio_freq_hz,
                sample.audio_amplitude);
        }
    }

    // 異常系試験：CSV読み込み失敗時にも
    // 以前の検査済み状態が解除されることを確認する。
    ReplayDataValidated = true;

    const bool readFailed = !readMotionCSV("");

    const bool readFailurePassed =
        readFailed &&
        !ReplayDataValidated &&
        !ReplayReady &&
        !RawDataReady &&
        !ResampledDataReady;

    fprintf(stderr, "CSV load failure invalidation: %s\n",
        readFailurePassed ? "PASS" : "FAIL");

    // 異常系試験：RAWデータ未準備の状態で
    // リサンプリングを実行する。
    ReplayDataValidated = true;

    const bool resampleFailed = !resampleReplayData();

    const bool resampleFailurePassed =
        resampleFailed &&
        !ReplayDataValidated &&
        !ReplayReady &&
        !ResampledDataReady;

    fprintf(stderr, "Resampling failure invalidation: %s\n",
        resampleFailurePassed ? "PASS" : "FAIL");

    // 試験専用の模擬状態を解除する。
    ReplayDataValidated = false;

    // 正常系・異常系の試験結果を集計する。
    const bool allPassed =
        result &&
        readFailurePassed &&
        resampleFailurePassed;

    fprintf(stderr, "All Replay preparation tests: %s\n",
        allPassed ? "PASS" : "FAIL");

    return allPassed;
}

// 現在のUTC日時をISO 8601形式で取得する。
static std::string getCurrentDateTimeUTC()
{
    SYSTEMTIME st = {};
    GetSystemTime(&st);

    char buffer[32] = {};

    snprintf(
        buffer,
        sizeof(buffer),
        "%04d-%02d-%02dT%02d:%02d:%02dZ",
        static_cast<int>(st.wYear),
        static_cast<int>(st.wMonth),
        static_cast<int>(st.wDay),
        static_cast<int>(st.wHour),
        static_cast<int>(st.wMinute),
        static_cast<int>(st.wSecond));

    return std::string(buffer);
}

// 出力先と同じディレクトリに一時ファイルを生成する。
// 成功時はtrue、失敗時はfalseを返す。
static bool createCSVOutputTempFile(
    const char* filename,
    char(&tempFilename)[MAX_PATH])
{
    // 出力先の絶対パスを取得する。
    char fullPath[MAX_PATH] = {};
    char* filePart = nullptr;

    const DWORD length = GetFullPathNameA(
        filename,
        MAX_PATH,
        fullPath,
        &filePart);

    // パスの取得結果を検査する。
    if (length == 0 ||
        length >= MAX_PATH ||
        filePart == nullptr)
    {
        fprintf(stderr,
            "Cannot resolve output path: %s\n",
            filename);

        return false;
    }

    // ファイル名部分を切り離し、
    // ディレクトリ部分だけを残す。
    *filePart = '\0';

    // 同じディレクトリに一時ファイルを生成する。
    if (GetTempFileNameA(
        fullPath,
        "RnR",
        0,
        tempFilename) == 0)
    {
        fprintf(stderr,
            "Cannot create temporary file: %s\n",
            fullPath);

        return false;
    }

    return true;
}

// CSV出力用の一時ファイルを削除する。
// 削除に失敗した場合は警告を表示する。
static void removeCSVOutputTempFile(
    const char* tempFilename)
{
    if (!DeleteFileA(tempFilename))
    {
        const DWORD errorCode = GetLastError();

        fprintf(stderr,
            "Cannot remove temporary file: %s (error=%lu)\n",
            tempFilename,
            static_cast<unsigned long>(errorCode));
    }
}


// 検査済みの運動データをRnR CSV Version 1.0形式で出力する。
// 正常終了時はtrue、失敗時はfalseを返す。
// 入力データの検査とファイル保護は呼び出し元が担当する。
static bool writeMotionCSVContent(
    const char* filename,
    const std::vector<MotionSample>& data,
    const MotionCSVMetadata& metadata,
    const MotionCSVColumns& columns)
{

    // CSV出力先ファイルを開く。
    std::ofstream file(filename);


    // ファイルを開けなかった場合は処理を中止する。
    if (!file.is_open())
    {
        fprintf(stderr,
            "Cannot open output file: %s\n",
            filename);

        return false;
    }

    // 地域設定に依存しない数値出力形式を使用する。
    // 小数点をピリオドに固定し、桁区切りを使用しない。
    file.imbue(std::locale::classic());

    // 必須メタデータを出力する。
    file << "# format=" << metadata.format << "\n";
    file << "# version=" << metadata.version << "\n";

    // 省略可能なメタデータは、
    // 値が指定されている場合だけ出力する。
    if (!metadata.title.empty())
        file << "# title=" << metadata.title << "\n";

    if (!metadata.device.empty())
        file << "# device=" << metadata.device << "\n";

    if (!metadata.source.empty())
        file << "# source=" << metadata.source << "\n";

    if (!metadata.created_at.empty())
        file << "# created_at=" << metadata.created_at << "\n";

    // 公称サンプリング間隔 [ms]
    if (!metadata.nominal_interval_ms.empty())
        file << "# nominal_interval_ms="
        << metadata.nominal_interval_ms << "\n";

    // 音声周波数および振幅の補間方式
    file << "# interpolation_audio_freq="
        << metadata.interpolation_audio_freq << "\n";

    file << "# interpolation_audio_amplitude="
        << metadata.interpolation_audio_amplitude << "\n";

    // 必須列を出力する。
    // 時刻 [ms]、XYZ座標 [mm]
    file << "time_ms,x_mm,y_mm,z_mm";

    // 省略可能な列は、存在する場合だけ出力する。
    // ジンバル角度 [rad]
    if (columns.gimbal1_rad >= 0)
        file << ",gimbal1_rad";

    if (columns.gimbal2_rad >= 0)
        file << ",gimbal2_rad";

    if (columns.gimbal3_rad >= 0)
        file << ",gimbal3_rad";

    // ボタン状態（ビットマスク）
    if (columns.buttons >= 0)
        file << ",buttons";

    // 音声周波数 [Hz]
    if (columns.audio_freq_hz >= 0)
        file << ",audio_freq_hz";

    // 音声振幅（無次元、0.0～1.0）
    if (columns.audio_amplitude >= 0)
        file << ",audio_amplitude";

    // ヘッダ行を終了する。
    file << "\n";

    // double型の値を再読み込み時に復元できるよう、
    // 必要な有効桁数を指定する。
    file << std::setprecision(
        std::numeric_limits<double>::max_digits10);

    // 全サンプルを1行ずつ出力する。
    for (const MotionSample& sample : data)
    {
        // 必須項目：時刻 [ms]、XYZ座標 [mm]
        file << sample.time_ms
            << "," << sample.position[0]
            << "," << sample.position[1]
            << "," << sample.position[2];

        // ジンバル角度 [rad]
        if (columns.gimbal1_rad >= 0)
            file << "," << sample.gimbalAngles[0];

        if (columns.gimbal2_rad >= 0)
            file << "," << sample.gimbalAngles[1];

        if (columns.gimbal3_rad >= 0)
            file << "," << sample.gimbalAngles[2];

        // ボタン状態（ビットマスク）
        if (columns.buttons >= 0)
            file << "," << sample.buttons;

        // 音声周波数 [Hz]
        if (columns.audio_freq_hz >= 0)
            file << "," << sample.audio_freq_hz;

        // 音声振幅（無次元、0.0～1.0）
        if (columns.audio_amplitude >= 0)
            file << "," << sample.audio_amplitude;

        // サンプル行を終了する。
        file << "\n";
    }

    // ファイルへの書き込み結果を検査する。
    if (!file)
    {
        fprintf(stderr,
            "CSV write failed: %s\n",
            filename);

        return false;
    }

    // ファイルを閉じる。
    // バッファに残っているデータも書き出される。
    file.close();

    // ファイルクローズ時のエラーを検査する。
    if (file.fail())
    {
        fprintf(stderr,
            "CSV close failed: %s\n",
            filename);

        return false;
    }

    // すべての書き込み処理が正常に完了した。
    return true;
}

// CSV保存処理全体を管理する。
// overwrite：既存ファイルへの上書き許可。
static bool writeMotionCSV(
    const char* filename,
    const std::vector<MotionSample>& data,
    const MotionCSVMetadata& metadata,
    const MotionCSVColumns& columns,
    bool overwrite = false)
{
    // メタデータがCSV Version 1.0の仕様に
    // 適合しているか検査する。
    if (!validateCSVMetadata(metadata))
    {
        fprintf(stderr,
            "Invalid CSV metadata.\n");

        return false;
    }

    // 運動データ全体がCSV仕様に適合するか検査する。
    if (!validateMotionData(data))
    {
        return false;
    }

    // 出力先と同じディレクトリに
    // 一時ファイルを生成する。
    char tempFilename[MAX_PATH] = {};

    if (!createCSVOutputTempFile(
        filename, tempFilename))
    {
        return false;
    }

    // 検査済みのデータを一時ファイルに書き出す。
    try
    {
        if (!writeMotionCSVContent(
            tempFilename, data, metadata, columns))
        {
            removeCSVOutputTempFile(tempFilename);

            return false;
        }
    }
    catch (...)
    {
        // 例外発生時にも一時ファイルを削除する。
        removeCSVOutputTempFile(tempFilename);

        // 例外を呼び出し元へ伝える。
        throw;
    }

    // 上書き許可に応じてファイル移動の条件を設定する。
    DWORD moveFlags = 0;

    if (overwrite)
    {
        moveFlags |= MOVEFILE_REPLACE_EXISTING;
    }

    // 一時ファイルを正式ファイルに反映する。
    if (!MoveFileExA(
        tempFilename, filename, moveFlags))
    {
        // エラー番号を取得する。
        const DWORD errorCode = GetLastError();

        fprintf(stderr,
            "Cannot finalize CSV file: %s (error=%lu)\n",
            filename,
            static_cast<unsigned long>(errorCode));

        // 反映に失敗した一時ファイルを削除する。
        removeCSVOutputTempFile(tempFilename);

        return false;
    }

    return true;
}

// リサンプリング済みデータをCSV形式で保存する。
static bool saveResampledMotionCSV(
    const char* filename,
    bool overwrite = false)
{
    // リサンプリングの完了を確認する。
    if (!ResampledDataReady)
    {
        fprintf(stderr, "Resampled data is not ready.\n");
        return false;
    }

    // RAWデータのメタデータをコピーする。
    MotionCSVMetadata metadata = rawMetadata;

    // リサンプリング済みデータ用に更新する。
    metadata.source = "resampled";
    metadata.created_at = getCurrentDateTimeUTC();
    metadata.nominal_interval_ms =
        std::to_string(INTV_RESAMPLE_REPLAY_MS);

    // 共通CSV保存関数を使用する。
    return writeMotionCSV(
        filename,
        replayData,
        metadata,
        rawColumns,
        overwrite);
}

// 記録済み運動データをCSV形式で保存する。
static bool saveRecordedMotionCSV(
    const char* filename,
    bool overwrite = false)
{
    // 出力ファイル名を検査する。
    if (filename == nullptr || filename[0] == '\0')
    {
        fprintf(stderr, "Invalid output filename.\n");
        return false;
    }

    // 記録データの存在を確認する。
    if (recordedData.empty())
    {
        fprintf(stderr, "Recorded data is empty.\n");
        return false;
    }

    try
    {
        // 記録データ用のメタデータを生成する。
        MotionCSVMetadata metadata;

        metadata.format = "RnR";
        metadata.version = "1.0";
        metadata.source = "recorded";
        metadata.created_at = getCurrentDateTimeUTC();
        metadata.nominal_interval_ms =
            std::to_string(INTV_REC);

        // 記録データの全10列を使用する。
        MotionCSVColumns columns;

        columns.time_ms = 0;
        columns.x_mm = 1;
        columns.y_mm = 2;
        columns.z_mm = 3;
        columns.gimbal1_rad = 4;
        columns.gimbal2_rad = 5;
        columns.gimbal3_rad = 6;
        columns.buttons = 7;
        columns.audio_freq_hz = 8;
        columns.audio_amplitude = 9;

        // 共通CSV保存関数を使用する。
        return writeMotionCSV(
            filename,
            recordedData,
            metadata,
            columns,
            overwrite);
    }
    catch (...)
    {
        fprintf(stderr,
            "Exception occurred while saving recorded CSV.\n");

        return false;
    }
}

// CSV処理中に入力ファイルを保護する。
// 読み込みは許可するが、書き込み・削除は許可しない。
class CSVInputFileGuard
{
private:
    HANDLE handle;

public:
    // 入力ファイルを開き、保護を開始する。
    explicit CSVInputFileGuard(const char* filename)
        : handle(CreateFileA(
            filename,
            GENERIC_READ,
            FILE_SHARE_READ,
            nullptr,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            nullptr))
    {
    }

    // オブジェクトの破棄時に保護を解除する。
    ~CSVInputFileGuard()
    {
        if (isValid())
        {
            CloseHandle(handle);
        }
    }

    // ハンドルが正常に取得できたか確認する。
    bool isValid() const
    {
        return handle != INVALID_HANDLE_VALUE;
    }

    // ファイルの識別情報を取得する。
    bool getFileInformation(
        BY_HANDLE_FILE_INFORMATION& info) const
    {
        return isValid() &&
            GetFileInformationByHandle(
                handle, &info) != 0;
    }

    // ハンドルの二重解放を防ぐため、
    // オブジェクトのコピーを禁止する。
    CSVInputFileGuard(
        const CSVInputFileGuard&) = delete;

    CSVInputFileGuard& operator=(
        const CSVInputFileGuard&) = delete;
};

// 入力ファイルと出力ファイルが異なることを確認する。
// 同一ファイルの場合や、安全性を確認できない場合はfalseを返す。
static bool validateCSVOutputTarget(
    const CSVInputFileGuard& inputGuard,
    const char* outputFilename)
{
    // 入力ファイルの識別情報を取得する。
    BY_HANDLE_FILE_INFORMATION inputInfo = {};

    if (!inputGuard.getFileInformation(inputInfo))
    {
        fprintf(stderr,
            "Cannot identify input file.\n");

        return false;
    }

    // 出力先が既存ファイルの場合、その識別情報を取得する。
    HANDLE outputHandle = CreateFileA(
        outputFilename,
        0,
        FILE_SHARE_READ |
        FILE_SHARE_WRITE |
        FILE_SHARE_DELETE,
        nullptr,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        nullptr);

    if (outputHandle == INVALID_HANDLE_VALUE)
    {
        const DWORD errorCode = GetLastError();

        // 出力ファイルがまだ存在しない場合は許可する。
        if (errorCode == ERROR_FILE_NOT_FOUND)
        {
            return true;
        }

        // その他のエラーでは安全性を確認できないため拒否する。
        fprintf(stderr,
            "Cannot identify output file: %s (error=%lu)\n",
            outputFilename,
            static_cast<unsigned long>(errorCode));

        return false;
    }

    BY_HANDLE_FILE_INFORMATION outputInfo = {};

    const bool identified =
        GetFileInformationByHandle(
            outputHandle, &outputInfo) != 0;

    CloseHandle(outputHandle);

    if (!identified)
    {
        fprintf(stderr,
            "Cannot obtain output file information.\n");

        return false;
    }

    // ボリューム番号とファイルインデックスを比較する。
    const bool sameFile =
        inputInfo.dwVolumeSerialNumber ==
        outputInfo.dwVolumeSerialNumber &&
        inputInfo.nFileIndexHigh ==
        outputInfo.nFileIndexHigh &&
        inputInfo.nFileIndexLow ==
        outputInfo.nFileIndexLow;

    // 入力ファイルへの上書きは無条件で禁止する。
    if (sameFile)
    {
        fprintf(stderr,
            "Input and output refer to the same file.\n");

        return false;
    }

    return true;
}

// 入力CSVを保護しながら、
// リサンプリングとCSV保存を一括して実行する。
static bool resampleAndSaveMotionCSV(
    const char* inputFilename,
    const char* outputFilename,
    bool overwrite = false)
{
    // 入力ファイルの保護を開始する。
    CSVInputFileGuard inputGuard(inputFilename);

    if (!inputGuard.isValid())
    {
        fprintf(stderr,
            "Cannot protect input file: %s\n",
            inputFilename);

        return false;
    }

    // 入力ファイルへの上書きを禁止する。
    if (!validateCSVOutputTarget(
        inputGuard, outputFilename))
    {
        return false;
    }

    // 入力CSVを読み込む。
    if (!readMotionCSV(inputFilename))
    {
        return false;
    }

    // 運動データをリサンプリングする。
    if (!resampleReplayData())
    {
        return false;
    }

    // 実機Replayは許可しない。
    ReplayReady = false;

    // リサンプリング済みCSVを保存する。
    return saveResampledMotionCSV(
        outputFilename, overwrite);

    // 関数終了時にinputGuardが破棄され、
    // 入力ファイルの保護が解除される。
}


// 試験専用の一時ファイルを作成する。
// 既存のCSVファイルを上書きしないために使用する。
static bool createCSVTestFile(
    char(&filename)[MAX_PATH])
{
    // Windowsの一時フォルダのパスを取得する。
    char tempPath[MAX_PATH] = {};

    const DWORD length =
        GetTempPathA(MAX_PATH, tempPath);

    if (length == 0 || length >= MAX_PATH)
    {
        fprintf(stderr,
            "Cannot obtain temporary directory.\n");

        return false;
    }

    // 重複しない名前の空ファイルを作成する。
    if (GetTempFileNameA(
        tempPath, "RnR", 0, filename) == 0)
    {
        fprintf(stderr,
            "Cannot create temporary file.\n");

        return false;
    }

    return true;
}

// 2つの運動サンプルの全項目が一致するか検査する。
// CSV書き出し・再読み込みによる情報の欠落を検出する。
static bool equalMotionSample(
    const MotionSample& a,
    const MotionSample& b)
{
    // 時刻（ms）
    if (a.time_ms != b.time_ms)
        return false;

    for (int axis = 0; axis < 3; ++axis)
    {
        // 位置（mm）
        if (a.position[axis] != b.position[axis])
            return false;

        // ジンバル角（rad）
        if (a.gimbalAngles[axis] != b.gimbalAngles[axis])
            return false;
    }

    // ボタン状態
    if (a.buttons != b.buttons)
        return false;

    // 音声周波数（Hz）
    if (a.audio_freq_hz != b.audio_freq_hz)
        return false;

    // 音声振幅（0.0～1.0）
    if (a.audio_amplitude != b.audio_amplitude)
        return false;

    return true;
}

// 2つの運動データについて、点数と全サンプルを比較する。
// 不一致があれば、その位置を表示してfalseを返す。
static bool equalMotionData(
    const std::vector<MotionSample>& a,
    const std::vector<MotionSample>& b)
{
    // サンプル数の一致を確認する。
    if (a.size() != b.size())
    {
        fprintf(stderr,
            "Sample count mismatch: %zu != %zu\n",
            a.size(), b.size());

        return false;
    }

    // 全サンプルを順番に比較する。
    for (size_t i = 0; i < a.size(); ++i)
    {
        if (!equalMotionSample(a[i], b[i]))
        {
            fprintf(stderr,
                "Motion data mismatch at sample %zu.\n",
                i + 1);

            return false;
        }
    }

    return true;
}

// 2つのCSVメタデータの全項目が一致するか検査する。
static bool equalMotionCSVMetadata(
    const MotionCSVMetadata& a,
    const MotionCSVMetadata& b)
{
    return
        a.format == b.format &&
        a.version == b.version &&
        a.title == b.title &&
        a.device == b.device &&
        a.source == b.source &&
        a.created_at == b.created_at &&
        a.nominal_interval_ms == b.nominal_interval_ms &&
        a.interpolation_audio_freq ==
        b.interpolation_audio_freq &&
        a.interpolation_audio_amplitude ==
        b.interpolation_audio_amplitude;
}

// 省略可能な列の有無が一致するか検査する。
// 列番号や列の並び順は比較しない。
static bool equalMotionCSVColumns(
    const MotionCSVColumns& a,
    const MotionCSVColumns& b)
{
    return
        (a.gimbal1_rad >= 0) == (b.gimbal1_rad >= 0) &&
        (a.gimbal2_rad >= 0) == (b.gimbal2_rad >= 0) &&
        (a.gimbal3_rad >= 0) == (b.gimbal3_rad >= 0) &&
        (a.buttons >= 0) == (b.buttons >= 0) &&
        (a.audio_freq_hz >= 0) == (b.audio_freq_hz >= 0) &&
        (a.audio_amplitude >= 0) == (b.audio_amplitude >= 0);
}

// 試験用：ファイルの全内容をバイト列として取得する。
static bool readFileBytes(
    const char* filename,
    std::string& content)
{
    std::ifstream file(
        filename, std::ios::binary);

    if (!file)
    {
        return false;
    }

    content.clear();

    char c;

    while (file.get(c))
    {
        content.push_back(c);
    }

    return file.eof() && !file.bad();
}

// 異常データの拒否と既存ファイルの保全を検査する。
static bool testRejectedWrite(
    const char* filename,
    const std::vector<MotionSample>& data,
    const MotionCSVMetadata& metadata,
    const MotionCSVColumns& columns)
{
    // 書き出し前のファイル内容
    std::string before;

    if (!readFileBytes(filename, before))
    {
        fprintf(stderr, "Cannot read original file.\n");
        return false;
    }

    // 異常データの書き出しを試みる。
    const bool rejected = !writeMotionCSV(
        filename, data, metadata, columns, true);

    // 書き出し後のファイル内容
    std::string after;

    if (!readFileBytes(filename, after))
    {
        fprintf(stderr, "Cannot read file after test.\n");
        return false;
    }

    // ファイル内容が変化していないことを確認する。
    const bool unchanged = (before == after);

    if (!unchanged)
    {
        fprintf(stderr, "File content changed.\n");
    }

    return rejected && unchanged;
}

// Touchを使用せずにCSV書き出し処理を検証する。
// 入力ファイルは指定する。
// 出力ファイルは関数内部で自動生成する
static bool testWriteMotionCSV(
    const char* inputFilename)
    try
{
    // 入力CSVを読み込み、形式を検査する。
    if (!readMotionCSV(inputFilename))
    {
        fprintf(stderr,
            "CSV write test: input error.\n");

        return false;
    }

    // 再読み込みによってrawDataなどが更新されるため、
// 比較用に書き出し前のデータを保存する。
    const std::vector<MotionSample> originalData = rawData;
    const MotionCSVMetadata originalMetadata = rawMetadata;
    const MotionCSVColumns originalColumns = rawColumns;

    // 試験専用の出力ファイルを確保する。
    char outputFilename[MAX_PATH] = {};

    if (!createCSVTestFile(outputFilename))
    {
        return false;
    }

    // 読み込んだ運動データをCSV形式で書き出す。
    bool result = writeMotionCSV(
        outputFilename,
        rawData,
        rawMetadata,
        rawColumns,
        true);

    // 書き出したCSVを再読み込みする。
    if (result)
    {
        result = readMotionCSV(outputFilename);
    }

    // 運動データ全体を比較する。
    if (result)
    {
        result = equalMotionData(
            originalData, rawData);
    }

    // メタデータを比較する。
    if (result)
    {
        result = equalMotionCSVMetadata(
            originalMetadata, rawMetadata);

        if (!result)
        {
            fprintf(stderr,
                "CSV metadata mismatch.\n");
        }
    }

    // 省略可能な列の有無を比較する。
    if (result)
    {
        result = equalMotionCSVColumns(
            originalColumns, rawColumns);

        if (!result)
        {
            fprintf(stderr,
                "CSV columns mismatch.\n");
        }
    }

    // 書き出し結果を表示する。
    fprintf(stderr, "Result: %s\n",
        result ? "PASS" : "FAIL");

    if (result)
    {
        fprintf(stderr, "Output file: %s\n",
            outputFilename);

        fprintf(stderr, "Samples: %zu\n",
            rawData.size());
    }

    // 試験成功時は一時ファイルを削除する。
    // 詳細表示モードでは内容確認のために残す。
    if (result && !VerboseMode)
    {
        if (!DeleteFileA(outputFilename))
        {
            fprintf(stderr,
                "Cannot delete temporary file: %s\n",
                outputFilename);
        }
    }

    return result;
}
catch (const std::bad_alloc&)
{
    // メモリ確保に失敗した場合は試験を中止する。
    fprintf(stderr,
        "Memory allocation failed. CSV write test cancelled.\n");

    return false;
}

// リサンプリング済みCSVの保存と再読み込みを検証する。
static bool testSaveResampledMotionCSV(
    const char* inputFilename)
    try
{
    // リサンプリング未完了時には保存を拒否することを確認する。
    char notReadyFilename[MAX_PATH] = {};

    if (!createCSVTestFile(notReadyFilename))
    {
        return false;
    }

    // 上書きを許可しても、未準備状態では保存できないことを確認する。
    const bool rejected =
        !saveResampledMotionCSV(notReadyFilename, true);

    // 試験用ファイルを削除する。
    DeleteFileA(notReadyFilename);

    fprintf(stderr, "Not-ready rejection: %s\n",
        rejected ? "PASS" : "FAIL");

    if (!rejected)
    {
        return false;
    }

    // CSV読み込みとリサンプリングを行う。
    if (!readMotionCSV(inputFilename) ||
        !resampleReplayData())
    {
        fprintf(stderr,
            "Resampled CSV test: input error.\n");
        return false;
    }

    // 比較用データを退避する。
    const std::vector<MotionSample> originalData = replayData;

    // 保存処理によるRAWデータの変更を検出するために退避する。
    const std::vector<MotionSample> originalRawData = rawData;

    const MotionCSVMetadata originalMetadata = rawMetadata;
    const MotionCSVColumns originalColumns = rawColumns;

    // 保存後に期待されるメタデータを準備する。
    MotionCSVMetadata expectedMetadata = originalMetadata;
    expectedMetadata.source = "resampled";
    expectedMetadata.nominal_interval_ms =
        std::to_string(INTV_RESAMPLE_REPLAY_MS);

    // 試験専用の出力ファイルを確保する。
    char outputFilename[MAX_PATH] = {};

    if (!createCSVTestFile(outputFilename))
    {
        return false;
    }

    // 既存ファイルへの上書きがデフォルトで拒否されることを確認する。
    const bool overwriteRejected =
        !saveResampledMotionCSV(outputFilename);

    fprintf(stderr, "Overwrite rejection: %s\n",
        overwriteRejected ? "PASS" : "FAIL");

    if (!overwriteRejected)
    {
        return false;
    }

    // リサンプリング済みデータを保存する。
    bool result = saveResampledMotionCSV(
        outputFilename, true);

    // 保存処理によってRAWデータが変更されていないことを確認する。
    if (result)
    {
        result = equalMotionData(
            originalRawData, rawData);

        fprintf(stderr, "RAW data preservation: %s\n",
            result ? "PASS" : "FAIL");
    }

    // 保存によってRAWメタデータが変更されていないことを確認する。
    if (result)
    {
        result = equalMotionCSVMetadata(
            originalMetadata, rawMetadata);
    }

    // 実機再生が許可されていないことを確認する。
    if (result)
    {
        result = !ReplayReady;
    }

    // 保存したCSVを再読み込みする。
    if (result)
    {
        result = readMotionCSV(outputFilename);
    }

    // 全サンプルを比較する。
    if (result)
    {
        result = equalMotionData(
            originalData, rawData);
    }

    // 作成日時が記録されていることを確認する。
    if (result)
    {
        result = !rawMetadata.created_at.empty();
    }

    // メタデータを比較する。
    if (result)
    {
        expectedMetadata.created_at =
            rawMetadata.created_at;

        result = equalMotionCSVMetadata(
            expectedMetadata, rawMetadata);
    }

    // 省略可能な列の有無を比較する。
    if (result)
    {
        result = equalMotionCSVColumns(
            originalColumns, rawColumns);
    }

    // 実機再生が許可されていないことを再確認する。
    result = result && !ReplayReady;

    // 試験結果を表示する。
    fprintf(stderr, "Result: %s\n",
        result ? "PASS" : "FAIL");

    fprintf(stderr, "Output file: %s\n",
        outputFilename);

    // 試験成功時は一時ファイルを削除する。
    // 詳細表示モードでは確認用に残す。
    if (result && !VerboseMode)
    {
        if (!DeleteFileA(outputFilename))
        {
            fprintf(stderr,
                "Cannot delete temporary file: %s\n",
                outputFilename);
        }
    }

    return result;
}
catch (const std::bad_alloc&)
{
    fprintf(stderr,
        "Memory allocation failed. "
        "Resampled CSV test cancelled.\n");

    return false;
}

// Record保存処理をTouchなしで検証する。
static bool testSaveRecordedMotionCSV()
{
    bool result = true;

    // 試験結果を表示・集計する。
    auto check = [&](const char* name, bool passed)
        {
            fprintf(stderr, "%s: %s\n",
                name, passed ? "PASS" : "FAIL");

            result = result && passed;
        };

    // 試験専用ファイルを確保する。
    char filename[MAX_PATH] = {};

    if (!createCSVTestFile(filename))
    {
        return false;
    }

    // RC01：空データの保存拒否
    recordedData.clear();

    check("RC01 Empty data rejection",
        !saveRecordedMotionCSV(filename, true));

    // 正常な記録データを3点生成する。
    recordedData.resize(3);

    for (size_t i = 0; i < recordedData.size(); ++i)
    {
        MotionSample& sample = recordedData[i];

        sample.time_ms = i * INTV_REC;

        for (int axis = 0; axis < 3; ++axis)
        {
            sample.position[axis] =
                static_cast<double>(i * 3 + axis);

            sample.gimbalAngles[axis] =
                0.1 * (i * 3 + axis);
        }
    }

    recordedData[1].buttons = 2;
    recordedData[1].audio_freq_hz = 440.0;
    recordedData[1].audio_amplitude = 0.1;

    // 比較用に元データを退避する。
    const std::vector<MotionSample> originalData =
        recordedData;

    // RC02：既存ファイルへの上書き拒否
    check("RC02 Overwrite rejection",
        !saveRecordedMotionCSV(filename));

    // RC03：保存失敗後のデータ保持
    check("RC03 Data preservation after failure",
        equalMotionData(originalData, recordedData));

    // RC04：明示的な上書き保存
    const bool saved =
        saveRecordedMotionCSV(filename, true);

    check("RC04 Explicit overwrite", saved);

    // RC05：保存CSVの再読み込み
    const bool loaded =
        saved && readMotionCSV(filename);

    check("RC05 CSV reload", loaded);

    // RC06：全サンプルの一致
    check("RC06 Round trip",
        loaded && equalMotionData(originalData, rawData));

    // RC07：メタデータの確認
    check("RC07 Metadata",
        loaded &&
        rawMetadata.format == "RnR" &&
        rawMetadata.version == "1.0" &&
        rawMetadata.source == "recorded" &&
        !rawMetadata.created_at.empty() &&
        rawMetadata.nominal_interval_ms ==
        std::to_string(INTV_REC));

    // RC08：保存成功後のデータ保持
    check("RC08 Data preservation after success",
        equalMotionData(originalData, recordedData));

    // RC09：不正な時刻系列の拒否
    recordedData[1].time_ms = 0;

    check("RC09 Invalid timestamp rejection",
        !saveRecordedMotionCSV(filename, true));

    // RC10：不正データ保存失敗後のファイル保護
    check("RC10 Existing CSV preservation",
        saved &&
        readMotionCSV(filename) &&
        equalMotionData(originalData, rawData));

    // RC11：不正な出力先の拒否
    recordedData = originalData;

    const std::string invalidPath =
        std::string(filename) + "\\record.csv";

    check("RC11 Invalid output path",
        !saveRecordedMotionCSV(invalidPath.c_str()));

    // RC12：保存失敗後のデータ保持
    check("RC12 Data preservation",
        equalMotionData(originalData, recordedData));

    // RC13：実機再生が許可されていないこと
    check("RC13 Replay safety", !ReplayReady);

    // 試験終了処理
    recordedData.clear();

    fprintf(stderr, "Result: %s\n",
        result ? "PASS" : "FAIL");

    if (result && !VerboseMode)
    {
        DeleteFileA(filename);
    }
    else
    {
        fprintf(stderr, "Output file: %s\n", filename);
    }

    return result;
}


// 入力ファイル保護クラスの単体試験
static bool testCSVInputFileGuard()
{
    // 試験専用の一時ファイルを確保する。
    char filename[MAX_PATH] = {};

    if (!createCSVTestFile(filename))
    {
        return false;
    }

    bool result = true;

    // 試験結果を表示・集計する。
    auto report = [&result](
        const char* id, bool passed)
        {
            fprintf(stderr, "%s: %s\n",
                id, passed ? "PASS" : "FAIL");

            result = result && passed;
        };

    // 保護ハンドルの有効範囲
    {
        CSVInputFileGuard guard(filename);

        // G01：保護ハンドルの取得
        report("G01", guard.isValid());

        // G02：読み込みの許可
        {
            std::ifstream file(filename);
            report("G02", file.is_open());
        }

        // G03：書き込みの拒否
        HANDLE h = CreateFileA(
            filename,
            GENERIC_WRITE,
            FILE_SHARE_READ,
            nullptr,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            nullptr);

        DWORD error = GetLastError();

        report("G03",
            h == INVALID_HANDLE_VALUE &&
            error == ERROR_SHARING_VIOLATION);

        if (h != INVALID_HANDLE_VALUE)
        {
            CloseHandle(h);
        }

        // G04：削除の拒否
        BOOL deleted = DeleteFileA(filename);
        error = GetLastError();

        report("G04",
            !deleted &&
            error == ERROR_SHARING_VIOLATION);

    } // デストラクタによって保護が解除される。

    // G05：保護解除後の書き込み許可
    HANDLE h = CreateFileA(
        filename,
        GENERIC_WRITE,
        FILE_SHARE_READ,
        nullptr,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        nullptr);

    report("G05", h != INVALID_HANDLE_VALUE);

    if (h != INVALID_HANDLE_VALUE)
    {
        CloseHandle(h);
    }

    // G06：保護解除後の削除許可
    report("G06", DeleteFileA(filename) != 0);

    return result;
}

// CSV書き出し関数の単体試験。
// CSV読み込みおよびTouchの初期化は行わない。
static bool testWriteMotionCSVUnit()
{
    // 正常なメタデータを生成する。
    MotionCSVMetadata metadata;
    metadata.format = "RnR";
    metadata.version = "1.0";
    metadata.source = "generated";
    metadata.nominal_interval_ms = "10";

    // 必須列のみを使用する。
    MotionCSVColumns columns;
    columns.time_ms = 0;
    columns.x_mm = 1;
    columns.y_mm = 2;
    columns.z_mm = 3;

    // 正常な運動データを3点生成する。
    std::vector<MotionSample> data(3);

    for (size_t i = 0; i < data.size(); ++i)
    {
        // 時刻 [ms]
        data[i].time_ms = i * 10;

        // 位置 [mm]
        data[i].position[0] =
            static_cast<double>(i);
    }

    // 試験専用の一時ファイルを確保する。
    char filename[MAX_PATH] = {};

    if (!createCSVTestFile(filename))
    {
        return false;
    }

    // W01：正常データの書き出し
    bool result = writeMotionCSV(
        filename, data, metadata, columns, true);

    fprintf(stderr, "W01: %s\n",
        result ? "PASS" : "FAIL");

    // 異常系試験用のメタデータ
    MotionCSVMetadata invalidMetadata;

    // W02：不正なフォーマット名
    invalidMetadata = metadata;
    invalidMetadata.format = "Invalid";

    bool passed = testRejectedWrite(
        filename, data, invalidMetadata, columns);

    fprintf(stderr, "W02: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W03：未対応のバージョン
    invalidMetadata = metadata;
    invalidMetadata.version = "2.0";

    passed = testRejectedWrite(
        filename, data, invalidMetadata, columns);

    fprintf(stderr, "W03: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W04：不正な公称サンプリング間隔 [ms]
    invalidMetadata = metadata;
    invalidMetadata.nominal_interval_ms = "0";

    passed = testRejectedWrite(
        filename, data, invalidMetadata, columns);

    fprintf(stderr, "W04: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W05：未対応の補間方式
    invalidMetadata = metadata;
    invalidMetadata.interpolation_audio_freq = "cubic";

    passed = testRejectedWrite(
        filename, data, invalidMetadata, columns);

    fprintf(stderr, "W05: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // 異常系試験用の運動データ
    std::vector<MotionSample> invalidData;

    // W06：運動データが空
    invalidData.clear();

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W06: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W07：開始時刻が0 msではない
    invalidData = data;
    invalidData[0].time_ms = 1;

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W07: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W08：時刻の重複
    invalidData = data;
    invalidData[1].time_ms = 0;

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W08: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W09：時刻の逆転
    invalidData = data;
    invalidData[2].time_ms = 5;

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W09: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W10：位置 [mm] がNaN
    invalidData = data;
    invalidData[1].position[0] =
        std::numeric_limits<double>::quiet_NaN();

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W10: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W11：位置 [mm] が無限大
    invalidData = data;
    invalidData[1].position[0] =
        std::numeric_limits<double>::infinity();

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W11: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W12：ジンバル角度 [rad] が無限大
    invalidData = data;
    invalidData[1].gimbalAngles[0] =
        std::numeric_limits<double>::infinity();

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W12: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W13：不正なボタン状態
    invalidData = data;
    invalidData[1].buttons = 4;

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W13: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W14：音声周波数 [Hz] が負
    invalidData = data;
    invalidData[1].audio_freq_hz = -1.0;

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W14: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W15：音声振幅が負
    invalidData = data;
    invalidData[1].audio_amplitude = -0.1;

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W15: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W16：音声振幅が上限を超える
    invalidData = data;
    invalidData[1].audio_amplitude = 1.1;

    passed = testRejectedWrite(
        filename, invalidData, metadata, columns);

    fprintf(stderr, "W16: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W17：正式ファイルへの反映に失敗する場合
    // Windowsのファイル名に使用できない文字を指定する。
    passed = !writeMotionCSV(
        "invalid<filename>.csv",
        data, metadata, columns);

    fprintf(stderr, "W17: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W18：存在しないファイルへの新規保存

    // 既存の試験用ファイルを削除する。
    passed = DeleteFileA(filename) != 0;

    if (passed)
    {
        // 上書き許可を指定せずに保存する。
        passed = writeMotionCSV(
            filename, data, metadata, columns);
    }

    fprintf(stderr, "W18: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

 // W19：デフォルトでの上書き拒否
// W18で生成したファイルへの再保存を試みる。
    passed = !writeMotionCSV(
        filename, data, metadata, columns);

    fprintf(stderr, "W19: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W20：上書き拒否時の既存ファイルの保全
    std::string beforeBytes;
    std::string afterBytes;

    // 上書き試行前のファイル内容を取得する。
    passed = readFileBytes(filename, beforeBytes);

    if (passed)
    {
        // 元のデータとは異なる運動データを用意する。
        std::vector<MotionSample> modifiedData = data;
        modifiedData[0].position[0] += 1.0;

        // 上書き許可を指定せずに保存を試みる。
        passed = !writeMotionCSV(
            filename, modifiedData, metadata, columns);
    }

    if (passed)
    {
        // 上書き試行後のファイル内容を取得する。
        passed = readFileBytes(filename, afterBytes);
    }

    if (passed)
    {
        // ファイル内容が完全に一致することを確認する。
        passed = (beforeBytes == afterBytes);
    }

    fprintf(stderr, "W20: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W21：明示的な上書き許可

    // 元のデータとは異なる運動データを用意する。
    std::vector<MotionSample> overwriteData = data;
    overwriteData[0].position[0] += 2.0;

    // 明示的に上書きを許可して保存する。
    passed = writeMotionCSV(
        filename, overwriteData, metadata, columns, true);

    fprintf(stderr, "W21: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;

    // W22：上書き後のCSV内容の検証

    // 上書き後のCSVを読み込む。
    passed = readMotionCSV(filename);

    if (passed)
    {
        // サンプル数が一致することを確認する。
        passed = (rawData.size() == overwriteData.size());
    }

    if (passed)
    {
        // 変更したX座標が反映されていることを確認する。
        passed = (
            rawData[0].position[0] ==
            overwriteData[0].position[0]);
    }

    fprintf(stderr, "W22: %s\n",
        passed ? "PASS" : "FAIL");

    result = result && passed;



    // 成功時は一時ファイルを削除する。
    if (result && !VerboseMode)
    {
        DeleteFileA(filename);
    }
    else
    {
        fprintf(stderr, "Output file: %s\n",
            filename);
    }

    return result;
}

// Record開始前に出力先を検査する。
// ファイルの作成や変更は行わない。
static bool checkRecordOutputPath(
    const char* filename,
    bool overwrite)
{
    const DWORD attributes = GetFileAttributesA(filename);

    if (attributes == INVALID_FILE_ATTRIBUTES)
    {
        const DWORD errorCode = GetLastError();

        if (errorCode == ERROR_FILE_NOT_FOUND)
            return true;

        fprintf(stderr,
            "Cannot access output path. Windows error: %lu\n",
            static_cast<unsigned long>(errorCode));

        return false;
    }

    if (attributes & FILE_ATTRIBUTE_DIRECTORY)
    {
        fprintf(stderr,
            "Output path is a directory.\n");

        return false;
    }

    if (!overwrite)
    {
        fprintf(stderr,
            "Output file already exists. Use --overwrite.\n");

        return false;
    }

    return true;
}

// 記録処理の終了状態。
// 正常な記録完了、利用者による中止、異常終了を区別する。
enum class RecordResult
{
    Completed,
    Cancelled,
    Failed
};

// Record専用のメインループ
// 記録開始待機と記録のみを担当する。
// デバイスの解放およびCSV保存は呼び出し元で行う。
static RecordResult recordMainLoop()
{
    const bool ja = strcmp(Language, "ja") == 0;

    DeviceStateStruct buttonState = {};
    HDint previousButtons = 0;

    fprintf(stderr, "%s\n", ja
        ? "RキーまたはTouchボタン1で記録を開始します。Qキーで終了します。"
        : "Press R or Touch Button 1 to record. Q to quit.");

    // 記録開始を待つ。
    while (true)
    {
        // 記録開始待機中も、記録中と同じ異常検出処理を使用する。
        // 状態取得に失敗した場合は記録を開始せず、異常終了する。
        if (!getRecordDeviceState(buttonState))
        {
            fprintf(stderr, "%s\n", ja
                ? "デバイス異常を検出しました。記録を中止します。"
                : "Device error detected. Recording aborted.");

            return RecordResult::Failed;
        }

        const HDint currentButtons = buttonState.buttons;

        bool startRecord =
            (currentButtons & HD_DEVICE_BUTTON_1) &&
            !(previousButtons & HD_DEVICE_BUTTON_1);

        previousButtons = currentButtons;

        if (_kbhit())
        {
            const int key = toupper(getch());

            if (key == 'Q')
                return RecordResult::Cancelled;

            if (key == 'R')
                startRecord = true;
        }

        if (startRecord)
        {
            if (!RecordDeviceState())
                return RecordResult::Failed;

            break;
        }

        Sleep(1);
    }

    // 記録終了に使用したキーを消費する。
    while (_kbhit())
        getch();

    // 空の記録データは正常終了として扱わない。
    if (recordedData.empty())
        return RecordResult::Failed;

    return RecordResult::Completed;
}

// 記録済みデータの保存と再保存を担当する。
// 必ずデバイス解放後に呼び出すこと。
static int saveRecordedDataWithRetry(
    const char* outputFilename,
    bool overwrite)
{
    const bool ja = strcmp(Language, "ja") == 0;

    // 保存失敗時は記録データを保持して再試行する。
    while (true)
    {
        if (saveRecordedMotionCSV(
            outputFilename, overwrite))
        {
            fprintf(stderr, "%s%s\n", ja
                ? "保存しました："
                : "Saved to: ",
                outputFilename);

            return 0;
        }

        fprintf(stderr, "%s\n", ja
            ? "保存に失敗しました。Sキーで再保存、Qキーで終了します。"
            : "Save failed. S to retry, Q to quit.");

        while (true)
        {
            const int key = toupper(getch());

            if (key == 'S')
                break;

            if (key == 'Q')
            {
                fprintf(stderr, "%s\n", ja
                    ? "未保存データを破棄しますか？ Yで破棄、Nで戻ります。"
                    : "Discard unsaved data? Y: yes, N: no.");

                const int answer = toupper(getch());

                if (answer == 'Y')
                    return 1;

                fprintf(stderr, "%s\n", ja
                    ? "Sキーで再保存、Qキーで終了します。"
                    : "S to retry, Q to quit.");
            }
        }
    }
}

// スケジューラ起動後の共通終了処理。
// 音声を停止し、Touchと音声デバイスを解放する。
// RecordモードではCSV保存前に実行する。
static bool releaseDeviceResources(HHD hHD)
{
    // Touchの解放処理全体の成否を保持する。
    bool success = true;
    // 安全性を優先し、音声処理より先に
    // Touchのスケジューラを停止する。
    HDErrorInfo error;

    hdStopScheduler();

    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error,
            "Failed to stop scheduler.");
        success = false;
    }

    // 有効なコールバックのみ登録解除する。
    if (hGravityWell != HD_INVALID_HANDLE)
    {
        hdUnschedule(hGravityWell);

        if (HD_DEVICE_ERROR(error = hdGetError()))
        {
            hduPrintError(stderr, &error,
                "Failed to unschedule callback.");
            success = false;
        }
        else
        {
            hGravityWell = HD_INVALID_HANDLE;
        }
    }

    // 途中でエラーが発生しても、
    // 残りの解放処理を可能な限り実行する。
    hdDisableDevice(hHD);

    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error,
            "Failed to disable device.");
        success = false;
    }

    // Touchの解放処理後に音声を停止・解放する。
    // 音声停止と音声デバイスの解放を一括して行う。
    if (!CloseAudio())
    {
        success = false;

        fprintf(stderr, "%s\n",
            strcmp(Language, "ja") == 0
            ? "音声デバイスの解放に失敗しました。"
            : "Failed to release the audio device.");
    }

    return success;
}


// 統合試験専用の固定軌道を生成・検査する。
// メインスレッド専用。通常Replayのデータと許可フラグは変更しない。
static bool prepareIntegrationTestData(
    const ReplayStateManagement& state,
    std::vector<MotionSample>& data,
    size_t sampleCount = 3)
{
    // 公開中および隔離中のデータ変更を禁止する。
    if (!state.canModifyData())
    {
        return false;
    }

    // 固定試験軌道のサンプル数を確認する。
    if (sampleCount < 3 ||
        (sampleCount > 100 && sampleCount != 1000))
    {
        return false;
    }

    // 1,000点の場合は実機停止試験用の長時間軌道とする。
    const bool longTrajectory = (sampleCount == 1000);
    const double stepDistanceMm = longTrajectory ? 0.05 : 0.5;

    // 固定試験データを一時領域に生成する。
    std::vector<MotionSample> candidate(sampleCount);

    for (size_t i = 0; i < candidate.size(); ++i)
    {
        candidate[i].time_ms = i * 10;
        candidate[i].position[0] =
            static_cast<double>(i) * stepDistanceMm;
    }

    // 試験専用の仮想安全制限値。
    // 実機用の安全制限値ではない。
    const ReplaySafetyLimits limits{
        longTrajectory ? 1000u : 100u,
        longTrajectory ? 10000u : 1000u,
        10, 5.0, 100.0, 1000.0,
        TEST_REPLAY_WORKSPACE
    };

    // 音声情報を持たない無音データとして検査する。
    const MotionCSVMetadata metadata{};
    const MotionCSVColumns columns{};

    // 既存の安全検査機構を再利用する。
    if (!validateReplaySafetyLimits(limits) ||
        candidate.size() < 3 ||
        !validateRawReplayTiming(candidate, limits) ||
        !validateResampledReplayTiming(candidate, limits) ||
        !validateReplayAudio(candidate, metadata, columns) ||
        !validateReplayPositions(candidate) ||
        !validateReplayWorkspace(candidate, limits) ||
        !validateReplayStepDistance(candidate, limits) ||
        !validateReplaySpeed(candidate, limits) ||
        !validateReplayAcceleration(candidate, limits))
    {
        return false;
    }

    // 全検査合格後にのみ格納データを更新する。
    data.swap(candidate);

    return true;
}


// 統合試験専用のメイン側制御を開始する。
// デバイス初期化および力覚出力は行わない。
static bool startIntegrationMainControl(
    ReplayStateManagement& state,
    ReplayWatchdog& watchdog,
    std::vector<MotionSample>& data,
    uint64_t now,
    size_t sampleCount = 3)
{
    // 指定されたサンプル数の固定試験データを生成・検査する。
    if (!prepareIntegrationTestData(state, data, sampleCount))
    {
        return false;
    }

    // 検査済みデータを公開して凍結する。
    if (!state.tryPublishData(true))
    {
        return false;
    }

    // 生存監視を開始する。
    if (!watchdog.tryStartMonitoring(now) ||
        !watchdog.updateMainHeartbeat(now))
    {
        // 開始失敗時も公開済みデータを保護する。
        state.tryRequestStop(1);
        state.tryQuarantineData();

        return false;
    }

    // 統合試験専用の開始要求を発行する。
    if (!state.tryRequestStart(1, true))
    {
        state.tryRequestStop(1);
        state.tryQuarantineData();

        return false;
    }

    return true;
}

// 統合試験専用のメイン側管理情報。
struct IntegrationMainStatus
{
    ReplayMotionSnapshot motion{};

    uint64_t faultSession = 0;
    ReplayFaultCode faultCode = ReplayFaultCode::None;

    bool servoTimedOut = false;
    bool stopRequested = false;
    uint64_t stopRequestedAt = 0;
};

// オフライン試験および力覚無効実機接続試験の到達許容距離。
static constexpr double INTEGRATION_ARRIVAL_DISTANCE_MM = 0.1;
static constexpr double DEVICE_TEST_ARRIVAL_DISTANCE_MM = 10.0;

// メイン側監視処理の1反復を実行する。
// 時刻および利用者操作はオフライン試験で模擬する。
static void updateIntegrationMainControl(
    ReplayStateManagement& state,
    ReplayWatchdog& watchdog,
    ReplayMotionSharing& sharing,
    IntegrationMainStatus& status,
    const std::vector<MotionSample>& data,
    uint64_t now,
    bool userPermitted,
    bool userRequestedStop,
    double arrivalDistanceMm = INTEGRATION_ARRIVAL_DISTANCE_MM)
{
    // 統合試験共通の設定値。
    constexpr uint64_t SERVO_TIMEOUT_MS = 100;
    constexpr uint64_t STOP_TIMEOUT_MS = 200;
    constexpr uint64_t MOTION_MAX_AGE_MS = 50;

    // 参照終了済みの場合は凍結を解除する。
    if (state.tryReleaseData())
    {
        watchdog.stopMonitoring();
        return;
    }

    if (state.canModifyData())
    {
        return;
    }

    // 生存通知を更新し、サーボ側の生存状態を確認する。
    watchdog.updateMainHeartbeat(now);

    if (watchdog.checkServoHeartbeat(
        now, SERVO_TIMEOUT_MS) ==
        ReplayHeartbeatStatus::TimedOut)
    {
        status.servoTimedOut = true;
    }

    // 独立した異常情報を取得する。
    const bool faultDetected =
        state.getFaultNotification(
            status.faultSession,
            status.faultCode);

    // 異常および停止要求を再生許可より優先する。
    if (faultDetected ||
        status.servoTimedOut ||
        userRequestedStop ||
        state.hasPendingStopRequest(1))
    {
        if (!status.stopRequested)
        {
            if (state.tryRequestStop(1) ||
                state.hasPendingStopRequest(1))
            {
                status.stopRequested = true;
                status.stopRequestedAt = now;
            }
        }
    }

    // 停止処理中は再生許可を発行しない。
    if (status.stopRequested)
    {
        // 停止応答が得られない場合は隔離する。
        if (now >= status.stopRequestedAt &&
            now - status.stopRequestedAt >= STOP_TIMEOUT_MS)
        {
            state.tryQuarantineData();
        }

        return;
    }

    if (faultDetected ||
        status.servoTimedOut ||
        userRequestedStop)
    {
        return;
    }

    // 非待機で運動状態を取得する。
    // 取得失敗時は前回の取得結果を保持する。
    sharing.tryRead(status.motion);

    // 有効かつ新鮮な運動状態のみ到達判定に使用する。
    if (!status.motion.valid ||
        status.motion.updateSequence == 0 ||
        now < status.motion.updatedAt ||
        now - status.motion.updatedAt > MOTION_MAX_AGE_MS ||
        data.empty())
    {
        return;
    }

    // 現在位置と軌道開始位置との距離を計算する。
    double distanceSquared = 0.0;

    for (int axis = 0; axis < 3; ++axis)
    {
        const double delta =
            status.motion.currentPosition[axis] -
            data.front().position[axis];

        distanceSquared += delta * delta;
    }

    // 開始位置到達と利用者の明示的許可を確認する。
    if (distanceSquared <=
        arrivalDistanceMm * arrivalDistanceMm &&
        userPermitted)
    {
        state.tryRequestPlay(1, true);
    }
}

// 統合試験専用のサーボ側管理情報。
// サーボスレッドのみが読み書きする。
struct IntegrationServoStatus
{
    uint64_t closedSession = 0;

    // 参照中の読み取り専用軌道データ。
    const std::vector<MotionSample>* trajectory = nullptr;

    // 参照対象のセッション番号。
    uint64_t trajectorySession = 0;

    // Guiding時の目標位置。
    double targetPosition[3] = {};

    // 目標位置の有効性。
    bool targetValid = false;

    // 再生開始時刻。
    uint64_t playbackStartedAt = 0;

    // 前回の再生時刻。
    uint64_t playbackLastAt = 0;

    // 再生経過時間。
    uint64_t playbackElapsedMs = 0;

    // 再生時間管理の有効性。
    bool playbackTimeValid = false;

    // 再生中の補間区間の始点番号。
    size_t playbackSampleIndex = 0;

    // 補間区間管理情報の有効性。
    bool playbackSampleValid = false;

    // 補間区間管理情報を無効化・初期化する。
    void resetPlaybackSample()
    {
        playbackSampleValid = false;
        playbackSampleIndex = 0;
    }

    // 再生時間管理情報を無効化・初期化する。
    void resetPlaybackTime()
    {
        playbackTimeValid = false;
        playbackStartedAt = 0;
        playbackLastAt = 0;
        playbackElapsedMs = 0;
    }

    // 参照中の軌道の先頭位置を取得する。
    bool tryGetInitialPosition(
        uint64_t session,
        double(&position)[3]) const
    {
        if (closedSession != 0 ||
            session == 0 ||
            trajectorySession != session ||
            trajectory == nullptr ||
            trajectory->empty())
        {
            return false;
        }

        for (int axis = 0; axis < 3; ++axis)
        {
            position[axis] =
                trajectory->front().position[axis];
        }

        return true;
    }
};

// 再生経過時間に対応する補間区間を検索する。
// 成功時のみ結果の区間番号を更新する。
static bool tryFindPlaybackSampleInterval(
    const std::vector<MotionSample>* trajectory,
    size_t currentIndex,
    uint64_t elapsedTimeMs,
    size_t& resultIndex)
{
    // 軌道参照の有効性を確認する。
    if (trajectory == nullptr)
    {
        return false;
    }

    const size_t count = trajectory->size();

    // サンプル数の前提条件を確認する。
    if (count < 2 || count > MAX_RESAMPLED_SAMPLES)
    {
        return false;
    }

    // 区間終点を安全に参照できることを確認する。
    if (currentIndex > count - 2)
    {
        return false;
    }

    const uint64_t t0 =
        (*trajectory)[currentIndex].time_ms;

    const uint64_t t1 =
        (*trajectory)[currentIndex + 1].time_ms;

    // 不正な時刻順序・逆方向移動・終端到達を拒否する。
    if (t1 <= t0 ||
        elapsedTimeMs < t0 ||
        elapsedTimeMs >= trajectory->back().time_ms)
    {
        return false;
    }

    // 現在の半開区間に含まれる場合はそのまま採用する。
    if (elapsedTimeMs < t1)
    {
        resultIndex = currentIndex;
        return true;
    }

    // 現在区間から最大4区間先まで順方向に探索する。
    constexpr size_t MAX_FORWARD_STEPS = 4;
    size_t index = currentIndex;

    for (size_t step = 0; step < MAX_FORWARD_STEPS; ++step)
    {
        // 最終区間を越えて移動しない。
        if (index >= count - 2)
        {
            return false;
        }

        ++index;

        const uint64_t begin =
            (*trajectory)[index].time_ms;

        const uint64_t end =
            (*trajectory)[index + 1].time_ms;

        // 不正な区間を拒否する。
        if (end <= begin || elapsedTimeMs < begin)
        {
            return false;
        }

        // 半開区間に含まれる場合は検索成功。
        if (elapsedTimeMs < end)
        {
            resultIndex = index;
            return true;
        }
    }

    // 未探索の区間が存在することを確認する。
    if (index >= count - 2)
    {
        return false;
    }

    // 未探索範囲を半開区間として管理する。
    size_t low = index + 1;
    size_t high = count - 1;

    constexpr size_t MAX_BINARY_STEPS = 20;

    for (size_t step = 0;
        step < MAX_BINARY_STEPS && low < high;
        ++step)
    {
        // 加算によるオーバーフローを避ける。
        const size_t mid = low + (high - low) / 2;

        const uint64_t begin =
            (*trajectory)[mid].time_ms;

        const uint64_t end =
            (*trajectory)[mid + 1].time_ms;

        // 不正な区間を拒否する。
        if (end <= begin)
        {
            return false;
        }

        if (elapsedTimeMs < begin)
        {
            // 探索範囲の後半を除外する。
            high = mid;
        }
        else if (elapsedTimeMs >= end)
        {
            // 探索範囲の前半を除外する。
            low = mid + 1;
        }
        else
        {
            // 対応する補間区間を確定する。
            resultIndex = mid;
            return true;
        }
    }

    // 探索範囲消滅または探索上限到達。
    return false;
}

// 指定された補間区間から目標位置を計算する。
// 成功時のみ結果のXYZ座標を更新する。
static bool tryInterpolatePlaybackPosition(
    const std::vector<MotionSample>* trajectory,
    size_t intervalIndex,
    uint64_t elapsedTimeMs,
    double(&resultPosition)[3])
{
    // 軌道参照の有効性を確認する。
    if (trajectory == nullptr)
    {
        return false;
    }

    const size_t count = trajectory->size();

    // サンプル数の前提条件を確認する。
    if (count < 2 || count > MAX_RESAMPLED_SAMPLES)
    {
        return false;
    }

    // 区間終点を安全に参照できることを確認する。
    if (intervalIndex > count - 2)
    {
        return false;
    }

    const MotionSample& begin =
        (*trajectory)[intervalIndex];

    const MotionSample& end =
        (*trajectory)[intervalIndex + 1];

    const uint64_t t0 = begin.time_ms;
    const uint64_t t1 = end.time_ms;

    // 時刻差と半開区間の成立条件を確認する。
    if (t1 <= t0 ||
        elapsedTimeMs < t0 ||
        elapsedTimeMs >= t1)
    {
        return false;
    }

    // 整数で時刻差を求めてからdouble型に変換する。
    const double alpha =
        static_cast<double>(elapsedTimeMs - t0) /
        static_cast<double>(t1 - t0);

    // 補間係数の妥当性を確認する。
    if (!std::isfinite(alpha) ||
        alpha < 0.0 || alpha > 1.0)
    {
        return false;
    }

    // 全軸の計算が成功するまで結果を一時保持する。
    double candidate[3] = {};

    for (size_t axis = 0; axis < 3; ++axis)
    {
        const double p0 = begin.position[axis];
        const double p1 = end.position[axis];

        // 始点・終点座標の有限性を確認する。
        if (!std::isfinite(p0) ||
            !std::isfinite(p1))
        {
            return false;
        }

        // 線形補間によって目標位置を計算する。
        candidate[axis] =
            p0 + alpha * (p1 - p0);

        // 補間結果の有限性を確認する。
        if (!std::isfinite(candidate[axis]))
        {
            return false;
        }
    }

    // 全軸の検査成功後に結果を確定する。
    for (size_t axis = 0; axis < 3; ++axis)
    {
        resultPosition[axis] = candidate[axis];
    }

    return true;
}

// 統合試験専用の模擬デバイス状態。
struct IntegrationDeviceState
{
    double position[3] = {};
    bool readSucceeded = true;
};

// 力覚無効実機接続試験用のコールバック接続情報。
// 各オブジェクトの所有権は保持しない。
struct ReplayDeviceTestContext
{
    ReplayStateManagement& state;
    ReplayWatchdog& watchdog;
    ReplayMotionSharing& sharing;
    IntegrationServoStatus& servoStatus;

    // 公開される軌道データへの読み取り専用参照。
    const std::vector<MotionSample>& trajectory;
};

// サーボ側基本制御処理の1反復を実行する。
// true：処理継続、false：セッション終了。
static bool updateIntegrationServoControl(
    ReplayStateManagement& state,
    ReplayWatchdog& watchdog,
    IntegrationServoStatus& status,
    uint64_t now,
    ReplayMotionSharing* sharing = nullptr,
    const IntegrationDeviceState* device = nullptr,
    const std::vector<MotionSample>* trajectory = nullptr,
    double arrivalDistanceMm = INTEGRATION_ARRIVAL_DISTANCE_MM)
{
    // オフライン試験専用の生存監視上限。
    constexpr uint64_t MAIN_TIMEOUT_MS = 100;

    // 終了済みセッションを再開しない。
    if (status.closedSession != 0)
    {
        return false;
    }

    // サーボ側生存通知を更新する。
    watchdog.updateServoHeartbeat(now);

    // 公開済みセッション番号を取得する。
    const uint64_t session =
        state.publishedSession.load(
            std::memory_order_seq_cst);

    // 現段階ではセッション番号1のみを扱う。
    if (session != 1)
    {
        return true;
    }

    // 無効な時刻を生存監視に使用しない。
    if (now == ReplayWatchdog::UNINITIALIZED)
    {
        if (!state.hasPendingStopRequest(session))
        {
            state.tryEnterFault(
                session,
                true,
                ReplayFaultCode::SafetyViolation);
        }
    }
    // 有効な時刻でメイン側生存監視を行う。
    else if (watchdog.checkMainHeartbeat(
        now, MAIN_TIMEOUT_MS) ==
        ReplayHeartbeatStatus::TimedOut)
    {
        state.tryEnterFault(
            session,
            true,
            ReplayFaultCode::MainHeartbeatLost);
    }

    // 停止要求がない場合のみ開始要求を受理する。
    if (!state.hasPendingStopRequest(session))
    {
        if (state.tryEnterGuiding(session))
        {
            // 開始要求を受理したセッションの軌道を参照する。
            if (trajectory != nullptr)
            {
                status.trajectory = trajectory;
                status.trajectorySession = session;

                // 軌道先頭位置をGuiding時の目標位置とする。
                status.targetValid =
                    status.tryGetInitialPosition(
                        session,
                        status.targetPosition);

                // 目標位置を取得できない場合は異常停止する。
                if (!status.targetValid)
                {
                    state.tryEnterFault(
                        session,
                        true,
                        ReplayFaultCode::SafetyViolation);
                }
            }
        }
    }
    // Guiding中・Playing中のデバイス状態取得異常を通知する。
    const ReplayProgress currentProgress =
        state.progress.load(std::memory_order_seq_cst);

    if ((currentProgress == ReplayProgress::Guiding ||
        currentProgress == ReplayProgress::Playing) &&
        !state.hasPendingStopRequest(session) &&
        device != nullptr &&
        !device->readSucceeded)
    {
        state.tryEnterFault(
            session,
            true,
            ReplayFaultCode::DeviceError);
    }

    // 再生許可と最新のデバイス位置を確認する。
    if (state.progress.load(
        std::memory_order_seq_cst) ==
        ReplayProgress::Guiding &&
        !state.hasPendingStopRequest(session) &&
        !state.hasFaultNotification() &&
        state.playSession.load(
            std::memory_order_seq_cst) == session &&
        status.trajectory != nullptr &&
        device != nullptr &&
        device->readSucceeded)
    {
        double initialPosition[3] = {};

        // 軌道参照・目標位置・再生管理情報を確認する。
        if (!status.targetValid ||
            !status.tryGetInitialPosition(
                session, initialPosition) ||
            status.trajectory->size() < 2 ||
            status.trajectory->size() > MAX_RESAMPLED_SAMPLES ||
            status.playbackTimeValid ||
            status.playbackSampleValid ||
            now == ReplayWatchdog::UNINITIALIZED)
        {
            state.tryEnterFault(
                session,
                true,
                ReplayFaultCode::SafetyViolation);
        }
        else
        {
            // 開始位置までの距離の二乗を計算する。
            double distanceSquared = 0.0;

            for (int axis = 0; axis < 3; ++axis)
            {
                const double difference =
                    device->position[axis] -
                    initialPosition[axis];

                distanceSquared += difference * difference;
            }

            // 指定された到達許容距離を使用する。
            const bool arrived =
                distanceSquared <=
                arrivalDistanceMm * arrivalDistanceMm;

            // 停止要求を再確認してからPlayingへ遷移する。
            if (!state.hasPendingStopRequest(session) &&
                state.tryEnterPlaying(session, arrived, true))
            {
                // Playing遷移直後にも停止要求を確認する。
                if (!state.hasPendingStopRequest(session))
                {
                    status.playbackStartedAt = now;
                    status.playbackLastAt = now;
                    status.playbackElapsedMs = 0;
                    status.playbackTimeValid = true;

                    // 最初の補間区間を有効化する。
                    status.playbackSampleIndex = 0;
                    status.playbackSampleValid = true;
                }
            }
        }
    }

    // Playing中の再生経過時間を更新する。
    if (state.progress.load(
        std::memory_order_seq_cst) ==
        ReplayProgress::Playing &&
        !state.hasPendingStopRequest(session) &&
        !state.hasFaultNotification())
    {
        // 時刻の有効性と単調増加性を確認する。
        if (!status.playbackTimeValid ||
            now == ReplayWatchdog::UNINITIALIZED ||
            now < status.playbackLastAt ||
            now < status.playbackStartedAt)
        {
            state.tryEnterFault(
                session,
                true,
                ReplayFaultCode::SafetyViolation);
        }
        else
        {
            status.playbackElapsedMs =
                now - status.playbackStartedAt;

            status.playbackLastAt = now;
        }
    }

    // Playing中の軌道終端到達を確認する。
    if (state.progress.load(
        std::memory_order_seq_cst) ==
        ReplayProgress::Playing &&
        !state.hasPendingStopRequest(session) &&
        !state.hasFaultNotification())
    {
        // 軌道参照と再生管理情報を確認する。
        if (status.trajectory == nullptr ||
            status.trajectorySession != session ||
            status.trajectory->size() < 2 ||
            status.trajectory->size() > MAX_RESAMPLED_SAMPLES ||
            !status.playbackTimeValid ||
            !status.playbackSampleValid ||
            status.playbackSampleIndex >
            status.trajectory->size() - 2 ||
            !status.targetValid)
        {
            state.tryEnterFault(
                session,
                true,
                ReplayFaultCode::SafetyViolation);
        }
        else if (status.playbackElapsedMs >=
            status.trajectory->back().time_ms)
        {
            // 正常終了遷移の直前にも停止・異常を確認する。
            if (!state.hasPendingStopRequest(session) &&
                !state.hasFaultNotification())
            {
                state.tryEnterStoppingByCompletion(
                    session, true);
            }
        }
        else
        {
            // 区間番号と目標位置の計算結果を一時保持する。
            size_t candidateIndex = 0;
            double candidatePosition[3] = {};

            // 区間検索成功時のみ線形補間を実行する。
            if (!tryFindPlaybackSampleInterval(
                status.trajectory,
                status.playbackSampleIndex,
                status.playbackElapsedMs,
                candidateIndex) ||
                !tryInterpolatePlaybackPosition(
                    status.trajectory,
                    candidateIndex,
                    status.playbackElapsedMs,
                    candidatePosition))
            {
                // 計算失敗時は結果を採用せず異常停止する。
                if (!state.hasPendingStopRequest(session) &&
                    !state.hasFaultNotification())
                {
                    state.tryEnterFault(
                        session,
                        true,
                        ReplayFaultCode::SafetyViolation);
                }
            }
            else if (state.progress.load(
                std::memory_order_seq_cst) ==
                ReplayProgress::Playing &&
                state.publishedSession.load(
                    std::memory_order_seq_cst) == session &&
                status.trajectorySession == session &&
                !state.hasPendingStopRequest(session) &&
                !state.hasFaultNotification())
            {
                // 計算成功後、安全条件を再確認して結果を確定する。
                status.playbackSampleIndex = candidateIndex;

                for (size_t axis = 0; axis < 3; ++axis)
                {
                    status.targetPosition[axis] =
                        candidatePosition[axis];
                }
            }
        }
    }

    // 異常状態から停止処理へ移行する。
    if (state.progress.load(
        std::memory_order_seq_cst) ==
        ReplayProgress::Fault)
    {
        state.tryEnterStoppingFromFault(
            session, true);
    }

    // 停止要求を開始要求より優先する。
    if (state.hasPendingStopRequest(session))
    {
        state.tryEnterStoppingByRequest(session);
    }

    // 停止処理を完了する。
    if (state.progress.load(
        std::memory_order_seq_cst) ==
        ReplayProgress::Stopping)
    {
        // 目標位置を無効化する。
        status.targetValid = false;

        // 補間区間管理情報を無効化・初期化する。
        status.resetPlaybackSample();

        // 再生時間管理情報を無効化・初期化する。
        status.resetPlaybackTime();

        // 軌道データの参照を終了する。
        status.trajectory = nullptr;
        status.trajectorySession = 0;

        // セッションを恒久的に終了扱いとする。
        status.closedSession = session;

        // 以後の反復で再参照しない状態を確定してから
        // メイン側に参照終了を通知する。
        state.tryNotifyReleased(session, true);

        return false;
    }

    // Guiding中・Playing中の運動状態を非待機で共有する。
    const ReplayProgress sharingProgress =
        state.progress.load(std::memory_order_seq_cst);

    if ((sharingProgress == ReplayProgress::Guiding ||
        sharingProgress == ReplayProgress::Playing) &&
        !state.hasPendingStopRequest(session) &&
        sharing != nullptr &&
        device != nullptr &&
        device->readSucceeded)
    {
        ReplayMotionSnapshot motion{};

        for (int axis = 0; axis < 3; ++axis)
        {
            motion.currentPosition[axis] =
                device->position[axis];

            motion.targetPosition[axis] =
                status.targetPosition[axis];
        }

        // 目標位置の有効性も共有する。
        motion.targetValid = status.targetValid;

        // Playing中の再生経過時間と補間区間番号を共有する。
        if (sharingProgress == ReplayProgress::Playing)
        {
            motion.elapsedTimeMs = status.playbackElapsedMs;
            motion.sampleIndex = status.playbackSampleIndex;
        }

        // ロック取得失敗はデバイス異常としない。
        sharing->tryWrite(motion);
    }

    return true;
}

// 力覚無効実機接続試験専用のデバイス初期化処理。
// 成功時は初期化済みハンドルを呼び出し側へ返す。
// スケジューラの開始およびコールバック登録は行わない。
static HHD initializeReplayDeviceTest()
{
    HDErrorInfo error;

    HHD hHD = hdInitDevice(HD_DEFAULT_DEVICE);

    error = hdGetError();

    if (HD_DEVICE_ERROR(error) ||
        hHD == HD_INVALID_HANDLE)
    {
        hduPrintError(stderr, &error,
            "Failed to initialize replay test device.");

        return HD_INVALID_HANDLE;
    }

    // キャリブレーション前に力覚出力を明示的に無効化する。
    hdDisable(HD_FORCE_OUTPUT);

    error = hdGetError();

    if (HD_DEVICE_ERROR(error))
    {
        hduPrintError(stderr, &error,
            "Failed to disable force output.");

        hdDisableDevice(hHD);

        return HD_INVALID_HANDLE;
    }

    // 力覚出力が無効であることを確認する。
    const HDboolean forceEnabled =
        hdIsEnabled(HD_FORCE_OUTPUT);

    error = hdGetError();

    if (HD_DEVICE_ERROR(error) || forceEnabled)
    {
        if (HD_DEVICE_ERROR(error))
        {
            hduPrintError(stderr, &error,
                "Failed to check force output state.");
        }

        fprintf(stderr,
            "Force output could not be confirmed disabled.\n");

        hdDisableDevice(hHD);

        return HD_INVALID_HANDLE;
    }

    // 既存のキャリブレーション処理を再利用する。
    if (!initDemo())
    {
        hdDisableDevice(hHD);

        return HD_INVALID_HANDLE;
    }

    return hHD;
}

// スケジューラ開始直前に力覚無効状態を確認する。
static bool confirmReplayDeviceForceDisabled()
{
    const HDboolean forceEnabled =
        hdIsEnabled(HD_FORCE_OUTPUT);

    HDErrorInfo error = hdGetError();

    if (HD_DEVICE_ERROR(error))
    {
        hduPrintError(stderr, &error,
            "Failed to check force output before scheduler start.");

        return false;
    }

    if (forceEnabled)
    {
        fprintf(stderr,
            "Force output is enabled. Scheduler start aborted.\n");

        return false;
    }

    return true;
}

// 力覚無効実機接続試験専用のサーボコールバック。
// デバイス位置を取得し、既存のReplay制御機構へ渡す。
// 力覚の計算および出力は行わない。
static HDCallbackCode HDCALLBACK replayDeviceTestCallback(void* data)
{
    ReplayDeviceTestContext* context =
        static_cast<ReplayDeviceTestContext*>(data);

    IntegrationDeviceState device{};

    HHD hHD = hdGetCurrentDevice();

    hdBeginFrame(hHD);

    hdGetDoublev(HD_CURRENT_POSITION, device.position);

    hdEndFrame(hHD);

    // デバイス異常の処理は既存のサーボ側制御機構に委ねる。
    HDErrorInfo error = hdGetError();

    device.readSucceeded = !HD_DEVICE_ERROR(error);

    const bool continued = updateIntegrationServoControl(
        context->state,
        context->watchdog,
        context->servoStatus,
        GetTickCount64(),
        &context->sharing,
        &device,
        &context->trajectory,
        DEVICE_TEST_ARRIVAL_DISTANCE_MM);

    return continued
        ? HD_CALLBACK_CONTINUE
        : HD_CALLBACK_DONE;
}

// 力覚無効実機接続試験専用のデバイス終了処理。
// 軌道参照終了および接続用構造体の寿命は呼び出し側で管理する。
static bool releaseReplayDeviceTest(
    HHD hHD,
    HDSchedulerHandle callbackHandle,
    bool schedulerStartAttempted,
    bool callbackCompleted)
{
    bool success = true;
    HDErrorInfo error;

    // スケジューラ開始を試みた場合は停止処理を行う。
    if (schedulerStartAttempted)
    {
        hdStopScheduler();

        error = hdGetError();

        if (HD_DEVICE_ERROR(error))
        {
            hduPrintError(stderr, &error,
                "Failed to stop replay test scheduler.");

            success = false;
        }
    }

    // 終了確認済みのコールバックは登録解除不要。
    if (callbackHandle != HD_INVALID_HANDLE &&
        !callbackCompleted)
    {
        hdUnschedule(callbackHandle);

        error = hdGetError();

        if (HD_DEVICE_ERROR(error))
        {
            hduPrintError(stderr, &error,
                "Failed to unschedule replay test callback.");

            success = false;
        }
    }

    // 途中で異常が発生してもデバイス解放を試みる。
    hdDisableDevice(hHD);

    error = hdGetError();

    if (HD_DEVICE_ERROR(error))
    {
        hduPrintError(stderr, &error,
            "Failed to disable replay test device.");

        success = false;
    }

    return success;
}

// 力覚無効実機接続試験専用のメイン側処理。
static int runReplayDeviceTest()
{
    // メイン側・サーボ側の共有管理情報を準備する。
    ReplayStateManagement state;
    ReplayWatchdog watchdog;
    ReplayMotionSharing sharing;
    IntegrationMainStatus mainStatus{};
    IntegrationServoStatus servoStatus{};
    std::vector<MotionSample> trajectory;

    // コールバックに渡す接続用構造体を準備する。
    ReplayDeviceTestContext context{
        state,
        watchdog,
        sharing,
        servoStatus,
        trajectory
    };

    // 力覚無効状態でデバイスを初期化する。
    HHD hHD = initializeReplayDeviceTest();

    if (hHD == HD_INVALID_HANDLE)
    {
        return EXIT_FAILURE;
    }

    // I605：初期化・力覚無効化の単独試験。
    constexpr bool INITIALIZATION_TEST_ONLY = false;

    if (INITIALIZATION_TEST_ONLY)
    {
        printf("I605: Device initialization succeeded.\n");
        printf("I605: Force output was confirmed disabled before calibration.\n");

        const bool forceDisabled =
            confirmReplayDeviceForceDisabled();

        if (forceDisabled)
        {
            printf("I605: Force output remains disabled after calibration.\n");
        }

        const bool cleanupSucceeded =
            releaseReplayDeviceTest(
                hHD,
                HD_INVALID_HANDLE,
                false,
                false);

        if (!forceDisabled || !cleanupSucceeded)
        {
            fprintf(stderr, "I605: FAIL\n");

            return EXIT_FAILURE;
        }

        printf("I605: Device released successfully.\n");
        printf("I605: PASS\n");

        return EXIT_SUCCESS;
    }

    // 力覚出力を行わない専用コールバックを登録する。
    HDSchedulerHandle callbackHandle = hdScheduleAsynchronous(
        replayDeviceTestCallback,
        &context,
        HD_MAX_SCHEDULER_PRIORITY);

    HDErrorInfo error = hdGetError();

    // 登録失敗時はスケジューラを開始せず終了する。
    if (callbackHandle == HD_INVALID_HANDLE ||
        HD_DEVICE_ERROR(error))
    {
        hduPrintError(stderr, &error,
            "Failed to register replay test callback.");

        releaseReplayDeviceTest(
            hHD,
            callbackHandle,
            false,
            false);

        return EXIT_FAILURE;
    }

    // スケジューラ開始前に力覚無効状態を再確認する。
    if (!confirmReplayDeviceForceDisabled())
    {
        releaseReplayDeviceTest(
            hHD,
            callbackHandle,
            false,
            false);

        return EXIT_FAILURE;
    }

    // 固定試験軌道1000点を準備・検証・公開し、
    // 生存監視を開始して開始要求を発行する。
    if (!startIntegrationMainControl(
        state,
        watchdog,
        trajectory,
        GetTickCount64(),
        1000))
    {
        watchdog.stopMonitoring();

        releaseReplayDeviceTest(
            hHD,
            callbackHandle,
            false,
            false);

        return EXIT_FAILURE;
    }

    // スケジューラを開始する。
    hdStartScheduler();

    error = hdGetError();

    if (HD_DEVICE_ERROR(error))
    {
        hduPrintError(stderr, &error,
            "Failed to start replay test scheduler.");

        state.tryRequestStop(1);
        state.tryQuarantineData();

        releaseReplayDeviceTest(
            hHD,
            callbackHandle,
            true,
            false);

        // 開始失敗時はコールバックの参照終了を保証できない。
        std::_Exit(EXIT_FAILURE);
    }

    bool callbackCompleted = false;
    bool userPermitted = false;
    bool userRequestedStop = false;

    // 詳細表示の固定行が表示されているかを保持する。
    bool displayLineActive = false;

    ReplayProgress previousProgress = ReplayProgress::Idle;

    // 詳細表示の更新間隔を200msとする。
    constexpr uint64_t DISPLAY_INTERVAL_MS = 200;
    uint64_t lastDisplayAt = GetTickCount64();

    printf("G: Permit playback. Q: Stop.\n");
    printf("Move the stylus to the starting position.\n");

    // 通常監視ループ。
    while (true)
    {
        // 状態遷移時のみ状態名を表示する。
        const ReplayProgress currentProgress =
            state.progress.load(std::memory_order_seq_cst);

        if (currentProgress != previousProgress)
        {
            // 固定行の表示を終了してから状態名を表示する。
            if (displayLineActive)
            {
                printf("\n");
                displayLineActive = false;
            }

            switch (currentProgress)
            {
            case ReplayProgress::Idle:
                printf("Replay state: Idle\n");
                break;

            case ReplayProgress::Guiding:
                printf("Replay state: Guiding\n");
                break;

            case ReplayProgress::Playing:
                printf("Replay state: Playing\n");
                break;

            case ReplayProgress::Stopping:
                printf("Replay state: Stopping\n");
                break;

            case ReplayProgress::Stopped:
                printf("Replay state: Stopped\n");
                break;

            case ReplayProgress::Fault:
                printf("Replay state: Fault\n");
                break;
            }

            previousProgress = currentProgress;
        }
        // キー入力を非待機で取得する。
        if (_kbhit())
        {
            const int key = _getch();

            if (key == 'g' || key == 'G')
            {
                userPermitted = true;
            }
            else if (key == 'q' || key == 'Q')
            {
                userRequestedStop = true;
            }
        }

        const uint64_t now = GetTickCount64();

        updateIntegrationMainControl(
            state,
            watchdog,
            sharing,
            mainStatus,
            trajectory,
            now,
            userPermitted,
            userRequestedStop,
            DEVICE_TEST_ARRIVAL_DISTANCE_MM);

        // 詳細表示は最大5Hzとする。
        if (VerboseMode &&
            now - lastDisplayAt >= DISPLAY_INTERVAL_MS)
        {
            lastDisplayAt = now;

            const ReplayMotionSnapshot& motion =
                mainStatus.motion;

            // 有効かつ新鮮な共有情報のみ表示する。
            if (motion.valid &&
                motion.updateSequence != 0 &&
                now >= motion.updatedAt &&
                now - motion.updatedAt <= 50 &&
                !mainStatus.stopRequested &&
                !state.canModifyData())
            {
                // 復帰文字で同じ行の先頭から表示を更新する。
                printf(
                    "\rC:(%6.1f,%6.1f,%6.1f)",
                    motion.currentPosition[0],
                    motion.currentPosition[1],
                    motion.currentPosition[2]);

                if (motion.targetValid)
                {
                    printf(
                        " T:(%6.1f,%6.1f,%6.1f)",
                        motion.targetPosition[0],
                        motion.targetPosition[1],
                        motion.targetPosition[2]);
                }
                else
                {
                    printf(
                        " T:(   N/A,   N/A,   N/A)");
                }

                printf(
                    " E:%6llu ms",
                    static_cast<unsigned long long>(
                        motion.elapsedTimeMs));

                fflush(stdout);
                displayLineActive = true;
            }
        }

        callbackCompleted =
            !hdWaitForCompletion(
                callbackHandle,
                HD_WAIT_CHECK_STATUS);

        // 軌道参照終了とコールバック終了の両方を確認する。
        if (state.canModifyData() && callbackCompleted)
        {
            break;
        }

        // コールバックが終了しても参照終了が未確認なら、
        // 既存の隔離・異常終了処理へ進む。
        if (callbackCompleted)
        {
            state.tryReleaseData();

            if (!state.canModifyData())
            {
                state.tryQuarantineData();
            }

            break;
        }

        // 既存I3の停止要求時刻を使用する。
        if (mainStatus.stopRequested &&
            now >= mainStatus.stopRequestedAt &&
            now - mainStatus.stopRequestedAt >= 200)
        {
            state.tryQuarantineData();
            break;
        }

        Sleep(1);
    }

    // 固定行の表示を終了する。
    if (displayLineActive)
    {
        printf("\n");
        fflush(stdout);
    }

    // SDK終了処理の前に参照終了を再確認する。
    state.tryReleaseData();

    if (!callbackCompleted)
    {
        callbackCompleted =
            !hdWaitForCompletion(
                callbackHandle,
                HD_WAIT_CHECK_STATUS);
    }

    // SDK終了処理を実行し、成否を保持する。
    const bool cleanupSucceeded =
        releaseReplayDeviceTest(
            hHD,
            callbackHandle,
            true,
            callbackCompleted);

    // 終了処理中に届いた軌道参照終了通知も確認する。
    state.tryReleaseData();

    // 保持された異常通知を最終確認する。
    const bool faultDetected =
        state.getFaultNotification(
            mainStatus.faultSession,
            mainStatus.faultCode);

    watchdog.stopMonitoring();

    // 参照終了を確認できない場合は通常の破棄を行わない。
    if (!state.canModifyData() || !callbackCompleted)
    {
        fprintf(stderr,
            "Replay test reference release could not be confirmed.\n");

        fflush(stderr);
        std::_Exit(EXIT_FAILURE);
    }

    // 異常通知・生存監視・SDK終了処理の結果を確認する。
    if (faultDetected ||
        mainStatus.servoTimedOut ||
        !cleanupSucceeded)
    {
        // 異常終了の原因を個別に表示する。
        if (faultDetected)
        {
            fprintf(stderr,
                "Replay fault code: %u\n",
                static_cast<unsigned int>(mainStatus.faultCode));
        }

        if (mainStatus.servoTimedOut)
        {
            fprintf(stderr,
                "Replay servo heartbeat timed out.\n");
        }

        if (!cleanupSucceeded)
        {
            fprintf(stderr,
                "Replay device cleanup failed.\n");
        }

        fprintf(stderr,
            "Replay device test failed.\n");

        return EXIT_FAILURE;
    }

    printf("Replay device test completed.\n");

    return EXIT_SUCCESS;
}

/*******************************************************************************
 Main function.
 Initializes the device, starts the schedule, creates a schedule callback
 to handle gravity well forces, waits for the user to press a button, exits
 the application.
*******************************************************************************/
int main(int argc, char* argv[])
{
    const char* replayFilename = NULL;
    bool autoPlay = false;

    // リサンプリング・保存モード
    bool resampleMode = false;

    // Record専用モード
    bool recordMode = false;

    // 出力CSVファイル名
    const char* outputFilename = nullptr;

    // 既存出力ファイルへの上書き許可
    bool overwrite = false;

    // 不正なコマンドライン引数の検出
    bool invalidArguments = false;


    // CSV読み込み単体試験モード
    bool testCSV = false;

    // Touchを使用しないリサンプリング検証モード。
    bool testResample = false;

    // Touchを使用しないReplay準備処理の単体試験モード。
    bool testPrepareReplay = false;

    // Touchを使用しないReplay制御経路の統合試験モード。
    bool testReplayIntegration = false;

    // 力覚出力を無効にしたReplay実機接続試験モード。
    bool testReplayDevice = false;

    // Touchを使用しない安全制限値の単体試験モード。
    bool testSafetyLimits = false;

    // Touchを使用しないRAW時刻・点数検査の単体試験。
    bool testRawTiming = false;

    // Touchを使用しないリサンプリング後の
    // 時刻・点数検査の単体試験。
    bool testResampledTiming = false;

    // Touchを使用しないReplay音声適合性の単体試験。
    bool testAudio = false;

    // 座標・隣接サンプル間距離のオフライン単体試験モード。
    bool testGeometry = false;

    // Replay速度検査のオフライン単体試験を実行する。
    bool testSpeed = false;

    // Replay加速度検査のオフライン単体試験を実行する。
    bool testAcceleration = false;

    // Replay安全可動範囲検査のオフライン単体試験を実行する。
    bool testWorkspace = false;

    // Touchを使用しないCSV書き出し試験モード。
    bool testWriteCSV = false;

    // CSV書き出し関数の単体試験モード
    bool testWriteCSVUnit = false;

    // リサンプリング済みCSVの保存試験を実行する。
    bool testSaveResampledCSV = false;

    // 入力ファイル保護クラスの単体試験モード
    bool testInputGuard = false;

    // Record保存処理の単体試験モード
    bool testSaveRecordedCSV = false;


for (int i = 1; i < argc; ++i) {
    // 入力CSVファイル名を取得する。
    if (strcmp(argv[i], "--file") == 0)
    {
        if (i + 1 < argc &&
            strncmp(argv[i + 1], "--", 2) != 0 &&
            replayFilename == nullptr)
        {
            replayFilename = argv[++i];
        }
        else
        {
            invalidArguments = true;
        }
    }

    // リサンプリング・保存モードを指定する。
    else if (strcmp(argv[i], "--resample") == 0)
    {
        resampleMode = true;
    }

    // Record専用モードを指定する。
    else if (strcmp(argv[i], "--record") == 0)
    {
        recordMode = true;
    }


    // 出力CSVファイル名を取得する。
    else if (strcmp(argv[i], "--output") == 0)
    {
        if (i + 1 < argc &&
            strncmp(argv[i + 1], "--", 2) != 0 &&
            outputFilename == nullptr)
        {
            outputFilename = argv[++i];
        }
        else
        {
            invalidArguments = true;
        }
    }

    // 既存出力ファイルへの上書きを許可する。
    else if (strcmp(argv[i], "--overwrite") == 0)
    {
        overwrite = true;
    }

    else if (strcmp(argv[i], "--play") == 0) {
        autoPlay = true;
    }
    // 表示言語を取得する。
    else if (strcmp(argv[i], "--lang") == 0)
    {
        if (i + 1 < argc &&
            strncmp(argv[i + 1], "--", 2) != 0)
        {
            Language = argv[++i];
        }
        else
        {
            invalidArguments = true;
        }
    }

 // --verbose が指定された場合、詳細表示モードを有効にする。
// VerboseModeは初期値falseなので、指定がなければ通常モードになる。
    else if (strcmp(argv[i], "--verbose") == 0) {
        VerboseMode = true;
    }

    // CSV読み込み単体試験モードを有効にする。
    else if (strcmp(argv[i], "--test-csv") == 0) {
        testCSV = true;
    }

    else if (strcmp(argv[i], "--test-resample") == 0)
    {
        testResample = true;
    }

    // Replay準備処理の単体試験を指定する。
    else if (strcmp(argv[i], "--test-prepare-replay") == 0)
    {
        testPrepareReplay = true;
    }

    // Replay制御経路の統合試験モードを指定する。
    else if (strcmp(argv[i], "--test-replay-integration") == 0)
    {
        testReplayIntegration = true;
    }

    // 力覚無効状態でのReplay実機接続試験を指定する。
    else if (strcmp(argv[i], "--test-replay-device") == 0)
    {
        testReplayDevice = true;
    }

    // 安全制限値の単体試験を指定する。
    else if (strcmp(argv[i], "--test-replay-safety-limits") == 0)
    {
        testSafetyLimits = true;
    }

    // RAW時刻・点数検査の単体試験を指定する。
    else if (strcmp(argv[i], "--test-raw-replay-timing") == 0)
    {
        testRawTiming = true;
    }

    // リサンプリング後の時刻・点数検査を指定する。
    else if (strcmp(argv[i], "--test-resampled-replay-timing") == 0)
    {
        testResampledTiming = true;
    }

    // Replay音声適合性の単体試験を指定する。
    else if (strcmp(argv[i], "--test-replay-audio") == 0)
    {
        testAudio = true;
    }

    // 座標・距離検査のオフライン単体試験を指定する。
    else if (strcmp(argv[i], "--test-replay-geometry") == 0)
    {
        testGeometry = true;
        }

     // Replay速度検査のオフライン単体試験を指定する。
    else if (strcmp(argv[i], "--test-replay-speed") == 0)
    {
        testSpeed = true;
        }

     // Replay加速度検査のオフライン単体試験を指定する。
    else if (strcmp(argv[i], "--test-replay-acceleration") == 0)
    {
        testAcceleration = true;
        }

     // Replay安全可動範囲検査の単体試験を指定する。
    else if (strcmp(argv[i], "--test-replay-workspace") == 0)
    {
        testWorkspace = true;
        }

    else if (strcmp(argv[i], "--test-write-csv") == 0)
    {
        testWriteCSV = true;
    }
    else if (strcmp(argv[i], "--test-write-csv-unit") == 0)
    {
        testWriteCSVUnit = true;
    }

    // リサンプリング済みCSVの保存試験を指定する。
    else if (strcmp(argv[i], "--test-save-resampled-csv") == 0)
    {
        testSaveResampledCSV = true;
    }

    // 入力ファイル保護クラスの単体試験を指定する。
    else if (strcmp(argv[i], "--test-csv-input-guard") == 0)
    {
        testInputGuard = true;
    }

    // Record保存処理の単体試験を指定する。
    else if (strcmp(argv[i], "--test-save-recorded-csv") == 0)
    {
        testSaveRecordedCSV = true;
    }


    // 未知のコマンドライン引数を検出する。
    else
    {
        fprintf(stderr,
            "Unknown argument: %s\n", argv[i]);

        invalidArguments = true;
    }

}

// 不正な引数が指定された場合は処理を開始しない。
if (invalidArguments)
{
    fprintf(stderr, "Invalid command line arguments.\n");

    return 1;
}

// Replay実機接続試験は独立した試験モードとする。
// 他の動作モードやファイル指定との併用を禁止する。
// 言語指定・Verbose指定は許可する。
if (testReplayDevice)
{
    // 対応していない言語指定を拒否する。
    if (strcmp(Language, "ja") != 0 &&
        strcmp(Language, "en") != 0)
    {
        fprintf(stderr, "Invalid command line arguments.\n");

        return 1;
    }

    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testReplayIntegration ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testResampledTiming ||
        testAudio ||
        testGeometry ||
        testSpeed ||
        testAcceleration ||
        testWorkspace ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-device cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// Replay統合試験は独立したオフライン試験モードとする。
// 他の動作モードやファイル指定との併用を禁止する。
// 言語指定・Verbose指定は許可する。
if (testReplayIntegration)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testResampledTiming ||
        testAudio ||
        testGeometry ||
        testSpeed ||
        testAcceleration ||
        testWorkspace ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-integration cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// Replay安全可動範囲検査は他の動作モードやファイル指定と
// 併用できない。言語指定・Verbose指定は許可する。
if (testWorkspace)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testResampledTiming ||
        testAudio ||
        testGeometry ||
        testSpeed ||
        testAcceleration ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-workspace cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// Replay加速度検査は他の動作モードやファイル指定と
// 併用できない。言語指定・Verbose指定は許可する。
if (testAcceleration)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testResampledTiming ||
        testAudio ||
        testGeometry ||
        testSpeed ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-acceleration cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// Replay速度検査は他の動作モードやファイル指定と
// 併用できない。言語指定・Verbose指定は許可する。
if (testSpeed)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testResampledTiming ||
        testAudio ||
        testGeometry ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-speed cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// 座標・距離検査は他の動作モードやファイル指定と
// 併用させない。実機操作への移行を防止する。
if (testGeometry)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testResampledTiming ||
        testAudio ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-geometry cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// Replay音声適合性検査は独立したオフライン試験とする。
// 実機操作、保存処理、他の試験との併用を禁止する。
if (testAudio)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testResampledTiming ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-audio cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// リサンプリング後の時刻・点数検査は
// 独立したオフライン試験とする。
// 実機操作、保存処理、他の試験との併用を禁止する。
if (testResampledTiming)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testRawTiming ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-resampled-replay-timing cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// RAW時刻・点数検査は独立したオフライン試験とする。
// 実機操作、保存処理、他の試験との併用を禁止する。
if (testRawTiming)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testSafetyLimits ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-raw-replay-timing cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// 安全制限値の単体試験は独立したオフライン試験とする。
// 実機操作、保存処理、他の試験との併用を禁止する。
if (testSafetyLimits)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testPrepareReplay ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-replay-safety-limits cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// Replay準備試験は独立したオフライン試験とする。
// 実機操作、保存処理、他の試験との併用を禁止する。
if (testPrepareReplay)
{
    if (recordMode ||
        resampleMode ||
        autoPlay ||
        replayFilename != nullptr ||
        outputFilename != nullptr ||
        overwrite ||
        testCSV ||
        testResample ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--test-prepare-replay cannot be combined "
            "with other modes or file options.\n");

        return 1;
    }
}

// Record専用モードの引数を検査する。
if (recordMode)
{
    // 出力ファイル名は必須とする。
    if (outputFilename == nullptr ||
        outputFilename[0] == '\0')
    {
        fprintf(stderr,
            "--record requires --output.\n");

        return 1;
    }

    // 他の処理モードとの併用を禁止する。
    if (replayFilename != nullptr ||
        autoPlay ||
        resampleMode ||
        testCSV ||
        testResample ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--record cannot be combined with "
            "file, play, resample or test modes.\n");

        return 1;
    }

    // 記録開始前に出力先の妥当性を確認する。
    if (!checkRecordOutputPath(outputFilename, overwrite))
        return 1;

}
// リサンプリング・保存モードの引数を検査する。
else if (resampleMode)
{
    // 入力・出力ファイル名は必須とする。
    if (replayFilename == nullptr ||
        outputFilename == nullptr ||
        replayFilename[0] == '\0' ||
        outputFilename[0] == '\0')
    {
        fprintf(stderr,
            "--resample requires --file and --output.\n");

        return 1;
    }

    // 実機操作および試験モードとの併用を禁止する。
    if (autoPlay ||
        testCSV ||
        testResample ||
        testWriteCSV ||
        testWriteCSVUnit ||
        testSaveResampledCSV ||
        testInputGuard ||
        testSaveRecordedCSV)
    {
        fprintf(stderr,
            "--resample cannot be combined with play or test modes.\n");

        return 1;
    }
}
else
{
    // 保存専用オプションの誤使用を防止する。
    if (outputFilename != nullptr || overwrite)
    {
        fprintf(stderr,
            "--output and --overwrite require --record or --resample.\n");

        return 1;
    }
}

// 言語設定は開発時の確認情報なので、Verboseモードでのみ表示する。
// 通常モードではNVDAによる不要な読み上げを抑える。
if (VerboseMode) {
    printf("Language: %s\n", Language);
}

// Replay実機接続試験専用処理。
// 通常Replayとは独立した力覚無効接続試験を実行する。
if (testReplayDevice)
{
    return runReplayDeviceTest();
}

// Replay統合試験専用処理をTouch初期化前に実行する。
// 現段階では起動経路のみを実装する。
if (testReplayIntegration)
{
    // 通常Replayとは独立した試験用データと状態管理。
    ReplayStateManagement testState;
    std::vector<MotionSample> testData;

    // 固定試験データを生成し、安全性検査を行う。
    const bool prepared =
        prepareIntegrationTestData(testState, testData);

    fprintf(stderr,
        "I201 Fixed test data preparation: %s\n",
        prepared ? "PASS" : "FAIL");

    if (!prepared)
    {
        return 1;
    }

    // 生成された軌道を確認する。
    for (const MotionSample& sample : testData)
    {
        printf("t=%llu ms, position=(%.3f, %.3f, %.3f)\n",
            static_cast<unsigned long long>(sample.time_ms),
            sample.position[0],
            sample.position[1],
            sample.position[2]);
    }

    // 変更拒否時の比較に使用する元データを保存する。
    const std::vector<MotionSample> originalData = testData;
    const MotionSample* originalAddress = testData.data();

    // 試験結果を表示する。
    auto check = [](const char* name, bool result)
        {
            fprintf(stderr, "%s: %s\n",
                name, result ? "PASS" : "FAIL");

            return result;
        };

    // 検査済みデータを公開して凍結する。
    if (!check("I202 Data publication",
        testState.tryPublishData(prepared) &&
        !testState.canModifyData()))
    {
        return 1;
    }

    // 公開中の実際のデータ更新を拒否する。
    if (!check("I203 Published data modification rejection",
        !prepareIntegrationTestData(testState, testData) &&
        testData.data() == originalAddress &&
        equalMotionData(testData, originalData)))
    {
        return 1;
    }

    // 参照終了通知がない状態での凍結解除を拒否する。
    if (!check("I204 Premature release rejection",
        !testState.tryReleaseData() &&
        !testState.canModifyData()))
    {
        return 1;
    }

    // 停止要求を発行してからデータを隔離する。
    if (!check("I205 Data quarantine",
        testState.tryRequestStop(1) &&
        testState.tryQuarantineData() &&
        !testState.canModifyData()))
    {
        return 1;
    }

    // 隔離中の実際のデータ更新を拒否する。
    if (!check("I206 Quarantined data modification rejection",
        !prepareIntegrationTestData(testState, testData) &&
        testData.data() == originalAddress &&
        equalMotionData(testData, originalData)))
    {
        return 1;
    }

    // サーボ側の停止処理をオフラインで模擬する。
    // 参照終了が未確認の場合は通知・凍結解除を拒否する。
    if (!check("I207 Unconfirmed reference release rejection",
        testState.tryEnterStoppingByRequest(1) &&
        !testState.tryNotifyReleased(1, false) &&
        !testState.tryReleaseData() &&
        !testState.canModifyData()))
    {
        return 1;
    }

    // サーボ側の正当な参照終了通知を模擬する。
    if (!check("I208 Confirmed reference release",
        testState.tryNotifyReleased(1, true) &&
        !testState.canModifyData() &&
        testState.tryReleaseData() &&
        testState.canModifyData()))
    {
        return 1;
    }

    // 凍結解除後にデータ更新が可能になることを確認する。
    if (!check("I209 Data modification after release",
        prepareIntegrationTestData(testState, testData) &&
        equalMotionData(testData, originalData)))
    {
        return 1;
    }

    fprintf(stderr,
        "I2 integration data tests: 9 passed, 0 failed\n");

    // I3：メイン側正常制御経路の試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus status;
        std::vector<MotionSample> data;

        const uint64_t now = GetTickCount64();

        // メイン側初期化と開始要求を確認する。
        if (!check("I301 Main control startup",
            startIntegrationMainControl(
                state, watchdog, data, now) &&
            !state.canModifyData() &&
            state.hasPendingStartRequest(1) &&
            watchdog.checkMainHeartbeat(now, 100) ==
            ReplayHeartbeatStatus::Alive))
        {
            return 1;
        }

        // サーボ側の開始要求受理を模擬する。
        if (!state.tryEnterGuiding(1) ||
            !watchdog.updateServoHeartbeat(now))
        {
            return 1;
        }

        // 開始位置から離れた状態を模擬する。
        ReplayMotionSnapshot motion{};
        motion.currentPosition[0] = 1.0;

        if (!sharing.tryWrite(motion))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, GetTickCount64(), true, false);

        if (!check("I302 Arrival required",
            state.playSession.load() == 0))
        {
            return 1;
        }

        // 開始位置への到達を模擬する。
        motion.currentPosition[0] = 0.0;

        if (!sharing.tryWrite(motion))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, GetTickCount64(), false, false);

        if (!check("I303 User permission required",
            state.playSession.load() == 0 &&
            status.motion.valid))
        {
            return 1;
        }

        // 利用者による明示的な再生許可を模擬する。
        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, GetTickCount64(), true, false);

        if (!check("I304 Playback permission",
            state.playSession.load() == 1 &&
            state.tryEnterPlaying(1, true, true)))
        {
            return 1;
        }

        // 利用者による停止操作を模擬する。
        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, GetTickCount64(), true, true);

        if (!check("I305 Main stop request",
            status.stopRequested &&
            state.hasPendingStopRequest(1) &&
            !state.canModifyData()))
        {
            return 1;
        }

        // サーボ側の停止・参照終了を模擬する。
        if (!state.tryEnterStoppingByRequest(1) ||
            !state.tryNotifyReleased(1, true))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, GetTickCount64(), false, false);

        if (!check("I306 Main control release",
            state.canModifyData() &&
            watchdog.checkServoHeartbeat(
                GetTickCount64(), 100) ==
            ReplayHeartbeatStatus::Inactive))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I3 normal control tests: 6 passed, 0 failed\n");

    // I6：実機接続試験用の到達許容距離を検証する。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus status;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, GetTickCount64()))
        {
            return 1;
        }

        // 開始位置から10.1mm離れた位置を模擬する。
        device.position[0] = 10.1;

        if (!updateIntegrationServoControl(
            state, watchdog, servo, GetTickCount64(),
            &sharing, &device, &data,
            DEVICE_TEST_ARRIVAL_DISTANCE_MM))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, GetTickCount64(), true, false,
            DEVICE_TEST_ARRIVAL_DISTANCE_MM);

        if (!check("I6-ARR-A Main rejects outside threshold",
            state.progress.load() == ReplayProgress::Guiding &&
            state.playSession.load() == 0))
        {
            return 1;
        }

        // 到達許容距離の境界である10mmへ移動する。
        device.position[0] = 10.0;

        if (!updateIntegrationServoControl(
            state, watchdog, servo, GetTickCount64(),
            &sharing, &device, &data,
            DEVICE_TEST_ARRIVAL_DISTANCE_MM))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, GetTickCount64(), true, false,
            DEVICE_TEST_ARRIVAL_DISTANCE_MM);

        if (!check("I6-ARR-B Main accepts threshold boundary",
            state.playSession.load() == 1))
        {
            return 1;
        }

        // 再生許可後に許容距離の外へ移動する。
        device.position[0] = 10.1;

        if (!check("I6-ARR-C Servo rejects outside threshold",
            updateIntegrationServoControl(
                state, watchdog, servo, GetTickCount64(),
                &sharing, &device, &data,
                DEVICE_TEST_ARRIVAL_DISTANCE_MM) &&
            state.progress.load() == ReplayProgress::Guiding))
        {
            return 1;
        }

        // 再び境界へ到達する。
        device.position[0] = 10.0;

        if (!check("I6-ARR-D Servo accepts threshold boundary",
            updateIntegrationServoControl(
                state, watchdog, servo, GetTickCount64(),
                &sharing, &device, &data,
                DEVICE_TEST_ARRIVAL_DISTANCE_MM) &&
            state.progress.load() == ReplayProgress::Playing))
        {
            return 1;
        }

        // 停止要求を発行し、軌道参照を終了する。
        if (!state.tryRequestStop(1) ||
            updateIntegrationServoControl(
                state, watchdog, servo, GetTickCount64(),
                &sharing, &device, &data,
                DEVICE_TEST_ARRIVAL_DISTANCE_MM) ||
            !state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I6 Arrival threshold tests: 4 passed, 0 failed\n");

    // I3：異常通知による停止処理の試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus status;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 1000) ||
            !state.tryEnterGuiding(1) ||
            !watchdog.updateServoHeartbeat(1000) ||
            !state.tryEnterFault(
                1, true, ReplayFaultCode::DeviceError))
        {
            return 1;
        }

        // 異常通知と再生許可が同時に存在する状況を模擬する。
        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, 1010, true, false);

        if (!check("I307 Fault notification and stop",
            status.faultSession == 1 &&
            status.faultCode == ReplayFaultCode::DeviceError &&
            status.stopRequested &&
            state.hasPendingStopRequest(1) &&
            state.playSession.load() == 0 &&
            !state.canModifyData()))
        {
            return 1;
        }

        // 異常停止後の参照終了を模擬する。
        if (!state.tryEnterStoppingFromFault(1, true) ||
            !state.tryNotifyReleased(1, true))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, 1020, false, false);

        if (!check("I308 Fault stop release",
            state.canModifyData() &&
            watchdog.checkServoHeartbeat(1020, 100) ==
            ReplayHeartbeatStatus::Inactive))
        {
            return 1;
        }
    }

    // I3：サーボ側生存通知停止・隔離処理の試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus status;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 2000) ||
            !state.tryEnterGuiding(1) ||
            !watchdog.updateServoHeartbeat(2000))
        {
            return 1;
        }

        const std::vector<MotionSample> originalData = data;
        const MotionSample* originalAddress = data.data();

        // サーボ側の生存通知停止を模擬する。
        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, 2100, true, false);

        if (!check("I309 Servo timeout and stop",
            status.servoTimedOut &&
            status.stopRequested &&
            status.stopRequestedAt == 2100 &&
            state.hasPendingStopRequest(1) &&
            state.playSession.load() == 0 &&
            state.dataLifetime ==
            ReplayDataLifetime::Published))
        {
            return 1;
        }

        // 停止応答待ち上限の直前では隔離しない。
        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, 2299, false, false);

        if (!check("I310 Stop response waiting",
            state.dataLifetime ==
            ReplayDataLifetime::Published &&
            !state.canModifyData()))
        {
            return 1;
        }

        // 停止応答待ち上限に達した場合は隔離する。
        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, 2300, false, false);

        if (!check("I311 Stop timeout quarantine",
            state.hasPendingStopRequest(1) &&
            state.dataLifetime ==
            ReplayDataLifetime::Quarantined &&
            !prepareIntegrationTestData(state, data) &&
            data.data() == originalAddress &&
            equalMotionData(data, originalData)))
        {
            return 1;
        }

        // 生存通知の回復を模擬する。
        if (!watchdog.updateServoHeartbeat(2310))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, 2310, true, false);

        if (!check("I312 No restart after heartbeat recovery",
            watchdog.checkServoHeartbeat(2310, 100) ==
            ReplayHeartbeatStatus::Alive &&
            status.servoTimedOut &&
            status.stopRequested &&
            state.hasPendingStopRequest(1) &&
            state.playSession.load() == 0 &&
            !state.canModifyData()))
        {
            return 1;
        }

        // 遅れて停止応答が得られた場合を模擬する。
        if (!state.tryEnterStoppingByRequest(1) ||
            !state.tryNotifyReleased(1, true))
        {
            return 1;
        }

        updateIntegrationMainControl(
            state, watchdog, sharing, status,
            data, 2320, false, false);

        if (!check("I313 Delayed release confirmation",
            state.canModifyData() &&
            watchdog.checkServoHeartbeat(2320, 100) ==
            ReplayHeartbeatStatus::Inactive))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I3 abnormal control tests: 7 passed, 0 failed\n");

    // I4：サーボ側の開始・正常停止試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        std::vector<MotionSample> data;

        // 未公開状態では開始しない。
        if (!check("I401 No start before publication",
            updateIntegrationServoControl(
                state, watchdog, servo, 1000) &&
            state.progress.load() == ReplayProgress::Idle &&
            servo.closedSession == 0 &&
            state.releasedSession.load() == 0))
        {
            return 1;
        }

        if (!prepareIntegrationTestData(state, data) ||
            !state.tryPublishData(true) ||
            !watchdog.tryStartMonitoring(1000) ||
            !watchdog.updateMainHeartbeat(1000))
        {
            return 1;
        }

        // 不一致の開始要求を模擬する。
        state.startSession.store(2);

        if (!check("I402 Mismatched start request rejected",
            updateIntegrationServoControl(
                state, watchdog, servo, 1010) &&
            state.progress.load() == ReplayProgress::Idle &&
            servo.closedSession == 0 &&
            state.releasedSession.load() == 0))
        {
            return 1;
        }

        // 模擬要求を解除し、正規の開始要求を発行する。
        state.startSession.store(0);

        if (!state.tryRequestStart(1, true))
        {
            return 1;
        }

        if (!check("I403 Valid start request accepted",
            updateIntegrationServoControl(
                state, watchdog, servo, 1020) &&
            state.progress.load() == ReplayProgress::Guiding &&
            watchdog.checkServoHeartbeat(1020, 100) ==
            ReplayHeartbeatStatus::Alive &&
            !state.canModifyData()))
        {
            return 1;
        }

        // Guiding中の停止要求を発行する。
        if (!state.tryRequestStop(1))
        {
            return 1;
        }

        if (!check("I405 Stop and release during guiding",
            !updateIntegrationServoControl(
                state, watchdog, servo, 1030) &&
            state.progress.load() == ReplayProgress::Stopped &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            !state.canModifyData() &&
            state.tryReleaseData()))
        {
            return 1;
        }
    }

    // I4：開始要求と停止要求が共存する場合の試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 2000) ||
            !state.tryRequestStop(1))
        {
            return 1;
        }

        if (!check("I404 Stop takes priority over start",
            !updateIntegrationServoControl(
                state, watchdog, servo, 2010) &&
            state.progress.load() == ReplayProgress::Stopped &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            !state.hasPendingStartRequest(1) &&
            !state.canModifyData()))
        {
            return 1;
        }
    }

    // I4：メイン側生存監視異常と再開禁止の試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 3000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 3010))
        {
            return 1;
        }

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        // メイン側生存通知を更新せずに上限時刻へ進める。
        if (!check("I406 Main heartbeat timeout and release",
            !updateIntegrationServoControl(
                state, watchdog, servo, 3100) &&
            state.getFaultNotification(
                faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::MainHeartbeatLost &&
            state.progress.load() == ReplayProgress::Stopped &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            !state.canModifyData()))
        {
            return 1;
        }

        // 生存通知回復後も終了済みセッションを再開しない。
        if (!watchdog.updateMainHeartbeat(3110) ||
            !state.tryReleaseData())
        {
            return 1;
        }

        const uint64_t lastServoHeartbeat =
            watchdog.servoHeartbeat.load();

        if (!check("I407 Closed session cannot restart",
            !updateIntegrationServoControl(
                state, watchdog, servo, 3110) &&
            state.progress.load() == ReplayProgress::Stopped &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            watchdog.servoHeartbeat.load() ==
            lastServoHeartbeat &&
            state.canModifyData() &&
            !state.tryRequestStart(1, true)))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 basic servo control tests: 7 passed, 0 failed\n");

    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        ReplayMotionSnapshot motion{};
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 4000))
        {
            return 1;
        }

        // 正常な現在位置を共有する。
        device.position[0] = 1.0;
        device.position[1] = 2.0;
        device.position[2] = 3.0;

        const uint64_t beforeWrite = GetTickCount64();

        if (!check("I408 Servo motion sharing",
            updateIntegrationServoControl(
                state, watchdog, servo, 4010,
                &sharing, &device) &&
            sharing.tryRead(motion) &&
            motion.valid &&
            motion.currentPosition[0] == 1.0 &&
            motion.currentPosition[1] == 2.0 &&
            motion.currentPosition[2] == 3.0 &&
            motion.updateSequence == 1 &&
            motion.updatedAt >= beforeWrite &&
            motion.updatedAt <= GetTickCount64()))
        {
            return 1;
        }

        // 位置を変更して再度共有する。
        const uint64_t previousTime = motion.updatedAt;
        device.position[0] = 4.0;

        if (!check("I409 Servo motion update",
            updateIntegrationServoControl(
                state, watchdog, servo, 4020,
                &sharing, &device) &&
            sharing.tryRead(motion) &&
            motion.currentPosition[0] == 4.0 &&
            motion.updateSequence == 2 &&
            motion.updatedAt >= previousTime &&
            motion.updatedAt <= GetTickCount64()))
        {
            return 1;
        }

        // 別スレッドから共有更新を試み、
        // ロック競合による更新失敗を模擬する。
        const uint64_t lastUpdateTime = motion.updatedAt;
        device.position[0] = 5.0;
        bool continued = false;

        AcquireSRWLockExclusive(&sharing.lock);

        std::thread worker([&]()
            {
                continued = updateIntegrationServoControl(
                    state, watchdog, servo, 4030,
                    &sharing, &device);
            });

        worker.join();

        ReleaseSRWLockExclusive(&sharing.lock);

        if (!check("I410 Motion contention is not device fault",
            continued &&
            !state.hasFaultNotification() &&
            state.progress.load() == ReplayProgress::Guiding &&
            sharing.tryRead(motion) &&
            motion.updateSequence == 2 &&
            motion.updatedAt == lastUpdateTime &&
            motion.currentPosition[0] == 4.0))
        {
            return 1;
        }

        // デバイス状態取得異常を模擬する。
        device.readSucceeded = false;
        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        if (!check("I411 Device read failure and stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 4040,
                &sharing, &device) &&
            state.getFaultNotification(
                faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::DeviceError &&
            state.progress.load() == ReplayProgress::Stopped &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            sharing.tryRead(motion) &&
            motion.updateSequence == 2))
        {
            return 1;
        }

        // デバイス状態が回復しても更新を再開しない。
        device.readSucceeded = true;

        if (!check("I412 No motion update after stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 4050,
                &sharing, &device) &&
            sharing.tryRead(motion) &&
            motion.updateSequence == 2 &&
            motion.updatedAt == lastUpdateTime &&
            motion.currentPosition[0] == 4.0))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 servo motion tests: 5 passed, 0 failed\n");

    // 軌道データ参照の専用試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        std::vector<MotionSample> data;

        double position[3] = { -1.0, -1.0, -1.0 };

        // 未公開の軌道データを準備する。
        if (!prepareIntegrationTestData(state, data))
        {
            return 1;
        }

        // 未公開データへの参照を拒否する。
        if (!check("I413 Unpublished trajectory rejected",
            updateIntegrationServoControl(
                state, watchdog, servo, 5000,
                nullptr, nullptr, &data) &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            !servo.tryGetInitialPosition(1, position)))
        {
            return 1;
        }

        // 軌道データを公開し、生存監視を開始する。
        if (!state.tryPublishData(true) ||
            !watchdog.tryStartMonitoring(5000))
        {
            return 1;
        }

        watchdog.updateMainHeartbeat(5000);

        // 不一致の開始要求を模擬する。
        state.startSession.store(2);

        if (!check("I414 Mismatched trajectory start rejected",
            updateIntegrationServoControl(
                state, watchdog, servo, 5010,
                nullptr, nullptr, &data) &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            !servo.tryGetInitialPosition(2, position)))
        {
            return 1;
        }

        // 正常な開始要求を発行する。
        state.startSession.store(0);

        if (!state.tryRequestStart(1, true))
        {
            return 1;
        }

        // 公開済み軌道の参照と先頭位置取得を確認する。
        if (!check("I415 Valid trajectory reference",
            updateIntegrationServoControl(
                state, watchdog, servo, 5020,
                nullptr, nullptr, &data) &&
            servo.trajectory == &data &&
            servo.trajectorySession == 1 &&
            !state.canModifyData() &&
            servo.tryGetInitialPosition(1, position) &&
            position[0] == data.front().position[0] &&
            position[1] == data.front().position[1] &&
            position[2] == data.front().position[2]))
        {
            return 1;
        }

        // 不一致セッションからの位置取得を拒否する。
        if (!check("I416 Mismatched position request rejected",
            !servo.tryGetInitialPosition(2, position)))
        {
            return 1;
        }

        // 空データに対する位置取得関数の防御処理を確認する。
        {
            std::vector<MotionSample> emptyData;
            IntegrationServoStatus emptyServo;

            emptyServo.trajectory = &emptyData;
            emptyServo.trajectorySession = 1;

            if (!check("I417 Empty trajectory rejected",
                !emptyServo.tryGetInitialPosition(1, position)))
            {
                return 1;
            }
        }

        // 正常に参照中のセッションに停止を要求する。
        if (!state.tryRequestStop(1))
        {
            return 1;
        }

        // 参照解除・セッション閉鎖・終了通知を確認する。
        if (!check("I418 Trajectory reference release",
            !updateIntegrationServoControl(
                state, watchdog, servo, 5030,
                nullptr, nullptr, &data) &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            !state.canModifyData() &&
            !servo.tryGetInitialPosition(1, position)))
        {
            return 1;
        }

        // メイン側で参照終了を確認し、凍結を解除する。
        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();

        // 凍結解除後のデータ変更を模擬する。
        data.clear();

        // 停止済みセッションが再参照しないことを確認する。
        if (!check("I419 No trajectory reference after stop",
            state.canModifyData() &&
            !updateIntegrationServoControl(
                state, watchdog, servo, 5040,
                nullptr, nullptr, &data) &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            !servo.tryGetInitialPosition(1, position)))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 trajectory reference tests: 7 passed, 0 failed\n");

    // Guiding時の目標位置管理の正常系試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        std::vector<MotionSample> data;

        if (!check("I420 Initial target invalid",
            !servo.targetValid))
        {
            return 1;
        }

        if (!startIntegrationMainControl(
            state, watchdog, data, 6000))
        {
            return 1;
        }

        // 初期値のままでは合格しないようにする。
        servo.targetPosition[0] = -1.0;
        servo.targetPosition[1] = -1.0;
        servo.targetPosition[2] = -1.0;

        if (!check("I421 Guiding target initialized",
            updateIntegrationServoControl(
                state, watchdog, servo, 6010,
                nullptr, nullptr, &data) &&
            servo.targetValid &&
            servo.targetPosition[0] == data.front().position[0] &&
            servo.targetPosition[1] == data.front().position[1] &&
            servo.targetPosition[2] == data.front().position[2]))
        {
            return 1;
        }

        if (!check("I423 Guiding target maintained",
            updateIntegrationServoControl(
                state, watchdog, servo, 6020) &&
            servo.targetValid &&
            servo.targetPosition[0] == data.front().position[0] &&
            servo.targetPosition[1] == data.front().position[1] &&
            servo.targetPosition[2] == data.front().position[2]))
        {
            return 1;
        }

        if (!state.tryRequestStop(1))
        {
            return 1;
        }

        if (!check("I424 Target invalidated on stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 6030,
                nullptr, nullptr, &data) &&
            !servo.targetValid &&
            servo.trajectory == nullptr &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }

        if (!check("I426 No target after stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 6040,
                nullptr, nullptr, &data) &&
            !servo.targetValid))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Guiding target normal tests: 5 passed, 0 failed\n");

    // 異常停止時の目標位置無効化試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        // 正常にGuidingを開始する。
        if (!startIntegrationMainControl(
            state, watchdog, data, 7000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 7010,
                nullptr, &device, &data) ||
            !servo.targetValid ||
            state.progress.load() != ReplayProgress::Guiding)
        {
            return 1;
        }

        // デバイス状態取得異常を発生させる。
        device.readSucceeded = false;

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        if (!check("I425 Target invalidated on device fault",
            !updateIntegrationServoControl(
                state, watchdog, servo, 7020,
                nullptr, &device, &data) &&
            state.getFaultNotification(faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::DeviceError &&
            !servo.targetValid &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }
    }

    // 先頭位置取得失敗時の異常停止試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        std::vector<MotionSample> emptyData;

        // 空の軌道データが公開された異常状態を模擬する。
        if (!state.tryPublishData(true) ||
            !watchdog.tryStartMonitoring(8000))
        {
            return 1;
        }

        watchdog.updateMainHeartbeat(8000);

        if (!state.tryRequestStart(1, true))
        {
            return 1;
        }

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        if (!check("I427 Initial position failure and stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 8010,
                nullptr, nullptr, &emptyData) &&
            state.getFaultNotification(faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::SafetyViolation &&
            !servo.targetValid &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }
    }

    // 軌道データ省略時の互換性試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 9000))
        {
            return 1;
        }

        // 軌道データを渡さずにGuidingを開始する。
        if (!check("I428 Target invalid without trajectory",
            updateIntegrationServoControl(
                state, watchdog, servo, 9010) &&
            state.progress.load() == ReplayProgress::Guiding &&
            !servo.targetValid &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            !state.hasFaultNotification() &&
            state.tryRequestStop(1) &&
            !updateIntegrationServoControl(
                state, watchdog, servo, 9020) &&
            !servo.targetValid &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Guiding target abnormal and compatibility tests: "
        "3 passed, 0 failed\n");

    // Guiding時の目標位置共有試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        ReplayMotionSnapshot motion{};
        std::vector<MotionSample> data;

        if (!prepareIntegrationTestData(state, data))
        {
            return 1;
        }

        // 公開前に軌道全体を平行移動する。
        // 座標の初期値だけでは試験に合格しないようにする。
        for (auto& sample : data)
        {
            sample.position[0] += 10.0;
            sample.position[1] += 20.0;
            sample.position[2] += 30.0;
        }

        // 共有情報が初期状態では無効であることを確認する。
        if (!sharing.tryRead(motion) ||
            motion.valid ||
            motion.targetValid)
        {
            return 1;
        }

        // 専用試験用の軌道を公開する。
        if (!state.tryPublishData(true) ||
            !watchdog.tryStartMonitoring(10000))
        {
            return 1;
        }

        watchdog.updateMainHeartbeat(10000);

        if (!state.tryRequestStart(1, true))
        {
            return 1;
        }

        device.position[0] = 1.0;
        device.position[1] = 2.0;
        device.position[2] = 3.0;

        if (!check("I422 Guiding target motion sharing",
            updateIntegrationServoControl(
                state, watchdog, servo, 10010,
                &sharing, &device, &data) &&
            state.progress.load() == ReplayProgress::Guiding &&
            servo.targetValid &&
            sharing.tryRead(motion) &&
            motion.valid &&
            motion.targetValid &&
            motion.updateSequence == 1 &&
            motion.targetPosition[0] == 10.0 &&
            motion.targetPosition[1] == 20.0 &&
            motion.targetPosition[2] == 30.0 &&
            motion.targetPosition[0] == servo.targetPosition[0] &&
            motion.targetPosition[1] == servo.targetPosition[1] &&
            motion.targetPosition[2] == servo.targetPosition[2] &&
            motion.currentPosition[0] == 1.0 &&
            motion.currentPosition[1] == 2.0 &&
            motion.currentPosition[2] == 3.0))
        {
            return 1;
        }

        // 正常停止して軌道参照を終了する。
        if (!state.tryRequestStop(1) ||
            updateIntegrationServoControl(
                state, watchdog, servo, 10020,
                &sharing, &device, &data) ||
            !state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    // 軌道データ省略時の運動状態共有試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        ReplayMotionSnapshot motion{};
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 11000))
        {
            return 1;
        }

        device.position[0] = 4.0;
        device.position[1] = 5.0;
        device.position[2] = 6.0;

        // 軌道データを省略して運動状態を共有する。
        if (!check("I429 Motion sharing without trajectory",
            updateIntegrationServoControl(
                state, watchdog, servo, 11010,
                &sharing, &device) &&
            state.progress.load() == ReplayProgress::Guiding &&
            !servo.targetValid &&
            servo.trajectory == nullptr &&
            sharing.tryRead(motion) &&
            motion.valid &&
            !motion.targetValid &&
            motion.updateSequence == 1 &&
            motion.currentPosition[0] == 4.0 &&
            motion.currentPosition[1] == 5.0 &&
            motion.currentPosition[2] == 6.0 &&
            !state.hasFaultNotification()))
        {
            return 1;
        }

        // 正常停止と公開解除を確認する。
        if (!state.tryRequestStop(1) ||
            updateIntegrationServoControl(
                state, watchdog, servo, 11020,
                &sharing, &device) ||
            !state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Guiding target sharing tests: 2 passed, 0 failed\n");

    // 再生時間管理情報の初期状態・初期化試験。
    {
        IntegrationServoStatus servo;

        if (!check("I441-A Initial playback time invalid",
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0))
        {
            return 1;
        }

        // 初期値のままでは合格しないようにする。
        servo.playbackStartedAt = 1000;
        servo.playbackLastAt = 1020;
        servo.playbackElapsedMs = 20;
        servo.playbackTimeValid = true;

        servo.resetPlaybackTime();

        if (!check("I441-B Playback time reset",
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0))
        {
            return 1;
        }
    }

    // 正常停止時の再生時間管理初期化試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        // 正常にGuidingを開始する。
        if (!startIntegrationMainControl(
            state, watchdog, data, 12000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 12010,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Guiding)
        {
            return 1;
        }

        // 有効な再生時間管理情報を模擬する。
        servo.playbackStartedAt = 12010;
        servo.playbackLastAt = 12020;
        servo.playbackElapsedMs = 10;
        servo.playbackTimeValid = true;

        if (!state.tryRequestStop(1))
        {
            return 1;
        }

        if (!check("I441-C Playback time reset on stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 12030,
                nullptr, &device, &data) &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            servo.closedSession == 1 &&
            servo.trajectory == nullptr &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            !updateIntegrationServoControl(
                state, watchdog, servo, 12040,
                nullptr, &device, &data) &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    // 異常停止時の再生時間管理初期化試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        // 正常にGuidingを開始する。
        if (!startIntegrationMainControl(
            state, watchdog, data, 13000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 13010,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Guiding)
        {
            return 1;
        }

        // 有効な再生時間管理情報を模擬する。
        servo.playbackStartedAt = 13010;
        servo.playbackLastAt = 13020;
        servo.playbackElapsedMs = 10;
        servo.playbackTimeValid = true;

        // デバイス状態取得異常を発生させる。
        device.readSucceeded = false;

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        if (!check("I441-D Playback time reset on fault",
            !updateIntegrationServoControl(
                state, watchdog, servo, 13030,
                nullptr, &device, &data) &&
            state.getFaultNotification(faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::DeviceError &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            servo.trajectory == nullptr &&
            servo.closedSession == 1 &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Playback time reset tests: 4 passed, 0 failed\n");

    // Playing遷移と再生時間管理の正常系試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 14000))
        {
            return 1;
        }

        // 区間管理情報の初期状態を確認する。
        if (!check("I443-A Initial sample index invalid",
            servo.playbackSampleIndex == 0 &&
            !servo.playbackSampleValid))
        {
            return 1;
        }

        // 開始位置に到達しても再生許可がなければ遷移しない。
        if (!check("I431 No playback permission",
            updateIntegrationServoControl(
                state, watchdog, servo, 14010,
                nullptr, &device, &data) &&
            state.progress.load() == ReplayProgress::Guiding &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0))
        {
            return 1;
        }

        if (!state.tryRequestPlay(1, true))
        {
            return 1;
        }

        // 再生許可後に開始位置から離れる。
        device.position[0] = 1.0;

        if (!check("I432 Departure after permission",
            updateIntegrationServoControl(
                state, watchdog, servo, 14020,
                nullptr, &device, &data) &&
            state.progress.load() == ReplayProgress::Guiding &&
            state.playSession.load() == 1 &&
            !servo.playbackTimeValid))
        {
            return 1;
        }

        // Guiding中は区間管理情報を有効化しない。
        if (!check("I443-B Sample index invalid during Guiding",
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0))
        {
            return 1;
        }

        // 初期化処理の実行を確認するための試験用初期値。
        servo.playbackSampleIndex = 1;

        // 開始位置へ再到達する。
        device.position[0] = 0.0;

        if (!check("I430/I433 Playing on arrival",
            updateIntegrationServoControl(
                state, watchdog, servo, 14030,
                nullptr, &device, &data) &&
            state.progress.load() == ReplayProgress::Playing))
        {
            return 1;
        }

        if (!check("I436 Playback time initialized",
            servo.playbackTimeValid &&
            servo.playbackStartedAt == 14030 &&
            servo.playbackLastAt == 14030 &&
            servo.playbackElapsedMs == 0))
        {
            return 1;
        }

        // Playing遷移時の区間管理情報初期化を確認する。
        if (!check("I443-C Sample index initialized",
            servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0))
        {
            return 1;
        }

        // 次の反復で開始時刻を再設定しない。
        if (!check("I440 Playback start time retained",
            updateIntegrationServoControl(
                state, watchdog, servo, 14040,
                nullptr, &device, &data) &&
            state.progress.load() == ReplayProgress::Playing &&
            servo.playbackTimeValid &&
            servo.playbackStartedAt == 14030))
        {
            return 1;
        }

        // 経過時間10msに対応する区間への移動を確認する。
        if (!check("I443-D Sample index advanced",
            servo.playbackSampleValid &&
            servo.playbackSampleIndex == 1))
        {
            return 1;
        }

        // 実際にPlayingへ遷移した状態から停止する。
        if (!state.tryRequestStop(1) ||
            !check("I441-E Stop during Playing",
                !updateIntegrationServoControl(
                    state, watchdog, servo, 14050,
                    nullptr, &device, &data) &&
                state.progress.load() == ReplayProgress::Stopped &&
                !servo.playbackTimeValid &&
                servo.playbackStartedAt == 0 &&
                servo.playbackLastAt == 0 &&
                servo.playbackElapsedMs == 0 &&
                state.releasedSession.load() == 1))
        {
            return 1;
        }

        // 通常停止時に区間管理情報が無効化される。
        if (!check("I443-E Sample index reset on stop",
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0))
        {
            return 1;
        }

        // 停止後に再度呼び出しても有効化されない。
        if (!check("I443-F Sample index remains invalid after stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 14060,
                nullptr, &device, &data) &&
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0 &&
            state.progress.load() == ReplayProgress::Stopped))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Playing normal and sample index tests: 12 passed, 0 failed\n");

    // Playing遷移時の停止要求・異常優先試験。
    for (int testCase = 0; testCase < 2; ++testCase)
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 15000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 15010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true))
        {
            return 1;
        }

        // 再生許可後に停止要求またはデバイス異常を発生させる。
        if (testCase == 0)
        {
            if (!state.tryRequestStop(1))
            {
                return 1;
            }
        }
        else
        {
            device.readSucceeded = false;
        }

        const bool continued =
            updateIntegrationServoControl(
                state, watchdog, servo, 15020,
                nullptr, &device, &data);

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        const bool faultCorrect =
            testCase == 0
            ? !state.hasFaultNotification()
            : state.getFaultNotification(
                faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::DeviceError;

        if (!check(
            testCase == 0
            ? "I434 Stop takes priority over Playing"
            : "I435 Fault takes priority over Playing",
            !continued &&
            faultCorrect &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Playing stop priority tests: 2 passed, 0 failed\n");

    // 軌道情報・デバイス情報欠落時の遷移拒否試験。
    for (int testCase = 0; testCase < 2; ++testCase)
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        const auto* testTrajectory =
            testCase == 0 ? nullptr : &data;

        const auto* testDevice =
            testCase == 1 ? nullptr : &device;

        if (!startIntegrationMainControl(
            state, watchdog, data, 16000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 16010,
                nullptr, testDevice, testTrajectory) ||
            !state.tryRequestPlay(1, true))
        {
            return 1;
        }

        if (!check(
            testCase == 0
            ? "I442-A Missing trajectory"
            : "I442-B Missing device",
            updateIntegrationServoControl(
                state, watchdog, servo, 16020,
                nullptr, testDevice, testTrajectory) &&
            state.progress.load() == ReplayProgress::Guiding &&
            !servo.playbackTimeValid &&
            !state.hasFaultNotification()))
        {
            return 1;
        }

        if (!state.tryRequestStop(1) ||
            updateIntegrationServoControl(
                state, watchdog, servo, 16030,
                nullptr, testDevice, testTrajectory) ||
            !state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    // 時刻0でのPlaying遷移試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 0) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 0,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true))
        {
            return 1;
        }

        if (!check("I436-B Valid zero start time",
            updateIntegrationServoControl(
                state, watchdog, servo, 0,
                nullptr, &device, &data) &&
            state.progress.load() == ReplayProgress::Playing &&
            servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0))
        {
            return 1;
        }

        if (!state.tryRequestStop(1) ||
            updateIntegrationServoControl(
                state, watchdog, servo, 1,
                nullptr, &device, &data) ||
            !state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Playing compatibility tests: 3 passed, 0 failed\n");

    // 未初期化専用時刻によるPlaying遷移拒否試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 17000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 17010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true))
        {
            return 1;
        }

        const bool continued =
            updateIntegrationServoControl(
                state, watchdog, servo,
                ReplayWatchdog::UNINITIALIZED,
                nullptr, &device, &data);

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        if (!check("I439 Invalid playback start time",
            !continued &&
            state.getFaultNotification(
                faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::SafetyViolation &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.playbackTimeValid &&
            servo.trajectory == nullptr &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Invalid time tests: 1 passed, 0 failed\n");

    // Playing中のデバイス異常停止試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        // 正常にPlayingへ遷移させる。
        if (!startIntegrationMainControl(
            state, watchdog, data, 18000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 18010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 18020,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Playing ||
            !servo.playbackTimeValid)
        {
            return 1;
        }

        // 区間管理情報が有効化されていることを確認する。
        if (!servo.playbackSampleValid)
        {
            return 1;
        }

        // 区間移動後の状態を模擬する。
        servo.playbackSampleIndex = 1;

        // Playing中にデバイス状態取得異常を発生させる。
        device.readSucceeded = false;

        const bool continued =
            updateIntegrationServoControl(
                state, watchdog, servo, 18030,
                nullptr, &device, &data);

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        const bool stoppedCorrectly =
            !continued &&
            state.getFaultNotification(
                faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::DeviceError &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1;

        // 異常停止直後の区間管理情報を確認する。
        if (!check("I443-G Sample index reset on fault",
            stoppedCorrectly &&
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0))
        {
            return 1;
        }

        // デバイス状態が回復しても再開しない。
        device.readSucceeded = true;

        const bool restarted =
            updateIntegrationServoControl(
                state, watchdog, servo, 18040,
                nullptr, &device, &data);

        if (!check("I441-F Device fault during Playing",
            stoppedCorrectly &&
            !restarted &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.playbackTimeValid &&
            servo.trajectory == nullptr))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Playing device fault tests: 2 passed, 0 failed\n");

    // Playing中の経過時間更新試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        if (!startIntegrationMainControl(
            state, watchdog, data, 19000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 19010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 19020,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Playing)
        {
            return 1;
        }

        // 軌道終端より前の現在時刻と期待する経過時間。
        const uint64_t times[] = {
            19025, 19035, 19035, 19039
        };

        const uint64_t expected[] = {
            5, 15, 15, 19
        };

        bool correct = true;

        for (int i = 0; i < 4; ++i)
        {
            if (!updateIntegrationServoControl(
                state, watchdog, servo, times[i],
                nullptr, &device, &data) ||
                !servo.playbackTimeValid ||
                servo.playbackStartedAt != 19020 ||
                servo.playbackLastAt != times[i] ||
                servo.playbackElapsedMs != expected[i] ||
                state.progress.load() != ReplayProgress::Playing ||
                state.hasFaultNotification())
            {
                correct = false;
                break;
            }
        }

        if (!check("I437 Playback elapsed time updates",
            correct))
        {
            return 1;
        }

        if (!state.tryRequestStop(1) ||
            updateIntegrationServoControl(
                state, watchdog, servo, 19050,
                nullptr, &device, &data) ||
            !state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Elapsed time normal tests: 1 passed, 0 failed\n");

    // Playing中の時間管理異常試験。
    const char* elapsedFaultTests[] = {
        "I438 Playback time reversal",
        "I438-B Invalid playback time state",
        "I439-B Invalid time during Playing"
    };

    for (int i = 0; i < 3; ++i)
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        // 正常にPlayingへ遷移し、経過時間を更新する。
        if (!startIntegrationMainControl(
            state, watchdog, data, 20000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 20010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 20020,
                nullptr, &device, &data) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 20030,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Playing ||
            !servo.playbackTimeValid ||
            servo.playbackElapsedMs != 10)
        {
            return 1;
        }

        uint64_t now = 20040;

        // 試験ごとに異なる時間管理異常を発生させる。
        if (i == 0)
        {
            // 前回時刻より前の時刻を与える。
            now = 20025;
        }
        else if (i == 1)
        {
            // 時間管理情報を意図的に無効化する。
            servo.playbackTimeValid = false;
        }
        else
        {
            // 未初期化専用時刻を与える。
            now = ReplayWatchdog::UNINITIALIZED;
        }

        const bool continued =
            updateIntegrationServoControl(
                state, watchdog, servo, now,
                nullptr, &device, &data);

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        if (!check(elapsedFaultTests[i],
            !continued &&
            state.getFaultNotification(
                faultSession, faultCode) &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::SafetyViolation &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            !servo.targetValid &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Elapsed time fault tests: 3 passed, 0 failed\n");

    // 補間区間検索の独立試験。
    {
        std::vector<MotionSample> data(12);

        // 0msから110msまで10ms間隔の軌道を作成する。
        for (size_t i = 0; i < data.size(); ++i)
        {
            data[i].time_ms = i * 10;
        }

        struct IntervalTest
        {
            const char* name;
            size_t currentIndex;
            uint64_t elapsedTimeMs;
            bool expectedSuccess;
            size_t expectedIndex;
        };

        const IntervalTest tests[] =
        {
            {"I445-A Current interval", 2, 25, true, 2},
            {"I445-B Exact interval start", 2, 20, true, 2},
            {"I445-C Exact next sample", 2, 30, true, 3},
            {"I446-A Forward search", 1, 35, true, 3},
            {"I446-B Fourth forward step", 1, 50, true, 5},
            {"I447-A Binary search boundary", 1, 60, true, 6},
            {"I447-B Binary search distant interval", 0, 95, true, 9},
            {"I447-C Last interval", 0, 109, true, 10},
            {"I451-A Invalid current index", 11, 25, false, 999},
            {"I451-B Backward time", 2, 19, false, 999},
            {"I451-C Terminal time", 0, 110, false, 999},
            {"I451-D Beyond terminal time", 0, 120, false, 999}
        };

        for (const auto& test : tests)
        {
            // 失敗時に結果が変更されないことも確認する。
            size_t resultIndex = 999;

            const bool succeeded =
                tryFindPlaybackSampleInterval(
                    &data,
                    test.currentIndex,
                    test.elapsedTimeMs,
                    resultIndex);

            if (!check(test.name,
                succeeded == test.expectedSuccess &&
                resultIndex == test.expectedIndex))
            {
                return 1;
            }
        }

        size_t resultIndex = 999;

        if (!check("I452-A Null trajectory",
            !tryFindPlaybackSampleInterval(
                nullptr, 0, 0, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }

        std::vector<MotionSample> shortData(1);

        if (!check("I452-B Insufficient samples",
            !tryFindPlaybackSampleInterval(
                &shortData, 0, 0, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }

        // 現在区間の時刻差を意図的に0にする。
        data[3].time_ms = data[2].time_ms;

        if (!check("I451-E Invalid interval duration",
            !tryFindPlaybackSampleInterval(
                &data, 2, 20, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Interval search tests: 15 passed, 0 failed\n");

    // サンプル数上限付近の区間検索試験。
    {
        std::vector<MotionSample> data(
            MAX_RESAMPLED_SAMPLES + 1);

        size_t resultIndex = 999;

        // 上限を1件超える軌道を拒否する。
        if (!check("I452-C Excessive sample count",
            !tryFindPlaybackSampleInterval(
                &data, 0, 0, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }

        // 上限ちょうどの軌道に変更する。
        data.resize(MAX_RESAMPLED_SAMPLES);

        for (size_t i = 0; i < data.size(); ++i)
        {
            data[i].time_ms =
                static_cast<uint64_t>(i) * 10;
        }

        // 軌道中央付近の区間を検索する。
        if (!check("I447-D Maximum sample count",
            tryFindPlaybackSampleInterval(
                &data, 0, 5000005, resultIndex) &&
            resultIndex == 500000))
        {
            return 1;
        }

        // 軌道の最終補間区間を検索する。
        if (!check("I447-E Maximum trajectory last interval",
            tryFindPlaybackSampleInterval(
                &data, 0,
                data.back().time_ms - 1,
                resultIndex) &&
            resultIndex == data.size() - 2))
        {
            return 1;
        }

        // 最終サンプル時刻では検索に失敗する。
        resultIndex = 999;

        if (!check("I447-F Maximum trajectory terminal time",
            !tryFindPlaybackSampleInterval(
                &data, 0,
                data.back().time_ms,
                resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Interval boundary tests: 4 passed, 0 failed\n");

    // 探索途中の異常区間と添字境界の試験。
    {
        std::vector<MotionSample> data(12);

        for (size_t i = 0; i < data.size(); ++i)
        {
            data[i].time_ms = i * 10;
        }

        size_t resultIndex = 999;

        // 順方向探索の最初の区間で時刻差を0にする。
        data[2].time_ms = data[1].time_ms;

        if (!check("I451-F Invalid forward interval",
            !tryFindPlaybackSampleInterval(
                &data, 0, 95, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }

        // 正常な時刻に戻す。
        data[2].time_ms = 20;

        // 二分探索の最初の区間で時刻差を0にする。
        data[9].time_ms = data[8].time_ms;

        if (!check("I451-G Zero duration binary interval",
            !tryFindPlaybackSampleInterval(
                &data, 0, 95, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }

        // 二分探索の最初の区間で時刻を逆転させる。
        data[9].time_ms = 79;

        if (!check("I451-H Reversed binary interval",
            !tryFindPlaybackSampleInterval(
                &data, 0, 95, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }

        // 正常な時刻に戻す。
        data[9].time_ms = 90;

        // 最大の添字を与えて範囲外参照を防止する。
        if (!check("I451-I Maximum invalid index",
            !tryFindPlaybackSampleInterval(
                &data,
                (std::numeric_limits<size_t>::max)(),
                25, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }

        // サンプル数0での減算・参照を防止する。
        std::vector<MotionSample> emptyData;

        if (!check("I452-D Empty trajectory",
            !tryFindPlaybackSampleInterval(
                &emptyData, 0, 0, resultIndex) &&
            resultIndex == 999))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Invalid interval tests: 5 passed, 0 failed\n");

    // XYZ線形補間の正常系試験。
    {
        std::vector<MotionSample> data(2);

        data[0].time_ms = 10;
        data[1].time_ms = 30;

        data[0].position[0] = 10.0;
        data[0].position[1] = -20.0;
        data[0].position[2] = 30.0;

        data[1].position[0] = 30.0;
        data[1].position[1] = 20.0;
        data[1].position[2] = 10.0;

        struct InterpolationTest
        {
            const char* name;
            uint64_t elapsedTimeMs;
            double expected[3];
        };

        const InterpolationTest tests[] =
        {
            {"I445-D Interpolation at interval start",
                10, {10.0, -20.0, 30.0}},

            {"I444-A Quarter interpolation",
                15, {15.0, -10.0, 25.0}},

            {"I444-B Midpoint interpolation",
                20, {20.0, 0.0, 20.0}},

            {"I444-C Three-quarter interpolation",
                25, {25.0, 10.0, 15.0}}
        };

        for (const auto& test : tests)
        {
            double result[3] = { 999.0, 999.0, 999.0 };

            if (!check(test.name,
                tryInterpolatePlaybackPosition(
                    &data, 0,
                    test.elapsedTimeMs, result) &&
                result[0] == test.expected[0] &&
                result[1] == test.expected[1] &&
                result[2] == test.expected[2]))
            {
                return 1;
            }
        }
    }

    fprintf(stderr,
        "I4 Interpolation normal tests: 4 passed, 0 failed\n");

    // XYZ線形補間の異常系試験。
    {
        std::vector<MotionSample> data(2);

        data[0].time_ms = 10;
        data[1].time_ms = 30;

        // 検索失敗と全軸の出力維持を共通処理で確認する。
        const auto rejected =
            [](const std::vector<MotionSample>* trajectory,
                size_t index, uint64_t elapsed)
            {
                double result[3] = { 999.0, 888.0, 777.0 };

                return
                    !tryInterpolatePlaybackPosition(
                        trajectory, index, elapsed, result) &&
                    result[0] == 999.0 &&
                    result[1] == 888.0 &&
                    result[2] == 777.0;
            };

        if (!check("I452-E Null interpolation trajectory",
            rejected(nullptr, 0, 20)))
        {
            return 1;
        }

        if (!check("I451-J Invalid interpolation index",
            rejected(&data, 1, 20)))
        {
            return 1;
        }

        if (!check("I451-K Before interpolation interval",
            rejected(&data, 0, 9)))
        {
            return 1;
        }

        if (!check("I451-L At interpolation interval end",
            rejected(&data, 0, 30)))
        {
            return 1;
        }

        // 時刻差0を拒否する。
        data[1].time_ms = 10;

        if (!check("I451-M Zero interpolation duration",
            rejected(&data, 0, 10)))
        {
            return 1;
        }

        data[1].time_ms = 30;

        // 最後の軸で異常が発生しても全軸の出力を維持する。
        data[0].position[2] =
            std::numeric_limits<double>::quiet_NaN();

        if (!check("I453-A NaN start position",
            rejected(&data, 0, 20)))
        {
            return 1;
        }

        data[0].position[2] = 0.0;

        data[1].position[2] =
            std::numeric_limits<double>::infinity();

        if (!check("I453-B Infinite end position",
            rejected(&data, 0, 20)))
        {
            return 1;
        }

        // 有限な入力でも補間計算中にオーバーフローし得る。
        const double maxValue =
            (std::numeric_limits<double>::max)();

        data[0].position[2] = -maxValue;
        data[1].position[2] = maxValue;

        if (!check("I453-C Nonfinite interpolation result",
            rejected(&data, 0, 20)))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Interpolation abnormal tests: 8 passed, 0 failed\n");

    // 軌道終端到達・超過による正常終了試験。
    const char* completionTests[] = {
        "I449 Playback completion at terminal time",
        "I450 Playback completion beyond terminal time"
    };

    const uint64_t completionTimes[] = {
        21040, 21045
    };

    for (int i = 0; i < 2; ++i)
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        // Playingへ遷移し、終端直前まで再生する。
        if (!startIntegrationMainControl(
            state, watchdog, data, 21000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 21010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 21020,
                nullptr, &device, &data) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 21039,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Playing ||
            servo.playbackElapsedMs != 19 ||
            state.canModifyData())
        {
            return 1;
        }

        // 停止要求を発行せずに軌道終端へ到達させる。
        const bool continued =
            updateIntegrationServoControl(
                state, watchdog, servo, completionTimes[i],
                nullptr, &device, &data);

        if (!check(completionTests[i],
            !continued &&
            !state.hasFaultNotification() &&
            state.stopSession.load() == 0 &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.targetValid &&
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0 &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            !state.canModifyData()))
        {
            return 1;
        }

        // メイン側が終了通知を確認して凍結を解除する。
        if (!state.tryReleaseData() ||
            !state.canModifyData())
        {
            return 1;
        }

        watchdog.stopMonitoring();

        // 正常終了したセッションの再開を拒否する。
        if (state.tryRequestStart(1, true) ||
            state.tryRequestPlay(1, true) ||
            updateIntegrationServoControl(
                state, watchdog, servo, 21060,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Stopped ||
            servo.closedSession != 1 ||
            servo.trajectory != nullptr)
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Playback completion tests: 2 passed, 0 failed\n");

    // 軌道終端到達時の停止要求・異常優先試験。
    const char* completionPriorityTests[] = {
        "I455-A Stop priority at terminal time",
        "I455-B Fault priority at terminal time"
    };

    for (int i = 0; i < 2; ++i)
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        // Playingへ遷移し、終端直前まで再生する。
        if (!startIntegrationMainControl(
            state, watchdog, data, 22000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 22010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 22020,
                nullptr, &device, &data) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 22039,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Playing ||
            servo.playbackElapsedMs != 19)
        {
            return 1;
        }

        // 試験ごとに停止要求または異常を発生させる。
        if (i == 0)
        {
            if (!state.tryRequestStop(1))
            {
                return 1;
            }
        }
        else
        {
            device.readSucceeded = false;
        }

        // 軌道終端と同じ時刻でサーボ処理を実行する。
        const bool continued =
            updateIntegrationServoControl(
                state, watchdog, servo, 22040,
                nullptr, &device, &data);

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        const bool priorityCorrect =
            (i == 0)
            ? (state.stopSession.load() == 1 &&
                !state.hasFaultNotification())
            : (state.stopSession.load() == 0 &&
                state.getFaultNotification(
                    faultSession, faultCode) &&
                faultSession == 1 &&
                faultCode == ReplayFaultCode::DeviceError);

        if (!check(completionPriorityTests[i],
            !continued &&
            priorityCorrect &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            !state.canModifyData()))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Completion priority tests: 2 passed, 0 failed\n");

    // Playing中の区間検索・目標位置計算の正常系試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data(12);

        // XYZ座標が変化する専用模擬軌道を生成する。
        for (size_t i = 0; i < data.size(); ++i)
        {
            data[i].time_ms = i * 10;
            data[i].position[0] =
                static_cast<double>(i) * 0.5;
            data[i].position[1] =
                static_cast<double>(i) * 0.25;
            data[i].position[2] =
                static_cast<double>(i) * -0.25;
        }

        // 模擬軌道を公開してPlayingへ遷移する。
        if (!state.tryPublishData(true) ||
            !watchdog.tryStartMonitoring(23000) ||
            !watchdog.updateMainHeartbeat(23000) ||
            !state.tryRequestStart(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 23010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 23020,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Playing)
        {
            return 1;
        }

        // 時刻・期待区間番号・期待XYZ座標を定義する。
        struct TargetPositionTest
        {
            const char* name;
            uint64_t elapsed;
            size_t index;
            double position[3];
        };

        const TargetPositionTest tests[] = {
            {"I444-D Integrated XYZ interpolation",
                5, 0, {0.25, 0.125, -0.125}},
            {"I445-E Integrated next interval",
                10, 1, {0.5, 0.25, -0.25}},
            {"I447-G Integrated distant interval",
                75, 7, {3.75, 1.875, -1.875}},
            {"I448 Integrated same elapsed time",
                75, 7, {3.75, 1.875, -1.875}}
        };

        // 各時刻における区間番号とXYZ目標位置を確認する。
        for (const auto& test : tests)
        {
            const uint64_t now = 23020 + test.elapsed;

            if (!watchdog.updateMainHeartbeat(now) ||
                !check(test.name,
                    updateIntegrationServoControl(
                        state, watchdog, servo, now,
                        nullptr, &device, &data) &&
                    state.progress.load() ==
                    ReplayProgress::Playing &&
                    !state.hasFaultNotification() &&
                    servo.playbackSampleValid &&
                    servo.playbackSampleIndex == test.index &&
                    servo.targetValid &&
                    servo.targetPosition[0] == test.position[0] &&
                    servo.targetPosition[1] == test.position[1] &&
                    servo.targetPosition[2] == test.position[2]))
            {
                return 1;
            }
        }

        // 通常の停止処理によって軌道参照を終了する。
        if (!state.tryRequestStop(1) ||
            updateIntegrationServoControl(
                state, watchdog, servo, 23100,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Stopped ||
            !state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Integrated target position tests: 4 passed, 0 failed\n");

    // 目標位置計算の異常系・停止優先試験。
    const char* targetFailureTests[] = {
        "I451-N Integrated interval search failure",
        "I453-D Integrated interpolation failure",
        "I455-C Stop priority during target update",
        "I455-D Fault priority during target update"
    };

    for (int i = 0; i < 4; ++i)
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data(4);

        // 専用模擬軌道を生成する。
        for (size_t j = 0; j < data.size(); ++j)
        {
            data[j].time_ms = j * 10;
            data[j].position[0] =
                static_cast<double>(j) * 0.5;
        }

        // 公開前に試験用の異常データを設定する。
        if (i == 0)
        {
            // 第2区間の時間幅を0にする。
            data[2].time_ms = data[1].time_ms;
        }
        else if (i == 1)
        {
            // 第2区間の終点Z座標を非有限値にする。
            data[2].position[2] =
                std::numeric_limits<double>::infinity();
        }

        // 第1区間までは正常に再生する。
        if (!state.tryPublishData(true) ||
            !watchdog.tryStartMonitoring(24000) ||
            !watchdog.updateMainHeartbeat(24000) ||
            !state.tryRequestStart(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 24010,
                nullptr, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 24020,
                nullptr, &device, &data) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 24025,
                nullptr, &device, &data) ||
            state.progress.load() != ReplayProgress::Playing ||
            !servo.targetValid ||
            servo.playbackSampleIndex != 0 ||
            servo.targetPosition[0] != 0.25)
        {
            return 1;
        }

        // 停止要求またはデバイス異常を発生させる。
        if (i == 2)
        {
            if (!state.tryRequestStop(1))
            {
                return 1;
            }
        }
        else if (i == 3)
        {
            device.readSucceeded = false;
        }

        // 第2区間への移動を試みる。
        const bool continued =
            updateIntegrationServoControl(
                state, watchdog, servo, 24035,
                nullptr, &device, &data);

        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        const bool faultCorrect =
            (i == 2)
            ? (!state.hasFaultNotification() &&
                state.stopSession.load() == 1)
            : (state.getFaultNotification(
                faultSession, faultCode) &&
                faultSession == 1 &&
                faultCode ==
                ((i == 3)
                    ? ReplayFaultCode::DeviceError
                    : ReplayFaultCode::SafetyViolation));

        // 停止完了と不正な目標位置更新の拒否を確認する。
        if (!check(targetFailureTests[i],
            !continued &&
            faultCorrect &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.targetValid &&
            servo.targetPosition[0] == 0.25 &&
            servo.targetPosition[1] == 0.0 &&
            servo.targetPosition[2] == 0.0 &&
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0 &&
            !servo.playbackTimeValid &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            !state.canModifyData()))
        {
            return 1;
        }

        if (!state.tryReleaseData())
        {
            return 1;
        }

        watchdog.stopMonitoring();
    }

    fprintf(stderr,
        "I4 Integrated target failure tests: 4 passed, 0 failed\n");

    // Playing中の運動状態共有試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        ReplayMotionSharing sharing;
        ReplayMotionSnapshot motion{};
        std::vector<MotionSample> data;

        // 既存の固定試験データを使用してPlayingへ遷移する。
        if (!startIntegrationMainControl(
            state, watchdog, data, 25000) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 25010,
                &sharing, &device, &data) ||
            !state.tryRequestPlay(1, true) ||
            !updateIntegrationServoControl(
                state, watchdog, servo, 25020,
                &sharing, &device, &data))
        {
            return 1;
        }

        // 現在位置と目標位置が異なる状態を設定する。
        device.position[0] = 1.0;
        device.position[1] = 2.0;
        device.position[2] = 3.0;

        // 再生経過時間12msにおける共有情報を確認する。
        if (!check("I454-A Playing motion sharing",
            updateIntegrationServoControl(
                state, watchdog, servo, 25032,
                &sharing, &device, &data) &&
            state.progress.load() == ReplayProgress::Playing &&
            sharing.tryRead(motion) &&
            motion.valid &&
            motion.targetValid &&
            motion.currentPosition[0] == 1.0 &&
            motion.currentPosition[1] == 2.0 &&
            motion.currentPosition[2] == 3.0 &&
            motion.targetPosition[0] == servo.targetPosition[0] &&
            motion.targetPosition[1] == servo.targetPosition[1] &&
            motion.targetPosition[2] == servo.targetPosition[2] &&
            std::abs(motion.targetPosition[0] - 0.6) < 1e-9 &&
            motion.elapsedTimeMs == 12 &&
            motion.sampleIndex == 1 &&
            motion.updateSequence == 3))
        {
            return 1;
        }

        // ロック競合前の共有状態を保存する。
        const uint64_t previousUpdateTime = motion.updatedAt;
        const double previousTarget = motion.targetPosition[0];

        bool continued = false;

        // 既存試験と同じ方法で共有ロック競合を模擬する。
        AcquireSRWLockExclusive(&sharing.lock);

        std::thread worker([&]()
            {
                continued = updateIntegrationServoControl(
                    state, watchdog, servo, 25035,
                    &sharing, &device, &data);
            });

        worker.join();

        ReleaseSRWLockExclusive(&sharing.lock);

        // 共有失敗時も内部目標位置の計算は継続する。
        if (!check("I454-B Playing target during contention",
            continued &&
            !state.hasFaultNotification() &&
            state.progress.load() == ReplayProgress::Playing &&
            servo.targetValid &&
            servo.playbackElapsedMs == 15 &&
            servo.playbackSampleIndex == 1 &&
            servo.targetPosition[0] == 0.75 &&
            sharing.tryRead(motion) &&
            motion.updateSequence == 3 &&
            motion.updatedAt == previousUpdateTime &&
            motion.elapsedTimeMs == 12 &&
            motion.targetPosition[0] == previousTarget))
        {
            return 1;
        }

        // ロック競合解消後の共有更新を確認する。
        if (!check("I454-C Playing motion sharing recovery",
            updateIntegrationServoControl(
                state, watchdog, servo, 25037,
                &sharing, &device, &data) &&
            sharing.tryRead(motion) &&
            motion.valid &&
            motion.targetValid &&
            motion.updateSequence == 4 &&
            motion.elapsedTimeMs == 17 &&
            motion.sampleIndex == 1 &&
            std::abs(motion.targetPosition[0] - 0.85) < 1e-9 &&
            motion.targetPosition[0] == servo.targetPosition[0]))
        {
            return 1;
        }

        // 停止直前の目標位置と共有状態を保存する。
        const ReplayMotionSnapshot lastMotion = motion;

        // 停止時の各管理情報の無効化を確認する。
        if (!check("I456-A Playback state invalidated on stop",
            state.tryRequestStop(1) &&
            !updateIntegrationServoControl(
                state, watchdog, servo, 25038,
                &sharing, &device, &data) &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            state.releasedSession.load() == 1 &&
            sharing.tryRead(motion) &&
            motion.updateSequence == lastMotion.updateSequence &&
            motion.updatedAt == lastMotion.updatedAt &&
            servo.targetPosition[0] == lastMotion.targetPosition[0] &&
            servo.targetPosition[1] == lastMotion.targetPosition[1] &&
            servo.targetPosition[2] == lastMotion.targetPosition[2]))
        {
            return 1;
        }

        // 参照終了確認後に軌道データを解放する。
        if (!state.tryReleaseData())
        {
            return 1;
        }

        data.clear();
        watchdog.stopMonitoring();

        // デバイス位置を変更して停止後の処理を再度呼び出す。
        device.position[0] = 10.0;
        device.position[1] = 20.0;
        device.position[2] = 30.0;

        if (!check("I456-B No playback update after stop",
            !updateIntegrationServoControl(
                state, watchdog, servo, 25050,
                &sharing, &device, &data) &&
            state.progress.load() == ReplayProgress::Stopped &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            servo.playbackStartedAt == 0 &&
            servo.playbackLastAt == 0 &&
            servo.playbackElapsedMs == 0 &&
            !servo.playbackSampleValid &&
            servo.playbackSampleIndex == 0 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            servo.targetPosition[0] == lastMotion.targetPosition[0] &&
            servo.targetPosition[1] == lastMotion.targetPosition[1] &&
            servo.targetPosition[2] == lastMotion.targetPosition[2] &&
            sharing.tryRead(motion) &&
            motion.updateSequence == lastMotion.updateSequence &&
            motion.updatedAt == lastMotion.updatedAt &&
            motion.elapsedTimeMs == lastMotion.elapsedTimeMs &&
            motion.sampleIndex == lastMotion.sampleIndex &&
            motion.targetValid == lastMotion.targetValid &&
            motion.targetPosition[0] == lastMotion.targetPosition[0] &&
            motion.targetPosition[1] == lastMotion.targetPosition[1] &&
            motion.targetPosition[2] == lastMotion.targetPosition[2]))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I4 Playing motion sharing and closed session tests: 5 passed, 0 failed\n");

    // I501：メイン・サーボ間の正常系並行制御試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus mainStatus;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        const uint64_t startedAt = GetTickCount64();

        if (!startIntegrationMainControl(
            state, watchdog, data, startedAt))
        {
            fprintf(stderr, "I501 Startup failed\n");
            return 1;
        }

        // 公開中は既存のデータ準備処理による変更を拒否する。
        const bool modificationRejected =
            !prepareIntegrationTestData(state, data);

        // 試験用のサーボ終了要求。
        std::atomic<bool> abortWorker{ false };

        // 以下の結果はサーボスレッドだけが書き込む。
        // メイン側ではjoin後に読み取る。
        bool guidingObserved = false;
        bool playingObserved = false;
        bool servoFinished = false;

        std::thread worker([&]()
            {
                while (!abortWorker.load())
                {
                    const bool continued =
                        updateIntegrationServoControl(
                            state, watchdog, servo,
                            GetTickCount64(),
                            &sharing, &device, &data);

                    const ReplayProgress progress =
                        state.progress.load();

                    if (progress == ReplayProgress::Guiding)
                    {
                        guidingObserved = true;
                    }

                    if (progress == ReplayProgress::Playing)
                    {
                        playingObserved = true;
                    }

                    if (!continued)
                    {
                        servoFinished = true;
                        break;
                    }

                    Sleep(1);
                }
            });

        // メイン側の監視処理を並行して実行する。
        // 模擬デバイスは開始位置にあり、再生を許可する。
        while (!state.canModifyData() &&
            GetTickCount64() - startedAt < 5000)
        {
            updateIntegrationMainControl(
                state, watchdog, sharing, mainStatus,
                data, GetTickCount64(),
                true, false);

            Sleep(1);
        }

        // 試験期限内に凍結解除できたかを確認する。
        const bool releasedInTime = state.canModifyData();

        // 失敗時も試験用スレッドを終了させる。
        if (!releasedInTime)
        {
            state.tryRequestStop(1);
            abortWorker.store(true);
        }

        worker.join();

        // スレッド終了後にサーボ専用管理情報を確認する。
        if (!check("I501 Concurrent normal playback",
            modificationRejected &&
            guidingObserved &&
            playingObserved &&
            servoFinished &&
            releasedInTime &&
            !state.hasFaultNotification() &&
            !mainStatus.servoTimedOut &&
            !mainStatus.stopRequested &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I5 Concurrent normal tests: 1 passed, 0 failed\n");

    // I502：再生中の停止要求試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus mainStatus;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        const uint64_t startedAt = GetTickCount64();

        // 停止要求を発行する時間を確保するため、
        // 100サンプルの固定試験軌道を使用する。
        if (!startIntegrationMainControl(
            state, watchdog, data, startedAt, 100))
        {
            fprintf(stderr, "I502 Startup failed\n");
            return 1;
        }

        const uint64_t terminalTime = data.back().time_ms;

        const bool testDataValid =
            data.size() == 100 &&
            terminalTime == 990;

        std::atomic<bool> abortWorker{ false };
        std::atomic<bool> playingConfirmed{ false };

        // サーボ側で記録し、join後に確認する。
        bool stopObservedDuringPlaying = false;
        bool stoppedBeforeTerminal = false;
        bool servoFinished = false;

        std::thread worker([&]()
            {
                while (!abortWorker.load())
                {
                    const uint64_t now = GetTickCount64();

                    // 制御処理前の再生状態を記録する。
                    const bool wasPlaying =
                        state.progress.load() ==
                        ReplayProgress::Playing;

                    const bool wasBeforeTerminal =
                        servo.playbackTimeValid &&
                        now >= servo.playbackStartedAt &&
                        now - servo.playbackStartedAt <
                        terminalTime;

                    // Playing状態と有効な再生時刻を確認した後、
                    // メイン側に停止要求の発行を許可する。
                    if (wasPlaying && wasBeforeTerminal)
                    {
                        playingConfirmed.store(true);
                    }

                    const bool continued =
                        updateIntegrationServoControl(
                            state, watchdog, servo, now,
                            &sharing, &device, &data);

                    if (!continued)
                    {
                        // 制御処理中に発行された停止要求も
                        // 観測できるようにする。
                        stopObservedDuringPlaying =
                            wasPlaying &&
                            state.stopSession.load() == 1;

                        stoppedBeforeTerminal =
                            wasPlaying && wasBeforeTerminal;

                        servoFinished = true;
                        break;
                    }

                    Sleep(1);
                }
            });

        bool playingObserved = false;

        // Playingへの遷移後に停止要求を発行する。
        while (!state.canModifyData() &&
            GetTickCount64() - startedAt < 5000)
        {
            if (playingConfirmed.load() &&
                state.progress.load() ==
                ReplayProgress::Playing)
            {
                playingObserved = true;
            }

            updateIntegrationMainControl(
                state, watchdog, sharing, mainStatus,
                data, GetTickCount64(),
                true, playingObserved);

            Sleep(1);
        }

        const bool releasedInTime = state.canModifyData();

        // 試験失敗時の終了処理。
        if (!releasedInTime)
        {
            state.tryRequestStop(1);
            abortWorker.store(true);
        }

        worker.join();

        // 並行試験の失敗原因を調べるため、
        // 各主要判定条件を出力する。
        fprintf(stderr,
            "I502 diagnostics: "
            "data=%d playing=%d requested=%d "
            "observed=%d beforeTerminal=%d "
            "finished=%d released=%d fault=%d "
            "timeout=%d progress=%d\n",
            static_cast<int>(testDataValid),
            static_cast<int>(playingObserved),
            static_cast<int>(mainStatus.stopRequested),
            static_cast<int>(stopObservedDuringPlaying),
            static_cast<int>(stoppedBeforeTerminal),
            static_cast<int>(servoFinished),
            static_cast<int>(releasedInTime),
            static_cast<int>(state.hasFaultNotification()),
            static_cast<int>(mainStatus.servoTimedOut),
            static_cast<int>(state.progress.load()));

        // 正常終了ではなく停止要求によって
        // 再生が終了したことを確認する。
        if (!check("I502 Concurrent stop during playback",
            testDataValid &&
            playingObserved &&
            mainStatus.stopRequested &&
            stopObservedDuringPlaying &&
            stoppedBeforeTerminal &&
            servoFinished &&
            releasedInTime &&
            !state.hasFaultNotification() &&
            !mainStatus.servoTimedOut &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I5 Concurrent stop tests: 1 passed, 0 failed\n");

    // I503：再生中のデバイス異常試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus mainStatus;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        const uint64_t startedAt = GetTickCount64();

        // I502と同じ長時間固定試験軌道を使用する。
        if (!startIntegrationMainControl(
            state, watchdog, data, startedAt, 100))
        {
            fprintf(stderr, "I503 Startup failed\n");
            return 1;
        }

        const uint64_t terminalTime = data.back().time_ms;

        // 試験専用の終了要求と異常発生指示。
        std::atomic<bool> abortWorker{ false };
        std::atomic<bool> injectDeviceError{ false };

        // サーボ側で記録し、join後に確認する。
        bool errorInjectedDuringPlaying = false;
        bool stoppedBeforeTerminal = false;
        bool servoFinished = false;

        std::thread worker([&]()
            {
                while (!abortWorker.load())
                {
                    const uint64_t now = GetTickCount64();

                    const bool wasPlaying =
                        state.progress.load() ==
                        ReplayProgress::Playing;

                    const bool wasBeforeTerminal =
                        servo.playbackTimeValid &&
                        now >= servo.playbackStartedAt &&
                        now - servo.playbackStartedAt <
                        terminalTime;

                    // 模擬デバイスの状態変更は
                    // サーボスレッド自身が行う。
                    if (wasPlaying &&
                        injectDeviceError.load())
                    {
                        device.readSucceeded = false;
                        errorInjectedDuringPlaying = true;
                    }

                    const bool continued =
                        updateIntegrationServoControl(
                            state, watchdog, servo, now,
                            &sharing, &device, &data);

                    if (!continued)
                    {
                        stoppedBeforeTerminal =
                            wasPlaying && wasBeforeTerminal;

                        servoFinished = true;
                        break;
                    }

                    Sleep(1);
                }
            });

        bool playingObserved = false;

        // Playing成立後に異常発生を指示する。
        while (!state.canModifyData() &&
            GetTickCount64() - startedAt < 5000)
        {
            if (state.progress.load() ==
                ReplayProgress::Playing)
            {
                playingObserved = true;
                injectDeviceError.store(true);
            }

            updateIntegrationMainControl(
                state, watchdog, sharing, mainStatus,
                data, GetTickCount64(),
                true, false);

            Sleep(1);
        }

        const bool releasedInTime = state.canModifyData();

        // 試験失敗時の終了処理。
        if (!releasedInTime)
        {
            state.tryRequestStop(1);
            abortWorker.store(true);
        }

        worker.join();

        // 終了後も保持されている異常通知を取得する。
        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        const bool faultDetected =
            state.getFaultNotification(
                faultSession, faultCode);

        // デバイス異常による停止と参照終了を確認する。
        if (!check("I503 Concurrent device fault during playback",
            playingObserved &&
            errorInjectedDuringPlaying &&
            stoppedBeforeTerminal &&
            servoFinished &&
            releasedInTime &&
            faultDetected &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::DeviceError &&
            !mainStatus.servoTimedOut &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I5 Concurrent device fault tests: 1 passed, 0 failed\n");

    // I504：メイン側更新停止試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus mainStatus;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        const uint64_t startedAt = GetTickCount64();

        // 生存監視による停止を確認するため、
        // 100サンプルの固定試験軌道を使用する。
        if (!startIntegrationMainControl(
            state, watchdog, data, startedAt, 100))
        {
            fprintf(stderr, "I504 Startup failed\n");
            return 1;
        }

        const uint64_t terminalTime = data.back().time_ms;

        std::atomic<bool> abortWorker{ false };
        std::atomic<bool> playingConfirmed{ false };

        // サーボ側で記録し、join後に確認する。
        bool stoppedBeforeTerminal = false;
        bool servoFinished = false;

        std::thread worker([&]()
            {
                while (!abortWorker.load())
                {
                    const uint64_t now = GetTickCount64();

                    const bool wasPlaying =
                        state.progress.load() ==
                        ReplayProgress::Playing;

                    const bool wasBeforeTerminal =
                        servo.playbackTimeValid &&
                        now >= servo.playbackStartedAt &&
                        now - servo.playbackStartedAt <
                        terminalTime;

                    // 有効な再生状態をメイン側に通知する。
                    if (wasPlaying && wasBeforeTerminal)
                    {
                        playingConfirmed.store(true);
                    }

                    // メイン側の更新停止中も処理を継続する。
                    const bool continued =
                        updateIntegrationServoControl(
                            state, watchdog, servo, now,
                            &sharing, &device, &data);

                    if (!continued)
                    {
                        stoppedBeforeTerminal =
                            wasPlaying && wasBeforeTerminal;

                        servoFinished = true;
                        break;
                    }

                    Sleep(1);
                }
            });

        bool mainUpdatesPaused = false;
        bool releasedWhilePaused = false;
        bool frozenBeforeRecovery = false;

        // Playing成立後にメイン側制御処理を停止する。
        while (!state.canModifyData() &&
            GetTickCount64() - startedAt < 5000)
        {
            if (!mainUpdatesPaused &&
                playingConfirmed.load() &&
                state.progress.load() ==
                ReplayProgress::Playing)
            {
                mainUpdatesPaused = true;
            }

            if (mainUpdatesPaused)
            {
                // 生存通知を更新せず、参照終了通知だけを監視する。
                if (state.releasedSession.load() == 1)
                {
                    releasedWhilePaused = true;

                    // メイン側の復帰前は凍結が維持される。
                    frozenBeforeRecovery =
                        !state.canModifyData();

                    break;
                }
            }
            else
            {
                updateIntegrationMainControl(
                    state, watchdog, sharing, mainStatus,
                    data, GetTickCount64(),
                    true, false);
            }

            Sleep(1);
        }

        // 参照終了通知後にメイン側制御処理を再開する。
        if (releasedWhilePaused)
        {
            updateIntegrationMainControl(
                state, watchdog, sharing, mainStatus,
                data, GetTickCount64(),
                false, false);
        }

        const bool releasedInTime =
            state.canModifyData() &&
            GetTickCount64() - startedAt < 5000;

        // 試験失敗時の終了処理。
        if (!releasedInTime)
        {
            state.tryRequestStop(1);
            abortWorker.store(true);
        }

        worker.join();

        // 終了後も保持されている異常通知を取得する。
        uint64_t faultSession = 0;
        ReplayFaultCode faultCode = ReplayFaultCode::None;

        const bool faultDetected =
            state.getFaultNotification(
                faultSession, faultCode);

        // メイン側生存監視異常による停止を確認する。
        if (!check("I504 Concurrent main heartbeat loss",
            mainUpdatesPaused &&
            releasedWhilePaused &&
            frozenBeforeRecovery &&
            stoppedBeforeTerminal &&
            servoFinished &&
            releasedInTime &&
            faultDetected &&
            faultSession == 1 &&
            faultCode == ReplayFaultCode::MainHeartbeatLost &&
            !mainStatus.stopRequested &&
            !mainStatus.servoTimedOut &&
            state.stopSession.load() == 0 &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I5 Concurrent main heartbeat tests: 1 passed, 0 failed\n");

    // I505：サーボ側更新停止・隔離・復帰試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus mainStatus;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        const uint64_t startedAt = GetTickCount64();

        if (!startIntegrationMainControl(
            state, watchdog, data, startedAt, 100))
        {
            fprintf(stderr, "I505 Startup failed\n");
            return 1;
        }

        // 公開済み軌道の状態を記録する。
        const auto* originalAddress = data.data();
        const size_t originalSize = data.size();
        const uint64_t terminalTime = data.back().time_ms;
        const double terminalPosition = data.back().position[0];

        std::atomic<bool> abortWorker{ false };
        std::atomic<bool> playingConfirmed{ false };
        std::atomic<bool> pauseServo{ false };
        std::atomic<bool> servoPaused{ false };

        // サーボ側で記録し、join後に確認する。
        bool stoppedAfterRecovery = false;
        bool servoFinished = false;
        bool restartRejected = false;

        std::thread worker([&]()
            {
                bool pauseExperienced = false;

                while (!abortWorker.load())
                {
                    // スレッドを終了せず、
                    // サーボ側制御関数の呼び出しだけを停止する。
                    if (pauseServo.load())
                    {
                        pauseExperienced = true;
                        servoPaused.store(true);
                        Sleep(1);
                        continue;
                    }

                    const uint64_t now = GetTickCount64();

                    const bool wasPlaying =
                        state.progress.load() ==
                        ReplayProgress::Playing;

                    const bool wasBeforeTerminal =
                        servo.playbackTimeValid &&
                        now >= servo.playbackStartedAt &&
                        now - servo.playbackStartedAt <
                        terminalTime;

                    if (wasPlaying && wasBeforeTerminal)
                    {
                        playingConfirmed.store(true);
                    }

                    const bool continued =
                        updateIntegrationServoControl(
                            state, watchdog, servo, now,
                            &sharing, &device, &data);

                    if (!continued)
                    {
                        stoppedAfterRecovery =
                            pauseExperienced &&
                            state.stopSession.load() == 1;

                        // 終了済みセッションが再開されないことを確認する。
                        restartRejected =
                            !updateIntegrationServoControl(
                                state, watchdog, servo,
                                GetTickCount64(),
                                &sharing, &device, &data);

                        servoFinished = true;
                        break;
                    }

                    Sleep(1);
                }
            });

        bool pauseRequested = false;
        bool pauseConfirmed = false;
        bool publishedModificationRejected = false;
        bool quarantineObserved = false;
        bool quarantinedModificationRejected = false;
        bool frozenBeforeRecovery = false;
        bool dataUnchanged = false;

        // サーボ側の更新停止中もメイン側処理を継続する。
        while (!state.canModifyData() &&
            GetTickCount64() - startedAt < 5000)
        {
            if (!pauseRequested &&
                playingConfirmed.load() &&
                state.progress.load() ==
                ReplayProgress::Playing)
            {
                pauseRequested = true;
                pauseServo.store(true);
            }

            // サーボ側が更新停止に入ったことを確認する。
            if (!pauseConfirmed && servoPaused.load())
            {
                pauseConfirmed = true;

                // 公開済み軌道の変更が拒否されることを確認する。
                publishedModificationRejected =
                    state.dataLifetime ==
                    ReplayDataLifetime::Published &&
                    state.releasedSession.load() == 0 &&
                    !prepareIntegrationTestData(state, data);
            }

            updateIntegrationMainControl(
                state, watchdog, sharing, mainStatus,
                data, GetTickCount64(),
                true, false);

            // 停止応答待ち上限到達後の隔離を確認する。
            if (pauseConfirmed &&
                !quarantineObserved &&
                state.dataLifetime ==
                ReplayDataLifetime::Quarantined)
            {
                quarantineObserved = true;

                frozenBeforeRecovery =
                    !state.canModifyData() &&
                    state.releasedSession.load() == 0;

                // 隔離中も軌道の変更を拒否する。
                quarantinedModificationRejected =
                    !prepareIntegrationTestData(state, data);

                // 軌道データが維持されていることを確認する。
                dataUnchanged =
                    data.data() == originalAddress &&
                    data.size() == originalSize &&
                    data.back().time_ms == terminalTime &&
                    data.back().position[0] == terminalPosition;

                // 隔離確認後にサーボ側制御処理を再開する。
                pauseServo.store(false);
            }

            Sleep(1);
        }

        const bool releasedInTime =
            state.canModifyData() &&
            GetTickCount64() - startedAt < 5000;

        // 試験失敗時の終了処理。
        if (!releasedInTime)
        {
            state.tryRequestStop(1);
            abortWorker.store(true);
            pauseServo.store(false);
        }

        worker.join();

        // サーボ側更新停止から隔離・復帰までを確認する。
        if (!check("I505 Concurrent servo heartbeat loss",
            pauseRequested &&
            pauseConfirmed &&
            publishedModificationRejected &&
            mainStatus.servoTimedOut &&
            mainStatus.stopRequested &&
            quarantineObserved &&
            quarantinedModificationRejected &&
            frozenBeforeRecovery &&
            dataUnchanged &&
            stoppedAfterRecovery &&
            servoFinished &&
            restartRejected &&
            releasedInTime &&
            !state.hasFaultNotification() &&
            state.stopSession.load() == 1 &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            state.dataLifetime ==
            ReplayDataLifetime::Unpublished &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I5 Concurrent servo heartbeat tests: 1 passed, 0 failed\n");

    // I506：共有情報の鮮度低下・回復試験。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationMainStatus mainStatus;
        IntegrationServoStatus servo;
        IntegrationDeviceState device;
        std::vector<MotionSample> data;

        const uint64_t startedAt = GetTickCount64();

        if (!startIntegrationMainControl(
            state, watchdog, data, startedAt))
        {
            fprintf(stderr, "I506 Startup failed\n");
            return 1;
        }

        std::atomic<bool> abortWorker{ false };
        std::atomic<bool> suppressSharing{ false };
        std::atomic<bool> sharingSuppressed{ false };

        // サーボ側で記録し、join後に確認する。
        bool guidingObserved = false;
        bool playingObserved = false;
        bool servoFinished = false;

        std::thread worker([&]()
            {
                while (!abortWorker.load())
                {
                    const bool suppressed =
                        suppressSharing.load();

                    // 共有更新だけを停止し、
                    // 生存通知と制御処理は継続する。
                    const bool continued =
                        updateIntegrationServoControl(
                            state, watchdog, servo,
                            GetTickCount64(),
                            suppressed ? nullptr : &sharing,
                            &device, &data);

                    sharingSuppressed.store(suppressed);

                    const auto progress =
                        state.progress.load();

                    if (progress == ReplayProgress::Guiding)
                    {
                        guidingObserved = true;
                    }

                    if (progress == ReplayProgress::Playing)
                    {
                        playingObserved = true;
                    }

                    if (!continued)
                    {
                        servoFinished = true;
                        break;
                    }

                    Sleep(1);
                }
            });

        bool initialMotionObserved = false;
        bool suppressionRequested = false;
        bool suppressionConfirmed = false;
        bool staleMotionObserved = false;
        bool stalePermissionRejected = false;
        bool freshMotionObserved = false;
        bool freshPermissionAccepted = false;

        ReplayMotionSnapshot frozenMotion{};

        while (!state.canModifyData() &&
            GetTickCount64() - startedAt < 5000)
        {
            const uint64_t now = GetTickCount64();

            // 鮮度低下を確認するまでは再生を許可しない。
            updateIntegrationMainControl(
                state, watchdog, sharing, mainStatus,
                data, now, staleMotionObserved, false);

            // Guiding中の有効な共有情報を確認する。
            if (!suppressionRequested &&
                state.progress.load() ==
                ReplayProgress::Guiding &&
                mainStatus.motion.valid &&
                mainStatus.motion.targetValid &&
                mainStatus.motion.updateSequence != 0)
            {
                initialMotionObserved = true;
                suppressionRequested = true;
                suppressSharing.store(true);
            }

            // 共有停止成立後のスナップショットを取得する。
            if (suppressionRequested &&
                !suppressionConfirmed &&
                sharingSuppressed.load())
            {
                if (sharing.tryRead(frozenMotion) &&
                    frozenMotion.valid &&
                    frozenMotion.targetValid &&
                    frozenMotion.updateSequence != 0)
                {
                    suppressionConfirmed = true;
                }
            }

            if (suppressionConfirmed &&
                !staleMotionObserved &&
                mainStatus.motion.updateSequence ==
                frozenMotion.updateSequence &&
                mainStatus.motion.updatedAt ==
                frozenMotion.updatedAt &&
                now >= frozenMotion.updatedAt &&
                now - frozenMotion.updatedAt > 50)
            {
                // 次回のメイン側処理から再生許可操作を行う。
                staleMotionObserved = true;

                Sleep(1);
                continue;
            }

            // 古い共有情報による再生許可が拒否されることを確認する。
            if (staleMotionObserved &&
                !stalePermissionRejected &&
                sharingSuppressed.load())
            {
                if (state.playSession.load() == 0 &&
                    state.progress.load() ==
                    ReplayProgress::Guiding &&
                    mainStatus.motion.updateSequence ==
                    frozenMotion.updateSequence &&
                    mainStatus.motion.updatedAt ==
                    frozenMotion.updatedAt &&
                    !mainStatus.servoTimedOut &&
                    !state.hasFaultNotification())
                {
                    stalePermissionRejected = true;

                    // 拒否確認後に共有更新を再開する。
                    suppressSharing.store(false);
                }
            }

            // 共有更新回復後の新鮮な情報を確認する。
            if (stalePermissionRejected &&
                mainStatus.motion.valid &&
                mainStatus.motion.targetValid &&
                mainStatus.motion.updateSequence >
                frozenMotion.updateSequence &&
                now >= mainStatus.motion.updatedAt &&
                now - mainStatus.motion.updatedAt <= 50)
            {
                freshMotionObserved = true;

                if (state.playSession.load() == 1)
                {
                    freshPermissionAccepted = true;
                }
            }

            Sleep(1);
        }

        const bool releasedInTime =
            state.canModifyData() &&
            GetTickCount64() - startedAt < 5000;

        // 試験失敗時の終了処理。
        if (!releasedInTime)
        {
            state.tryRequestStop(1);
            abortWorker.store(true);
            suppressSharing.store(false);
        }

        worker.join();

        // 鮮度低下による再生拒否と回復後の正常終了を確認する。
        if (!check("I506 Concurrent motion freshness recovery",
            initialMotionObserved &&
            suppressionRequested &&
            suppressionConfirmed &&
            staleMotionObserved &&
            stalePermissionRejected &&
            freshMotionObserved &&
            freshPermissionAccepted &&
            guidingObserved &&
            playingObserved &&
            servoFinished &&
            releasedInTime &&
            !mainStatus.servoTimedOut &&
            !mainStatus.stopRequested &&
            !state.hasFaultNotification() &&
            state.stopSession.load() == 0 &&
            state.progress.load() == ReplayProgress::Stopped &&
            state.releasedSession.load() == 1 &&
            state.dataLifetime ==
            ReplayDataLifetime::Unpublished &&
            servo.trajectory == nullptr &&
            servo.trajectorySession == 0 &&
            servo.closedSession == 1 &&
            !servo.targetValid &&
            !servo.playbackTimeValid &&
            !servo.playbackSampleValid))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I5 Concurrent motion freshness tests: 1 passed, 0 failed\n");

    // 実機接続用構造体の参照先を確認する。
    {
        ReplayStateManagement state;
        ReplayWatchdog watchdog;
        ReplayMotionSharing sharing;
        IntegrationServoStatus servo;
        std::vector<MotionSample> data;

        ReplayDeviceTestContext context{
            state,
            watchdog,
            sharing,
            servo,
            data
        };

        if (!check("I6-CTX Device test context references",
            &context.state == &state &&
            &context.watchdog == &watchdog &&
            &context.sharing == &sharing &&
            &context.servoStatus == &servo &&
            &context.trajectory == &data))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "I6 Context tests: 1 passed, 0 failed\n");

    // P4-1：力覚制御パラメータの妥当性検査。
    {
        // オフライン試験専用の仮想設定値。
        // 実機での安全性を保証する値ではない。
        const GravityWellParameters valid{
            0.1,  // N/mm
            1.0,  // N
            10.0  // N/s
        };

        if (!check("P401 Valid parameters",
            validateGravityWellParameters(valid)))
        {
            return 1;
        }

        if (!check("P402 Unconfigured device parameters",
            !validateGravityWellParameters(
                GRAVITY_WELL_PARAMETERS)))
        {
            return 1;
        }

        // 各項目を個別に未設定とする。
        GravityWellParameters parameters = valid;
        parameters.stiffness_N_mm.reset();

        if (!check("P403-A Missing stiffness",
            !validateGravityWellParameters(parameters)))
        {
            return 1;
        }

        parameters = valid;
        parameters.maxForce_N.reset();

        if (!check("P403-B Missing force limit",
            !validateGravityWellParameters(parameters)))
        {
            return 1;
        }

        parameters = valid;
        parameters.maxForceRate_N_s.reset();

        if (!check("P403-C Missing force rate limit",
            !validateGravityWellParameters(parameters)))
        {
            return 1;
        }

        // 各パラメータについて不正値を個別に検査する。
        const double invalidValues[] = {
            0.0,
            -1.0,
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity()
        };

        for (double value : invalidValues)
        {
            parameters = valid;
            parameters.stiffness_N_mm = value;

            if (!check("P404-A Invalid stiffness",
                !validateGravityWellParameters(parameters)))
            {
                return 1;
            }

            parameters = valid;
            parameters.maxForce_N = value;

            if (!check("P404-B Invalid force limit",
                !validateGravityWellParameters(parameters)))
            {
                return 1;
            }

            parameters = valid;
            parameters.maxForceRate_N_s = value;

            if (!check("P404-C Invalid force rate limit",
                !validateGravityWellParameters(parameters)))
            {
                return 1;
            }
        }
    }

    fprintf(stderr,
        "P4-1 Parameter tests: 20 passed, 0 failed\n");

    // P4-2：ばね力計算と力覚上限制限。
    {
        // オフライン試験専用の仮想設定値。
        const GravityWellParameters parameters{
            0.1, 1.0, 10.0
        };

        constexpr double tolerance = 1.0e-12;

        const double current[3] = { 1.0, 2.0, 3.0 };
        double target[3] = { 1.0, 2.0, 3.0 };
        double force[3] = { 9.0, 9.0, 9.0 };

        // 現在位置と目標位置が一致する場合。
        if (!check("P411 Zero displacement",
            calculateGravityWellForce(
                parameters, current, target, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // X軸正方向への変位。
        target[0] = 6.0;

        if (!check("P412-A Positive single-axis force",
            calculateGravityWellForce(
                parameters, current, target, force) &&
            std::abs(force[0] - 0.5) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // X軸負方向への変位。
        target[0] = -4.0;

        if (!check("P412-B Negative single-axis force",
            calculateGravityWellForce(
                parameters, current, target, force) &&
            std::abs(force[0] + 0.5) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // XYZ各軸に変位がある場合。
        target[0] = 3.0;
        target[1] = -1.0;
        target[2] = 9.0;

        if (!check("P413 Three-axis force",
            calculateGravityWellForce(
                parameters, current, target, force) &&
            std::abs(force[0] - 0.2) <= tolerance &&
            std::abs(force[1] + 0.3) <= tolerance &&
            std::abs(force[2] - 0.6) <= tolerance))
        {
            return 1;
        }

        // 力覚の大きさが上限と一致する場合。
        target[0] = 11.0;
        target[1] = 2.0;
        target[2] = 3.0;

        if (!check("P414 Force at limit",
            calculateGravityWellForce(
                parameters, current, target, force) &&
            std::abs(force[0] - 1.0) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 単一軸方向の力覚が上限を超える場合。
        target[0] = -19.0;

        if (!check("P415 Single-axis force clamping",
            calculateGravityWellForce(
                parameters, current, target, force) &&
            std::abs(force[0] + 1.0) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // XYZ各軸の力覚を方向を維持して縮小する。
        target[0] = 5.0;
        target[1] = -4.0;
        target[2] = 15.0;

        if (!check("P416 Three-axis force clamping",
            calculateGravityWellForce(
                parameters, current, target, force) &&
            std::abs(force[0] - 2.0 / 7.0) <= tolerance &&
            std::abs(force[1] + 3.0 / 7.0) <= tolerance &&
            std::abs(force[2] - 6.0 / 7.0) <= tolerance &&
            std::abs(std::hypot(
                force[0], force[1], force[2]) - 1.0)
            <= tolerance))
        {
            return 1;
        }

        // 実機用の未設定パラメータを拒否する。
        force[0] = force[1] = force[2] = 9.0;

        if (!check("P417-A Unconfigured parameters",
            !calculateGravityWellForce(
                GRAVITY_WELL_PARAMETERS,
                current, target, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 設定済みでも不正な値は拒否する。
        GravityWellParameters invalid = parameters;
        invalid.stiffness_N_mm = -0.1;

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P417-B Invalid stiffness",
            !calculateGravityWellForce(
                invalid, current, target, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 現在位置にNaNが含まれる場合。
        const double invalidCurrent[3] = {
            1.0,
            std::numeric_limits<double>::quiet_NaN(),
            3.0
        };

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P418-A Nonfinite current position",
            !calculateGravityWellForce(
                parameters, invalidCurrent, target, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 目標位置に無限大が含まれる場合。
        target[2] = std::numeric_limits<double>::infinity();

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P418-B Nonfinite target position",
            !calculateGravityWellForce(
                parameters, current, target, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 有限な座標同士の減算によるオーバーフロー。
        const double largest =
            (std::numeric_limits<double>::max)();

        const double distantCurrent[3] = {
            -largest, 0.0, 0.0
        };

        const double distantTarget[3] = {
            largest, 0.0, 0.0
        };

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P419-A Displacement overflow",
            !calculateGravityWellForce(
                parameters,
                distantCurrent, distantTarget, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 有限な変位とばね定数の乗算によるオーバーフロー。
        GravityWellParameters extreme = parameters;
        extreme.stiffness_N_mm = largest;

        const double origin[3] = { 0.0, 0.0, 0.0 };
        const double smallTarget[3] = { 2.0, 0.0, 0.0 };

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P419-B Spring force overflow",
            !calculateGravityWellForce(
                extreme, origin, smallTarget, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 各力覚成分は有限だが、大きさが非有限となる場合。
        const double diagonalTarget[3] = {
            1.0, 1.0, 1.0
        };

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P419-C Force magnitude overflow",
            !calculateGravityWellForce(
                extreme, origin, diagonalTarget, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "P4-2 Force calculation tests: 14 passed, 0 failed\n");

    // P4-3：力覚変化量制限。
    {
        // オフライン試験専用の仮想設定値。
        const GravityWellParameters parameters{
            0.1, 1.0, 10.0
        };

        constexpr double tolerance = 1.0e-12;

        const double previous[3] = { 0.2, 0.0, 0.0 };
        double target[3] = { 0.2, 0.0, 0.0 };
        double force[3] = { 9.0, 9.0, 9.0 };

        // 前回力覚と目標力覚が一致する場合。
        if (!check("P421 Unchanged force",
            limitGravityWellForceRate(
                parameters, previous, target, 0.02, force) &&
            std::abs(force[0] - 0.2) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 変化量が許容変化量未満の場合。
        target[0] = 0.3;

        if (!check("P422 Below change limit",
            limitGravityWellForceRate(
                parameters, previous, target, 0.02, force) &&
            std::abs(force[0] - 0.3) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 変化量が許容変化量と一致する場合。
        target[0] = 0.4;

        if (!check("P423 At change limit",
            limitGravityWellForceRate(
                parameters, previous, target, 0.02, force) &&
            std::abs(force[0] - 0.4) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 変化量が許容変化量を超える場合。
        target[0] = 1.0;

        if (!check("P424 Above change limit",
            limitGravityWellForceRate(
                parameters, previous, target, 0.02, force) &&
            std::abs(force[0] - 0.4) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 三軸方向の変化量を制限する。
        target[0] = 0.4;
        target[1] = -0.3;
        target[2] = 0.6;

        if (!check("P425 Three-axis change",
            limitGravityWellForceRate(
                parameters, previous, target, 0.035, force) &&
            std::abs(force[0] - 0.3) <= tolerance &&
            std::abs(force[1] + 0.15) <= tolerance &&
            std::abs(force[2] - 0.3) <= tolerance))
        {
            return 1;
        }

        // 力覚が減少する場合。
        target[0] = 0.0;
        target[1] = 0.0;
        target[2] = 0.0;

        if (!check("P426 Decreasing force",
            limitGravityWellForceRate(
                parameters, previous, target, 0.01, force) &&
            std::abs(force[0] - 0.1) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 力覚の方向が反転する場合。
        target[0] = -0.8;

        if (!check("P427 Force direction reversal",
            limitGravityWellForceRate(
                parameters, previous, target, 0.03, force) &&
            std::abs(force[0] + 0.1) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 経過時間を長くした場合。
        target[0] = 1.0;

        if (!check("P428 Longer elapsed time",
            limitGravityWellForceRate(
                parameters, previous, target, 0.04, force) &&
            std::abs(force[0] - 0.6) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 経過時間がゼロの場合は前回力覚を維持する。
        if (!check("P429 Zero elapsed time",
            limitGravityWellForceRate(
                parameters, previous, target, 0.0, force) &&
            std::abs(force[0] - 0.2) <= tolerance &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 力覚変化率上限が未設定の場合。
        GravityWellParameters invalid = parameters;
        invalid.maxForceRate_N_s.reset();

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P430 Missing force rate limit",
            !limitGravityWellForceRate(
                invalid, previous, target, 0.02, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 不正な経過時間を拒否する。
        const double invalidTimes[] = {
            -0.01,
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity()
        };

        for (double elapsed : invalidTimes)
        {
            force[0] = force[1] = force[2] = 9.0;

            if (!check("P431 Invalid elapsed time",
                !limitGravityWellForceRate(
                    parameters, previous, target,
                    elapsed, force) &&
                force[0] == 0.0 &&
                force[1] == 0.0 &&
                force[2] == 0.0))
            {
                return 1;
            }
        }

        // 前回力覚にNaNが含まれる場合。
        const double invalidPrevious[3] = {
            std::numeric_limits<double>::quiet_NaN(),
            0.0, 0.0
        };

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P432 Nonfinite previous force",
            !limitGravityWellForceRate(
                parameters, invalidPrevious, target,
                0.02, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 目標力覚に無限大が含まれる場合。
        target[2] = std::numeric_limits<double>::infinity();

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P433 Nonfinite target force",
            !limitGravityWellForceRate(
                parameters, previous, target,
                0.02, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        const double largest =
            (std::numeric_limits<double>::max)();

        const double origin[3] = { 0.0, 0.0, 0.0 };

        // 許容変化量の計算がオーバーフローする場合。
        target[0] = 1.0;
        target[1] = target[2] = 0.0;

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P434 Change limit overflow",
            !limitGravityWellForceRate(
                parameters, previous, target,
                largest, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 力覚差分の計算がオーバーフローする場合。
        const double extremePrevious[3] = {
            -largest, 0.0, 0.0
        };

        const double extremeTarget[3] = {
            largest, 0.0, 0.0
        };

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P435 Force difference overflow",
            !limitGravityWellForceRate(
                parameters, extremePrevious, extremeTarget,
                0.02, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // 差分の各成分は有限だが、大きさが非有限となる場合。
        const double extremeDiagonal[3] = {
            largest, largest, 0.0
        };

        force[0] = force[1] = force[2] = 9.0;

        if (!check("P436 Difference magnitude overflow",
            !limitGravityWellForceRate(
                parameters, origin, extremeDiagonal,
                0.02, force) &&
            force[0] == 0.0 &&
            force[1] == 0.0 &&
            force[2] == 0.0))
        {
            return 1;
        }

        // P4-2の力覚上限制限とP4-3の変化量制限を併用する。
        const double targetPosition[3] = {
            30.0, 40.0, 0.0
        };

        double clampedForce[3] = {};

        if (!check("P437 Combined force and rate limits",
            calculateGravityWellForce(
                parameters, origin, targetPosition,
                clampedForce) &&
            limitGravityWellForceRate(
                parameters, origin, clampedForce,
                0.02, force) &&
            std::abs(clampedForce[0] - 0.6) <= tolerance &&
            std::abs(clampedForce[1] - 0.8) <= tolerance &&
            std::abs(force[0] - 0.12) <= tolerance &&
            std::abs(force[1] - 0.16) <= tolerance &&
            force[2] == 0.0 &&
            std::hypot(force[0], force[1], force[2])
            <= *parameters.maxForce_N + tolerance &&
            std::abs(
                std::hypot(force[0], force[1], force[2])
                - 0.2) <= tolerance))
        {
            return 1;
        }
    }

    fprintf(stderr,
        "P4-3 Force rate limit tests: 19 passed, 0 failed\n");

    return 0;
}

// Touchを初期化する前に安全可動範囲の単体試験を実行し、
// 試験結果を終了コードとして返す。
if (testWorkspace)
{
    return testReplayWorkspace() ? 0 : 1;
}

// Touchを初期化する前に加速度検査の単体試験を実行し、
// 試験結果を終了コードとして返す。
if (testAcceleration)
{
    return testReplayAcceleration() ? 0 : 1;
}

// Touchを初期化する前に速度検査の単体試験を実行し、
// 試験結果を終了コードとして返す。
if (testSpeed)
{
    return testReplaySpeed() ? 0 : 1;
}

// Touchの初期化前に座標・距離検査を実行し、
// 試験結果を終了コードとして返す。
if (testGeometry)
{
    return testReplayGeometry() ? 0 : 1;
}

// Replay音声適合性検査をTouch初期化前に実行する。
// 全試験合格時は終了コード0、失敗時は1を返す。
if (testAudio)
{
    return testReplayAudio() ? 0 : 1;
}

// リサンプリング後の時刻・点数検査を
// Touch初期化前に実行する。
// 全試験合格時は終了コード0、失敗時は1を返す。
if (testResampledTiming)
{
    return testResampledReplayTiming() ? 0 : 1;
}

// RAW時刻・点数検査をTouch初期化前に実行する。
// 全試験合格時は終了コード0、失敗時は1を返す。
if (testRawTiming)
{
    return testRawReplayTiming() ? 0 : 1;
}

// 安全制限値の単体試験をTouch初期化前に実行する。
// 全試験合格時は終了コード0、失敗時は1を返す。
if (testSafetyLimits)
{
    return testReplaySafetyLimits() ? 0 : 1;
}

// Replay準備試験はTouchを初期化せずに実行する。
// 全試験合格時は終了コード0、失敗時は1を返す。
if (testPrepareReplay)
{
    return testPrepareReplayData() ? 0 : 1;
}

// CSV単体試験モードではTouchを初期化せず、
// CSV読み込み処理だけを実行して終了する。
if (testCSV)
{
    // ファイル指定がなければ既定の記録CSVを使用する。
    const char* testFilename =
        (replayFilename != NULL)
        ? replayFilename
        : FNAME_REC;

    testReadMotionCSV(testFilename);

    return RawDataReady ? 0 : 1;
}

// Touchの初期化を行わずに、
// CSV読み込みとリサンプリングを検証する。
if (testResample)
{
    const char* filename =
        replayFilename != NULL
        ? replayFilename
        : FNAME_REC;

    return testResampleCSV(filename) ? 0 : 1;
}

// Touchを初期化せずにCSV書き出しを検証する。
if (testWriteCSV)
{
    const char* filename =
        replayFilename != NULL
        ? replayFilename
        : FNAME_REC;

    return testWriteMotionCSV(filename) ? 0 : 1;
}

// Touchを初期化せずにCSV書き出し関数を単体試験する。
if (testWriteCSVUnit)
{
    return testWriteMotionCSVUnit() ? 0 : 1;
}

// Touchを初期化せずに、
// リサンプリング済みCSVの保存と再読み込みを検証する。
if (testSaveResampledCSV)
{
    // 入力ファイルの指定がなければ既定の記録ファイルを使用する。
    const char* filename =
        replayFilename != NULL
        ? replayFilename
        : FNAME_REC;

    // 試験の成否を終了コードとして返す。
    return testSaveResampledMotionCSV(filename) ? 0 : 1;
}

// Touchを初期化せずに入力ファイル保護を検証する。
if (testInputGuard)
{
    return testCSVInputFileGuard() ? 0 : 1;
}

// Touchを初期化せずにRecord保存処理を検証する。
if (testSaveRecordedCSV)
{
    return testSaveRecordedMotionCSV() ? 0 : 1;
}


// Touchを初期化せずに、
// リサンプリングとCSV保存を実行する。
if (resampleMode)
{
    const bool result = resampleAndSaveMotionCSV(
        replayFilename,
        outputFilename,
        overwrite);

    // 処理結果を選択言語で通知する。
    if (result)
    {
        if (strcmp(Language, "ja") == 0)
        {
            printf("リサンプリング済みCSVを保存しました。\n");
        }
        else
        {
            printf("Resampled CSV saved successfully.\n");
        }

        return 0;
    }

    if (strcmp(Language, "ja") == 0)
    {
        fprintf(stderr,
            "リサンプリングまたはCSV保存に失敗しました。\n");
    }
    else
    {
        fprintf(stderr,
            "Resampling or CSV saving failed.\n");
    }

    return 1;
}

HDErrorInfo error;

/* Initialize the device, must be done before attempting to call any hd
       functions. Passing in HD_DEFAULT_DEVICE causes the default device to be 
       initialized. */
    HHD hHD = hdInitDevice(HD_DEFAULT_DEVICE);

    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error,
            "Failed to initialize haptic device");

        // Record専用モードではキー入力を待たず、
        // 終了コード1で異常終了する。
        if (recordMode)
            return 1;

        // 通常モードでは従来の動作を維持する。
        fprintf(stderr, "\nPress any key to quit.\n");
        getch();
        return -1;
    }


    // 接続デバイスの型番は開発・診断用の情報として扱う。
 // 通常モードでは起動時の読み上げを減らすため表示しない。
 // RnRの起動を示すタイトルは、どちらのモードでも表示する。
    if (strcmp(Language, "ja") == 0) {
        printf("RnR ガイド・記録モーションデモ\n");

        if (VerboseMode) {
            printf("接続されたデバイス: %s\n",
                hdGetString(HD_DEVICE_MODEL_TYPE));
        }
    }
    else {
        printf("Guide and Record motion Demo!\n");

        if (VerboseMode) {
            printf("Found device model: %s.\n",
                hdGetString(HD_DEVICE_MODEL_TYPE));
        }
    }


    if (!initDemo())
    {
        // キャリブレーションに失敗した場合は、
        // 安全のためRnRの動作を開始しない。

        if (strcmp(Language, "ja") == 0) {
            printf("デバイスの初期化に失敗しました。\n");
            printf("RnRを終了します。\n");
        }
        else {
            printf("Device initialization failed.\n");
            printf("RnR will exit.\n");
        }

        // デバイスを解放する
        hdDisableDevice(hHD);

        // Record専用モードの異常終了コードは1に統一する。
        // 通常モードでは従来の終了コードを維持する。
        return recordMode ? 1 : -1;

    }
    // 力覚制御用のサーボコールバックを登録する。
    if (recordMode)
    {
        // スケジューラ起動前に共有状態を初期化する。
        recordSharedState = RecordSharedState{};
        InterlockedExchange(&recordDeviceFailed, 0);

        // 力覚出力を行わないRecord専用コールバックを登録する。
        hGravityWell = hdScheduleAsynchronous(
            recordStateCallback, 0,
            HD_MAX_SCHEDULER_PRIORITY);
    }
    else
    {
        // 通常モードでは従来のコールバックを使用する。
        hGravityWell = hdScheduleAsynchronous(
            guideAndRecordCallback, 0,
            HD_MAX_SCHEDULER_PRIORITY);
    }

    // コールバック登録に失敗した場合は、
    // スケジューラを起動せずデバイスを解放する。
    error = hdGetError();

    if (hGravityWell == HD_INVALID_HANDLE ||
        HD_DEVICE_ERROR(error))
    {
        hduPrintError(stderr, &error,
            "Failed to register scheduler callback");

        if (hGravityWell != HD_INVALID_HANDLE)
        {
            hdUnschedule(hGravityWell);
            hGravityWell = HD_INVALID_HANDLE;
        }

        hdDisableDevice(hHD);
        return 1;
    }

    // Record専用モードでは力覚出力を有効化しない。
    // 通常モードの力覚出力設定は従来どおりとする。
    if (recordMode)
    {
        // Record専用モードでは力覚出力を明示的に無効化する。
        hdDisable(HD_FORCE_OUTPUT);
    }
    else
    {
        // 通常モードでは従来どおり力覚出力を有効化する。
        hdEnable(HD_FORCE_OUTPUT);
    }

    // 力覚出力の設定に失敗した場合は、
    // スケジューラを起動せずに終了する。
    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error,
            "Failed to configure force output.");

        hdUnschedule(hGravityWell);
        hGravityWell = HD_INVALID_HANDLE;
        hdDisableDevice(hHD);

        return 1;
    }

    if (recordMode)
    {
        // 力覚出力が無効になっていることを確認する。
        const HDboolean forceEnabled =
            hdIsEnabled(HD_FORCE_OUTPUT);

        error = hdGetError();

        // 状態取得に失敗した場合も安全側に倒し、
        // スケジューラを起動せずに終了する。
        if (HD_DEVICE_ERROR(error) || forceEnabled)
        {
            if (HD_DEVICE_ERROR(error))
            {
                hduPrintError(stderr, &error,
                    "Failed to check force output state.");
            }

            if (strcmp(Language, "ja") == 0)
            {
                fprintf(stderr,
                    "力覚出力の無効化を確認できませんでした。\n");
            }
            else
            {
                fprintf(stderr,
                    "Force output could not be confirmed disabled.\n");
            }

            hdUnschedule(hGravityWell);
            hGravityWell = HD_INVALID_HANDLE;
            hdDisableDevice(hHD);

            return 1;
        }
    }

    hdStartScheduler();

    /* Check for errors and abort if so. */
    // スケジューラ起動時に異常が発生した場合は、
    // デバイスを解放して異常終了する。
    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error,
            "Failed to start scheduler");

        releaseDeviceResources(hHD);
        return 1;
    }

    // Windowsの音声出力デバイスを初期化する
  // 音声デバイスの初期化失敗は操作に影響するため、
// Verboseの設定にかかわらず、選択言語で通知する。
    if (!InitAudio()) {
        if (strcmp(Language, "ja") == 0) {
            fprintf(stderr, "音声デバイスの初期化に失敗しました。\n");
        }
        else {
            fprintf(stderr, "Failed to initialize audio device.\n");
        }

        // Record専用モードでは音声初期化失敗時に
        // デバイスを解放して異常終了する。
        if (recordMode) {
            releaseDeviceResources(hHD);
            return 1;
        }
    }
    else {
        // 音声初期化の成功情報は診断用としてVerbose時のみ表示する。
        // 初期化失敗や準備失敗は、通常モードでも必ず通知する。
        if (VerboseMode) {
            if (strcmp(Language, "ja") == 0) {
                fprintf(stderr, "音声デバイスの初期化に成功しました。\n");
            }
            else {
                fprintf(stderr, "Audio device initialized successfully.\n");
            }
        }

        // 440Hzの音声データを登録する。
        if (PrepareAudio()) {
            if (VerboseMode) {
                if (strcmp(Language, "ja") == 0) {
                    fprintf(stderr, "音声データの準備に成功しました。\n");
                }
                else {
                    fprintf(stderr, "Audio data prepared successfully.\n");
                }
            }
        }
        else {
            if (strcmp(Language, "ja") == 0) {
                fprintf(stderr, "音声データの準備に失敗しました。\n");
            }
            else {
                fprintf(stderr, "Failed to prepare audio data.\n");
            }

            // Record専用モードでは音声データ準備失敗時に
            // デバイスを解放して異常終了する。
            if (recordMode) {
                releaseDeviceResources(hHD);
                return 1;
            }
        }
    }

    // Record専用モードの実行。
    if (recordMode)
    {
        const RecordResult result = recordMainLoop();

        // Touchの解放処理に失敗した場合は、
        // 正常な記録終了として扱わず、CSV保存も行わない。
        if (!releaseDeviceResources(hHD))
        {
            if (strcmp(Language, "ja") == 0)
            {
                fprintf(stderr, "デバイスの解放処理に失敗しました。\n");
                fprintf(stderr,
                    "記録データを保存せずに終了します。\n");
            }
            else
            {
                fprintf(stderr, "Failed to release device resources.\n");
                fprintf(stderr,
                    "Exiting without saving recorded data.\n");
            }

            return 1;
        }

        // 記録結果に応じて保存処理または終了処理へ進む。
        switch (result)
        {
        case RecordResult::Completed:
            return saveRecordedDataWithRetry(
                outputFilename, overwrite);

        case RecordResult::Cancelled:
            return 0;

        case RecordResult::Failed:
            return 1;
        }

        // 想定外の終了状態は異常終了として扱う。
        return 1;
    }

    // 起動時にはヘルプ全文を表示せず、呼び出し方法だけを案内する。
    // NVDAによる長い読み上げを避け、必要なときだけHキーで確認できるようにする。
    // Verboseモードでもヘルプ全文は自動表示しない。
    if (strcmp(Language, "ja") == 0) {
        printf("操作方法を確認するにはHキーを押してください。\n");
    }
    else {
        printf("Press H for help.\n");
    }

    if (replayFilename != NULL) {
        if (read_resampled_ReplayData(replayFilename) && autoPlay) {
            ReplayDeviceState();
        }
    }

    /* Start the main application loop */
    if (!autoPlay) {
        mainLoop();
    }

    // 通常モード終了時のデバイス解放。
// Touchの解放処理の成否を終了コードに反映する。
    return releaseDeviceResources(hHD) ? 0 : 1;
}


/******************************************************************************
 The main loop of execution.  Detects and interprets keypresses.  Monitors and 
 initiates error recovery if necessary.
******************************************************************************/
void mainLoop()
{
    int keypress;

    HDint previousButtons = 0;
    DeviceStateStruct buttonState = {};

    while (TRUE)
    {
        // Record処理から戻ったら、ボタン状態を更新する。
        // 記録終了時の押下を、新しい開始操作と誤認しないため。
        hdScheduleSynchronous(
            GetDeviceStateCallback,
            &buttonState,
            HD_DEFAULT_SCHEDULER_PRIORITY
        );

        HDint currentButtons = buttonState.buttons;

        // ボタン2の押下瞬間を検出する
        if ((currentButtons & HD_DEVICE_BUTTON_2) &&
            !(previousButtons & HD_DEVICE_BUTTON_2))
        {
            //printf("Button 2 detected.\n");

            if (!StartAudio()) {
                fprintf(stderr, "音声再生の開始に失敗しました。\n");
            }
            else {
                //printf("StartAudio succeeded.\n");
            }
        }


        // ボタン2の解放瞬間を検出する
        if (!(currentButtons & HD_DEVICE_BUTTON_2) &&
            (previousButtons & HD_DEVICE_BUTTON_2))
        {
            StopAudio();
        }


        // 通常モードではRecordを開始しない。
        if ((currentButtons & HD_DEVICE_BUTTON_1) &&
            !(previousButtons & HD_DEVICE_BUTTON_1))
        {
            if (strcmp(Language, "ja") == 0)
            {
                fprintf(stderr,
                    "記録には --record --output を指定してください。\n");
            }
            else
            {
                fprintf(stderr,
                    "Use --record --output to start recording.\n");
            }
        }

        previousButtons = currentButtons;


        // ボタン2が押されていて、音声再生が完了していたら
// 同じ440Hzの音声データを再生する
        if ((currentButtons & HD_DEVICE_BUTTON_2) &&
            IsAudioFinished())
        {
            if (!StartAudio()) {
                fprintf(stderr, "音声の連続再生に失敗しました。\n");
            }
        }

        if (_kbhit())
        {
            keypress = getch();
            keypress = toupper(keypress);
            
            // 各コマンド実行後のヘルプ自動表示を廃止する。
            // NVDAによる繰り返し読み上げを防ぐため、
            // ヘルプ全文はHキーが押された場合にのみ表示する。
            // Record・Replayなどの処理内容は変更しない。
            switch (keypress)
            {
            case 'L': read_resampled_ReplayData(FNAME_REPLAY_RESAMPLE); break;
            case 'G': ReplayDeviceState(); break;
            case 'R':
                if (strcmp(Language, "ja") == 0)
                {
                    fprintf(stderr,
                        "記録には --record --output を指定してください。\n");
                }
                else
                {
                    fprintf(stderr,
                        "Use --record --output to start recording.\n");
                }
            break;
            case 'D': read_RecordData(); break;

            case 'P': PrintDeviceState(FALSE); break;
            case 'C': PrintDeviceState(TRUE); break;
                // 新しいリサンプリング処理が完成するまでは、
                // RAWデータの読み込みだけを行う。
            case 'A': read_raw_ReplayData(); break;
                // 新しいCSV書き出し処理が完成するまでは、
                // 旧固定長配列からの書き出しを禁止する。
            case 'W':
                if (strcmp(Language, "ja") == 0)
                {
                    fprintf(stderr,
                        "現在、CSV書き出し機能は停止中です。\n");
                }
                else
                {
                    fprintf(stderr,
                        "CSV export is temporarily disabled.\n");
                }
                break;


                // ヘルプは利用者が明示的に要求した場合だけ表示する。
            case 'H': PrintHelp(); break;
            case 'Q': return;

                // 未定義キーではヘルプを自動表示しない。
            default: break;
            }
        }

        /* Check if the scheduled callback has stopped running */
        if (!hdWaitForCompletion(hGravityWell, HD_WAIT_CHECK_STATUS))
        {
            fprintf(stderr, "\nThe main scheduler callback has exited\n");
            fprintf(stderr, "\nPress any key to quit.\n");
            getch();
            return;
        }
    }
}

/*******************************************************************************
 Servo callback.  
 Called every servo loop tick.  Simulates a gravity well, which sucks the device 
 towards its center whenever the device is within a certain range.
*******************************************************************************/
HDCallbackCode HDCALLBACK guideAndRecordCallback(void *data)
{
    const HDdouble kStiffness = 0.15; /* N/mm */ //magnitude of gravity. default is 0.075
    const HDdouble kStylusTorqueConstant = 500; /* torque spring constant (mN.m/radian)*/
    const HDdouble kJointTorqueConstant = 1000; /* torque spring constant (mN.m/radian)*/
 
    const HDdouble kForceInfluence = 100; /* mm */
    const HDdouble kTorqueInfluence = 3.14; /* radians */

    /* This is the position of the gravity well in cartesian
       (i.e. x,y,z) space. */
    //static const hduVector3Dd wellPos(0,0,0);
    static const hduVector3Dd stylusVirtualFulcrum(0.0, 0.0, 0.0); // In radians
    static const hduVector3Dd jointVirtualFulcrum(0.0, 0.0, 0.0); // In radians
    
    HDErrorInfo error;
    hduVector3Dd position;

    hduVector3Dd force;
    hduVector3Dd positionTwell;
    hduVector3Dd gimbalAngles;
    hduVector3Dd gimbalTorque;
    hduVector3Dd gimbalAngleOfTwist;
    hduVector3Dd jointAngles;
    hduVector3Dd jointTorque;
    hduVector3Dd jointAngleOfTwist;

    HHD hHD = hdGetCurrentDevice();

    /* Begin haptics frame.  ( In general, all state-related haptics calls
       should be made within a frame. ) */
    hdBeginFrame(hHD);

    /* Get the current position of the device. */
    hdGetDoublev(HD_CURRENT_POSITION, position);
    hdGetDoublev(HD_CURRENT_GIMBAL_ANGLES,gimbalAngles );
    hdGetDoublev(HD_CURRENT_JOINT_ANGLES,jointAngles );

    memset(force, 0, sizeof(hduVector3Dd));
    

    /* >  positionTwell = wellPos-position  < 
       Create a vector from the device position towards the gravity 
       well's center. */
    hduVecSubtract(positionTwell, wellPos, position);
    
    
    /* If the device position is within some distance of the gravity well's 
       center, apply a spring force towards gravity well's center.  The force
       calculation differs from a traditional gravitational body in that the
       closer the device is to the center, the less force the well exerts;
       the device behaves as if a spring were connected between itself and
       the well's center. */
    if (hduVecMagnitude(positionTwell) < kForceInfluence)
    {
        /* >  F = k * x  < 
           F: Force in Newtons (N)
           k: Stiffness of the well (N/mm)
           x: Vector from the device endpoint position to the center 
           of the well. */
        hduVecScale(force, positionTwell, kStiffness);
    }
       

    /* Send the forces & torques to the device. */
    /*Switch back between sending forces & torques 
    to the base motors */
    if (!ReplayMode) {
        force[0] = force[1] = force[2] = 0;
    }
    hdSetDoublev(HD_CURRENT_FORCE, force);
    
    
//    printf("%f\t%f\t%f\n\n", jointTorque[0], jointTorque[1], jointTorque[2]);
    /* End haptics frame. */
    hdEndFrame(hHD);

    /* Check for errors and abort the callback if a scheduler error
       is detected. */
    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error, 
                      "Error detected while rendering gravity well\n");
        
        if (hduIsSchedulerError(&error))
        {
            return HD_CALLBACK_DONE;
        }
    }

    /* Signify that the callback should continue running, i.e. that
       it will be called again the next scheduler tick. */
    return HD_CALLBACK_CONTINUE;
}

bool initDemo(void)
{
    HDErrorInfo error;
    int calibrationStyle = 0;

    // 現在のキャリブレーション状態を取得する。
    HDenum calibrationStatus = hdCheckCalibration();

    // 状態取得に失敗した場合は初期化を中止する。
    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error,
            "Failed to check calibration status.");
        return false;
    }

    // Touchが対応しているキャリブレーション方式を取得する。
    hdGetIntegerv(HD_CALIBRATION_STYLE, &calibrationStyle);

    // 取得に失敗した場合はキャリブレーションを実行しない。
    if (HD_DEVICE_ERROR(error = hdGetError()))
    {
        hduPrintError(stderr, &error,
            "Failed to get calibration style.");
        return false;
    }

    // 対応するキャリブレーション方式は診断用情報として扱う。
    // 通常モードでは表示せず、NVDAによる不要な読み上げを抑える。
    // 方式の取得とキャリブレーション処理自体は変更しない。
    if (VerboseMode) {
        printf("Calibration styles:\n");

        if (calibrationStyle & HD_CALIBRATION_AUTO) {
            printf("  AUTO\n");
        }

        if (calibrationStyle & HD_CALIBRATION_INKWELL) {
            printf("  INKWELL\n");
        }

        if (calibrationStyle & HD_CALIBRATION_ENCODER_RESET) {
            printf("  ENCODER_RESET\n");
        }
    }


    // キャリブレーション状態の詳細は診断用情報として扱う。
   // 通常モードでは状態コードを表示せず、必要な操作案内だけを残す。
   // 未知の状態も診断時に確認できるよう、Verboseでは表示する。
    if (VerboseMode) {
        switch (calibrationStatus)
        {
        case HD_CALIBRATION_OK:
            printf("Calibration status: OK\n");
            break;

        case HD_CALIBRATION_NEEDS_UPDATE:
            printf("Calibration status: NEEDS_UPDATE\n");
            break;

        case HD_CALIBRATION_NEEDS_MANUAL_INPUT:
            printf("Calibration status: NEEDS_MANUAL_INPUT\n");
            break;

        default:
            printf("Calibration status: UNKNOWN (%d)\n",
                calibrationStatus);
            break;
        }
    }

    // 現在のキャリブレーション状態を確認
    //HDenum calibrationStatus = hdCheckCalibration();

    // キャリブレーション済みなら、そのまま終了する
    if (calibrationStatus == HD_CALIBRATION_OK) {
        if (strcmp(Language, "ja") == 0) {
            printf("キャリブレーション済みです。\n");
        }
        else {
            printf("Device is already calibrated.\n");
        }

        return true;
    }

    // 以下は既存の処理をそのまま残す
    if (strcmp(Language, "ja") == 0) {
        printf("キャリブレーションを行います。\n");
    }
    else {
        printf("Calibration\n");
    }

    if (calibrationStyle & HD_CALIBRATION_INKWELL)
    {
        // INKWELL方式では、スタイラスをインクウェルに戻して
        // キャリブレーションが完了するのを待つ。

        if (strcmp(Language, "ja") == 0) {
            printf("キャリブレーションが必要です。\n");
            printf("スタイラスをインクウェルにカチッとはめ込んでください。\n");
            printf("完了するまでお待ちください。\n");
        }
        else {
            printf("Calibration is required.\n");
            printf("Place the stylus firmly into the inkwell until it clicks into place.\n");
            printf("Please wait for calibration to complete.\n");
        }

        // 最大30秒間、キャリブレーション状態を確認する。
        for (int i = 0; i < 300; i++)
        {
            calibrationStatus = hdCheckCalibration();

            // 待機中にデバイス異常が発生した場合は、
            // キャリブレーションを直ちに中止する。
            if (HD_DEVICE_ERROR(error = hdGetError()))
            {
                hduPrintError(stderr, &error,
                    "Calibration check failed.");
                return false;
            }

            if (calibrationStatus == HD_CALIBRATION_OK)
            {
                if (strcmp(Language, "ja") == 0) {
                    printf("キャリブレーションが完了しました。\n");
                }
                else {
                    printf("Calibration complete.\n");
                }

                return true;
            }

            // 100ミリ秒待ってから再確認する。
            Sleep(100);
        }

        // 30秒経過しても完了しなかった場合
        if (strcmp(Language, "ja") == 0) {
            printf("キャリブレーションが完了しませんでした。\n");
        }
        else {
            printf("Calibration did not complete.\n");
        }

        return false;
    }

    if (calibrationStyle & HD_CALIBRATION_ENCODER_RESET )
    {
        if (strcmp(Language, "ja") == 0) {
            printf("デバイスをリセット位置に置いてください。\n");
            printf("準備ができたら、何かキーを押してください。\n");
        }
        else {
            printf("Please prepare for starting the demo by \n");
            printf("placing the device at its reset position.\n\n");
            printf("Press any key to continue...\n");
        }

        getch();

        // ENCODER_RESET方式を明示して実行する。
        hdUpdateCalibration(HD_CALIBRATION_ENCODER_RESET);

        // キャリブレーション更新時のエラーを確認する。
        if (HD_DEVICE_ERROR(error = hdGetError()))
        {
            hduPrintError(stderr, &error,
                "Calibration update failed.");
            return false;
        }

        calibrationStatus = hdCheckCalibration();

        // 状態取得時のエラーを確認する。
        if (HD_DEVICE_ERROR(error = hdGetError()))
        {
            hduPrintError(stderr, &error,
                "Calibration check failed.");
            return false;
        }

        if (calibrationStatus == HD_CALIBRATION_OK)
        {
            if (strcmp(Language, "ja") == 0) {
                printf("キャリブレーションが完了しました。\n\n");
            }
            else {
                printf("Calibration complete.\n\n");
            }
            return 1;
        }
    }

    // キャリブレーションの成功を確認できなかった場合は、
    // 安全のため初期化失敗として扱う。
    return false;
}
/*****************************************************************************/
