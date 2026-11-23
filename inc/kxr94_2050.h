/****************************************************************************************************
 * @file    kxr94_2050.h
 * @brief   加速度センサの「KXR94-2050」制御用デバイスドライバ
 * @details 外部公開するAPI、型定義、マクロを定義する。
 *
 * @author  井上　正一
 * @date    2026/11/22     新規作成
 ****************************************************************************************************/
#ifndef __KXR94_2050_H__
#define __KXR94_2050_H__

/****************************************************************************************************
 * Public include
 ****************************************************************************************************/
#include "stdint.h"

/****************************************************************************************************
 * Public define
 ****************************************************************************************************/

/** センサの軸数 */
#define KXR94_AXIS_MAX      3

/****************************************************************************************************
 * Public typedef
 ****************************************************************************************************/

/**
 * 構造体の型定義
 */
typedef struct kxr94_instance  kxr94_instance_t;
typedef struct kxr94_config    kxr94_config_t;
typedef struct kxr94_interface kxr94_interface_t;


/** エラーコード（API） */
typedef enum
{
    KXR94_OK = 0,

    KXR94_ERROR_INVALID_INSTANCE,
    KXR94_ERROR_INVALID_ARGUMENT,
    KXR94_ERROR_INTERFACE_NOT_SET,
    KXR94_ERROR_INTERFACE_FAIL,
    KXR94_CODE_MAX
} kxr94_code_t;


/** エラーコード（外部インターフェース） */
typedef enum
{
    KXR94_IF_OK = 0,
    KXR94_IF_ERROR,
    KXR94_IF_CODE_MAX
} kxr94_if_code_t;

/**
 * 外部インターフェース
 */
struct kxr94_interface
{
    kxr94_if_code_t (* read)(int32_t value[KXR94_AXIS_MAX]);
};

/**
 * 設定パラメータ
 * 加速度センサの初期化時に使用するデータを定義しています。
 * 設定パラメータは、インスタンスにコピーされます。
 * コピー完了後、本データは破棄しても問題ありません。
 */
struct kxr94_config
{
    /** 環境依存（HW）のパラメータ */
    uint32_t vdd_mv;                    /* 電源電圧 */
    uint32_t ad_reference_mv;           /* ADの基準電圧 */
    uint16_t ad_resolution;             /* ADの分解能 */

    /** 加速度[mg]の初期値 */
    int16_t accele_reference_mg[KXR94_AXIS_MAX];

    /** 外部インターフェース */
    kxr94_interface_t interface;
};

/**
 * インスタンス用構造体
 * 加速度センサの制御・算出に必要なデータを定義しています。
 * 
 * API利用時は本データの生存を保証してください。
 * また、本データに対する直接操作は禁止しています。
 * 直接操作を行った場合の動作は保証できません。
 */
struct kxr94_instance
{
    /** 環境依存（HW）のパラメータ */
    uint32_t vdd_mv;                    /* 電源電圧 */
    uint32_t ad_reference_mv;           /* ADの基準電圧 */
    uint16_t ad_resolution;             /* ADの分解能 */

    /** 電源電圧に依存するパラメータ */
    uint16_t sensitivity_mv_g;          /* センサ感度[mv/g] */
    uint16_t offset_mv;                 /* オフセット電圧[mv] */

    /** 加速度の算出に関するパラメータ */
    uint16_t accele_reference_mv[KXR94_AXIS_MAX];    /* 基準とする電圧[mv] */
    int16_t  accele_error_mv[KXR94_AXIS_MAX];        /* 校正の誤差電圧[mv] */

    /** 外部インターフェース */
    kxr94_interface_t interface;
};


/****************************************************************************************************
 * Public Variables
 ****************************************************************************************************/

/****************************************************************************************************
 * Public Functions
 ****************************************************************************************************/

/**
 * 初期化処理
 * メモリの初期化と各パラメータの算出・設定を行います。
 * @param ins インスタンスのポインタ
 * @param cfg 設定データのポインタ
 * @return 処理結果
 */
kxr94_code_t kxr94_init(kxr94_instance_t * ins, const kxr94_config_t * cfg);

/**
 * 初期化解除
 * @param ins インスタンスのポインタ
 * @return 処理結果
 */
kxr94_code_t kxr94_deinit(kxr94_instance_t * ins);

/**
 * キャリブレーション処理
 * 各軸のキャリブレーション（校正）を行います。
 * センサは静止状態、かつ、基準とする姿勢である必要があります。
 * @param ins インスタンスのポインタ
 * @return 処理結果
 */
kxr94_code_t kxr94_calibration(kxr94_instance_t * ins);

/**
 * 加速度取得
 * 各軸の入力電圧を測定し、加速度[mg]の算出を行います。
 * @param ins インスタンスのポインタ
 * @param accel 加速度[mg]を格納する配列
 * @return 処理結果
 */
kxr94_code_t kxr94_get_acceleration(kxr94_instance_t * ins, int32_t accel[KXR94_AXIS_MAX]);

#endif  /* __KXR94_2050_H__ */