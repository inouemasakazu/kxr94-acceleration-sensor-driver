/****************************************************************************************************
 * @file    kxr94_2050.c
 * @brief   加速度センサの「KXR94-2050」制御用デバイスドライバ
 * @details 機能の詳細を記載する。
 *
 * @author  井上　正一
 * @date    2026/11/22     新規作成
 ****************************************************************************************************/

/****************************************************************************************************
 * Private include
 ****************************************************************************************************/
#include "../inc/kxr94_2050.h"

#include <stddef.h>
#include <string.h>

/****************************************************************************************************
 * Private define
 ****************************************************************************************************/

/****************************************************************************************************
 * Private typedef
 ****************************************************************************************************/

/****************************************************************************************************
 * Private Global Variables
 ****************************************************************************************************/

/****************************************************************************************************
 * Private Prototype Declaration
 ****************************************************************************************************/

/**
 * 初期化処理
 * インスタンスの初期化、引数として渡された設定パラメータのコピー、及び加速度演算用パラメータの算出を行います。
 * 設定パラメータはインスタンスにコピーしているので、
 * 初期化完了後はコピー元の実態は破棄してもインスタンスに影響はありません。
 * @param ins インスタンスのポインタ
 * @param cfg 設定データのポインタ
 * @return 処理結果
 */
kxr94_code_t kxr94_init(kxr94_instance_t * ins, const kxr94_config_t * cfg)
{
    if (NULL == ins)
        /* インスタンス不正 */
        return KXR94_ERROR_INVALID_INSTANCE;

    if (NULL == cfg)
        /* 引数異常 */
        return KXR94_ERROR_INVALID_ARGUMENT;

    int32_t reference_mv = 0;

    /* メモリ初期化（0クリア） */
    memset(ins, 0, sizeof(*ins));

    /* 設定データをコピー */
    ins->vdd_mv          = cfg->vdd_mv;
    ins->ad_reference_mv = cfg->ad_reference_mv;
    ins->ad_resolution   = cfg->ad_resolution;
    ins->interface       = cfg->interface;

    /* 電源電圧に依存するパラメータの算出（基準値） */
    ins->sensitivity_mv_g = ins->vdd_mv / 5;        /* 1[g]あたりの感度（出力振幅） */
    ins->offset_mv        = ins->vdd_mv / 2;        /* 0[g]時のオフセット電圧 */

    /* 各軸が基準とする加速度の算出・設定 */
    for (size_t i = 0; i < KXR94_AXIS_MAX; i++)
    {
        if ((-2000 <= cfg->accele_reference_mg[i]) && (cfg->accele_reference_mg[i] <= 2000))
        {
            /* 設定パラメータから算出 */
            /* 加速度の単位を変換（[mg]→[mV]） */
            reference_mv = cfg->accele_reference_mg[i] * ins->sensitivity_mv_g;
            reference_mv = reference_mv / 1000;
            reference_mv = reference_mv + ins->offset_mv;
        }
        else
        {
            /* 設定パラメータが範囲外 */
            /* 電源電圧から算出した0[g]時のオフセット電圧を使用する */
            reference_mv = ins->offset_mv;
        }

        /* 基準の加速度[mV]として設定 */
        ins->accele_reference_mv[i] = reference_mv;
    }

    return KXR94_OK;
}

/**
 * 初期化解除
 * インスタンスが保持しているデータ・パラメータの削除を行います。
 * @param ins インスタンスのポインタ
 * @return 処理結果
 */
kxr94_code_t kxr94_deinit(kxr94_instance_t * ins)
{
    if (NULL == ins)
        /* インスタンス不正 */
        return KXR94_ERROR_INVALID_INSTANCE;

    /* メモリ初期化（0クリア） */
    memset(ins, 0, sizeof(*ins));

    return KXR94_OK;
}

/**
 * キャリブレーション処理
 * 公称値と、実測値のずれを補正するため、キャリブレーション（校正）を行います。
 * @param ins インスタンスのポインタ
 * @return 処理結果
 * @note
 * キャリブレーション実施時は、センサ本体が静止している状態で行う必要があります。
 */
kxr94_code_t kxr94_calibration(kxr94_instance_t * ins)
{
    if (NULL == ins)
        /* インスタンス不正 */
        return KXR94_ERROR_INVALID_INSTANCE;

    int32_t data[KXR94_AXIS_MAX] = {0};
    uint32_t vout = 0;

    if (KXR94_IF_ERROR == ins->interface.read(data))
        /* インタフェースの処理失敗 */
        return KXR94_ERROR_INTERFACE_FAIL;

    for (size_t i = 0; i < KXR94_AXIS_MAX; i++)
    {
        /* AD値を電圧に変換 */
        /* 電圧値[mV] = AD値 * AD回路の基準電圧 / ADの分解能 */
        vout = (data[i] * ins->ad_reference_mv) >> ins->ad_resolution;

        /* センサの実測値から公正を行う */
        ins->accele_error_mv[i]      = vout - ins->accele_reference_mv[i];
        ins->accele_reference_mv[i] += ins->accele_error_mv[i];
    }

    return KXR94_OK;
}

/**
 * 加速度取得
 * センサの入力電圧を外部インターフェースより取得し、加速度に変換を行います。
 * 加速度は[mg]単位に変換を行った、3軸の加速度が取得できます。
 * @param ins インスタンスのポインタ
 * @param accel 加速度[mg]を格納する配列
 * @return 処理結果
 */
kxr94_code_t kxr94_get_acceleration(kxr94_instance_t * ins, int32_t accel[KXR94_AXIS_MAX])
{
    if (NULL == ins)
        /* インスタンス不正 */
        return KXR94_ERROR_INVALID_INSTANCE;

    if (NULL == ins->interface.read)
        /* インターフェース未設定 */
        return KXR94_ERROR_INTERFACE_NOT_SET;

    int32_t data[KXR94_AXIS_MAX] = {0};
    uint32_t vout = 0;

    if (KXR94_IF_ERROR == ins->interface.read(data))
        /* インタフェースの処理失敗 */
        return KXR94_ERROR_INTERFACE_FAIL;

    for (size_t i = 0; i < KXR94_AXIS_MAX; i++)
    {
        /* AD値を電圧に変換 */
        /* 電圧値[mV] = AD値 * AD回路の基準電圧 / ADの分解能 */
        vout = (data[i] * ins->ad_reference_mv) >> ins->ad_resolution;

        /* 電圧から加速度[mg]を算出 */
        /* 加速度[mg] = (電圧値[mV] - 基準電圧[mV]) / センサ感度[mv/g] */
        /* （1000は単位調整（[g]→[mg]）のため乗算） */
        accel[i] = ((vout - ins->accele_reference_mv[i]) * 1000);
        accel[i] = accel[i] / ins->sensitivity_mv_g;
    }

    return KXR94_OK;
}

/*** End of file ***/