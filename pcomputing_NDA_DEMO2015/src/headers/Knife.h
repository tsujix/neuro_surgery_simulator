/*
 * Knife.h
 *
 *  Created on: 2013/07/02
 *      Author: sase
 */

#ifndef KNIFE_H_
#define KNIFE_H_

#include "Rigid.h"
#include "define.h"

/**
 * @brief メスクラス
 *
 * メスによる切断を行うためのクラス。FEMクラスのColisionDetectionメソッドの引数に与えて使う。
 */
class Knife : public Rigid{
public:
	t_Vector3_f	InitPtip;	///< 刃先の位置ベクトルPtipの初期値
	t_Vector3_f	InitPbase;	///< 刃元の位置ベクトルPbaseの初期値
	t_Vector3_f	InitVcut;	///< 切断方向ベクトルVcutの初期値
	t_Vector3_f	InitNray;	///< 切断平面の法線ベクトルNrayの初期値
	t_Vector3_f	Ptip;		///< 刃先の位置ベクトルPtip
	t_Vector3_f	Pbase;		///< 刃元の位置ベクトルPbase
	t_Vector3_f	Vcut;		///< 切断方向ベクトルVcut
	t_Vector3_f	Nray;	///< 切断平面の法線ベクトルNrayの初期値

	/**
	 * @brief コンストラクタ
	 * @param filepath mshファイルのパス
	 * @param TransW 初期化時の平行移動(デフォルトでは平行移動なし)
	 * @param RotW 初期化時の回転（デフォルトでは回転なし）
	 * @param Tip 刃先の位置
	 * @param Base 刃元の位置
	 * @param CutDirection 切断方向
	 */
	Knife(const char* filepath,
			const t_Vector3_f& TransW=t_Vector3_f(0,0,0),
			const t_Quaternion_f& RotW=t_Quaternion_f(1,0,0,0),
			const t_Vector3_f Tip=t_Vector3_f(0,0,0),
			const t_Vector3_f Base=t_Vector3_f(0,0,0),
			const t_Vector3_f CutDirection=t_Vector3_f(1,0,0));
	/**
	 * @brief デストラクタ
	 */
	~Knife();

	/**
	 * @brief 位置の更新
	 * @param Tranlation 平行移動ベクトル
	 * @param Rotation 回転クオータニオン
	 */
	void CalcPos(const t_Vector3_f& Translation, const t_Quaternion_f Rotation);

};


#endif /* KNIFE_H_ */
