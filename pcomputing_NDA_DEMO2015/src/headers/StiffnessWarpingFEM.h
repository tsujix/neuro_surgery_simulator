/*
 * FEM.h
 *
 *  Created on: 2012/07/04
 *      Author: tsujita
 */

#ifndef STIFFNESSWARPINGFEM_H_
#define STIFFNESSWARPINGFEM_H_


// Paradiso ソルバを使う場合
#ifdef INTEL_PARADISO
#include <boost/numeric/ublas/matrix.hpp>
#include <boost/numeric/ublas/io.hpp>
#endif

#include <list>
#include <queue>
#include <pthread.h>
#include "DeformableModel.h"
#include "FEM.h"
#include "ope.h"
#include "define.h"

class StiffnessWarpingFEM:public FEM
{
public:

	// クリックに関する変数
	Eigen::VectorXi holdNode;	// ホールドノードの番号リスト（サイズ ホールドノード数 ）
	t_Vector3_f posClick;	// クリック時のマウスポインタ位置
	t_VectorX_f uClick;		// クリック時のホールドノードの変位ベクトル（サイズ ホールドノード数 x 3）

	StiffnessWarpingFEM(const char*);
	StiffnessWarpingFEM(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz, const char* dummy);
	~StiffnessWarpingFEM();
	/**
	 * @brief 回転行列を更新する
	 */
	void UpdateRotAndK(bool movingAverage);
	/**
	 * @brief 境界条件を設定する。
	 */
	void UcontactDisplacement(const t_Vector3_f& disp);
	/**
	 * @brief マウスクリックにより境界条件を設定する。
	 */
	void UcontactDisplacement(bool mouseState, const t_Vector3_f& mousePos);
	/**
	 * @brief 剛性方程式を解く
	 */
	int	UfreeDisplacement();
	/**
	 * @brief 動的FEMを解く
	 */
	int	UfreeDispDynamic(t_f dt);
	/**
	 * @brief 主応力計算
	 */
	void CalcPrincipalStress();
	/**
	 * @brief 接触力を求める
	 */
	void ContactForce(t_Vector3_f& force);

	/**
	 * @brief 要素削除 FEMクラスと異なり剛性マトリクスの修正をしない（UpdateRotAndKで修正する）
	 */
	int RemoveElement();
	/**
	 * @brief クリックによりノードをホールドする
	 */
	void selectHoldNodes(const t_Vector3_f& clickPos, t_f gripRad);



//private:
	Eigen::Matrix<t_f,12,12>* Re;	///< 要素回転行列
	t_VectorX_f x_free;			///< 自由ノードの変形位置
	t_VectorX_f x_contact;		///< 接触ノードの変形位置
	t_VectorX_f x_contact_buf;		///< 接触ノードの変形位置
	t_VectorX_f f0;			///< 外力オフセット
	t_VectorX_f f0_free;		///< 外力オフセット
	t_VectorX_f f0_contact;		///< 外力オフセット
};



#endif /* STIFFNESSWARPINGFEM_H_ */



