/*
 * CollisionDetection.h
 *
 *  Created on: 2013/07/03
 *      Author: sase
 */

#ifndef COLLISIONDETECTION_H_
#define COLLISIONDETECTION_H_

#include "FEM.h"
#include "Knife.h"
#include <Eigen/Dense>
#include <pthread.h>
#include "define.h"

/**
 * @brief FEMとKnifeの接触判定用クラス
 *
 * クラスにした理由：接触判定のために余計な変数をFEMクラスに追加したくなかったから。
 *
 */
class CollisionDetection{
public:
	pthread_mutex_t mutex;			///< 同期mutex
	FEM*	fem;						///< 対象のFEMオブジェクト
	Knife*	knife;						///< 対象のKnifeオブジェクト
	t_MatrixX_i	lineSeg;		///< FEMオブジェクトの表面メッシュのうちの線分リストで、節点番号を格納 サイズ 線分数 x 2
	t_MatrixX_f	disp;			///< 各線分に対応する食い込みベクトル サイズ 線分数 x 3
	Eigen::VectorXi	collideFlag;	///< 線分の接触(1) or 非接触フラグ(0)

	/**
	 * @brief コピーコンストラクタ
	 * @param cd コピー元のCollisionDetectionオブジェクト
	 */
	CollisionDetection(const CollisionDetection& cd);

	/**
	 * @brief コンストラクタ
	 * @param target_fem 対象のFEMオブジェクト
	 * @param target_knife 対象のKnifeオブジェクト
	 */
	CollisionDetection(FEM* target_fem, Knife* target_knife);

	/**
	 * @brief デストラクタ
	 */
	~CollisionDetection();
	/**
	 * @brief 接触判定の実行
	 *
	 * 接触判定を実行し、dispとcollideFlagを更新する
	 */
	void detect();
	/**
	 * @brief 強制変位の入力
	 *
	 * dispをfemの境界条件に反映させる
	 * FEMクラスのUcontactDisplacementの前に実行する
	 * ContactNodeListを更新する
	 */
	void displacement();
	/**
	 * @brief 形状情報のアップデート
	 *
	 * 四面体要素が削除されたあとに必ず呼び出す
	 *
	 */
	void update();
	/**
	 * @brief lineSegのゲッタ
	 */
	t_MatrixX_i &	getLineSeg();
	/**
	 * @brief collideFlagのゲッタ
	 */
	Eigen::VectorXi&	getCollideFlag();
};


#endif /* COLLISIONDETECTION_H_ */
