/*
 * NewmarkBetaSWFEM.h
 *
 *  Created on: 2013/09/26
 *      Author: sase
 */

#ifndef NEWMARKBETASWFEM_H_
#define NEWMARKBETASWFEM_H_


//#define INTEL_PARADISO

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
#include "StiffnessWarpingFEM.h"
#include "ope.h"
#include "define.h"

class NewmarkBetaSWFEM: public StiffnessWarpingFEM
{
public:
	NewmarkBetaSWFEM(const char*);
	NewmarkBetaSWFEM(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz, const char* dummy);
	~NewmarkBetaSWFEM();
	/**
	 * @brief 境界条件を設定する。回転行列も計算する
	 */
	void UcontactDisplacement(const Vector3d& disp);	/**
	 * @brief 動的FEMを解く
	 */
	int	UfreeDispDynamic(t_f dt);

private:
	t_f nBeta;	///< Newmark-Beta法のベータ
	t_f nGamma;	///< Newmark-Beta法のガンマ

	t_VectorX_f a;
	t_VectorX_f a_free_buf;
	t_VectorX_f a_contact_buf;
	t_VectorX_f v_free_buf;
	t_VectorX_f v_contact_buf;
	t_VectorX_f x_free_buf;
};

#endif /* NEWMARKBETASWFEM_H_ */
