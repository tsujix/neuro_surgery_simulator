/*
 * Spatula.h
 *
 *  Created on: Jan 13, 2014
 *      Author: tsujita
 */

#ifndef SPATULA_H_
#define SPATULA_H_

#include "define.h"
#include "Rigid.h"

namespace std {

class Spatula :public Rigid{
public:

	int	DetectionPosNum;					//< 接触判定対象とするノード数
	int	DetectionSurNum;					//< 接触判定対象とする表面メッシュ数

	t_MatrixX3_f *DetectionInitPos;	//< 各ノードの初期位置[m]
	t_MatrixX3_f *DetectionPos;		//< 各ノードの現在位置[m]
	t_MatrixX3_i *DetectionSurface;	//< 表面ノードリスト

	t_MatrixX_f disp;//

	//pthread_mutex_t mutex; //for Coin
	//pthread_mutex_t mutex_f; //for Socket

	Spatula(const char* , const t_Vector3_f&, const t_Quaternion_f& );
	Spatula(const char* , const char*, const t_Vector3_f&, const t_Quaternion_f& );
	void CalcPos(const t_Vector3_f& Translation, const t_Quaternion_f Rotation);
	virtual ~Spatula();
protected:
	Rigid *collision;
	bool visual_flag;
};

} /* namespace std */

#endif /* SPATULA_H_ */
