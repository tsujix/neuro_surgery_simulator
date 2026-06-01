/*
 * DefomableModel.h
 *
 *  Created on: 2012/10/21
 *      Author: sase
 */

#ifndef DEFORMABLEMODEL_H_
#define DEFORMABLEMODEL_H_

#include "FileIO.h"
#include <Eigen/Dense>
#include "define.h"



#define InternalFlag	0
#define SurfaceFlag 	1
#define ContactFlag		2
#define FixedFlag		3

class DeformableModel:public FileIO{
public:
	t_MatrixX3_f		Pos; 				//ノードの現在位置
	VectorXi	Status; 				// Internal, Surface, Contact, Fixed
	pthread_mutex_t mutex;
	t_MatrixX_f	TetCenter;					//テトラの重心ベクトル
	t_MatrixX_f	SurCenter;					//表面メッシュの図心ベクトル
	t_VectorX_f	SurRad;					//表面メッシュの図心を中心とし各頂点を含む円の半径（接触判定用）

	DeformableModel();
	virtual ~DeformableModel();
	int DataLoad(const char* MeshFilePath);
	int CalcTetraCenter();
	int CalcSurfaceCenter();
};


#endif /* DEFORMABLEMODEL_H_ */
