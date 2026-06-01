/*
 * Rigid.h
 *
 *  Created on: 2012/10/15
 *      Author: sase
 */

#ifndef RIGID_H_



#define RIGID_H_

#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string.h>
#include <pthread.h>
#include <math.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "define.h"
#include "FEM.h"



class Rigid{

public:
	int	PosNum;					//< ノード数
	int	SurNum;					//< 表面メッシュ数

	t_MatrixX3_f	InitPos;	//< 各ノードの初期位置[m]
	t_MatrixX3_f	Pos;		//< 各ノードの現在位置[m]
	t_MatrixX3_i Surface;	//< 表面ノードリスト
	t_Vector3_f	Trans;		//< 平行移動量
	t_Quaternion_f	Rot;		//< 回転
	t_Vector3_f	Force;		//< 外力ベクトル
	pthread_mutex_t	mutex;		//< 同期用

	DetectedCollisions Collision[MaxCollisionPairs];	///<接触判定から，どのノード接触し，強制変位をいかに与えるかを示す．
	int RegisteredCollisionPair; 	///<このクラスに登録された接触判定シーケンスの数


	Rigid(const char* filepath, const t_Vector3_f& TransW=t_Vector3_f(0,0,0), const t_Quaternion_f& RotW=t_Quaternion_f(1,0,0,0));
	~Rigid();
	void CalcPos(const t_Vector3_f& Translation, const t_Quaternion_f Rotation);


	double tipRad;
	bool button;
	void onButton(void){button=true;}
	void offButton(void){button=false;}

	//RigidToRigid接触判定用
	t_Vector3_f InPoint;
	bool InFlag;
	t_Vector3_f RigidContactForce;


protected:
	t_Vector3_f	TransWorld;	//< ワールド座標系に対する平行移動
	t_Quaternion_f	RotWorld;	//< ワールド座標系に対する回転

};

#endif /* RIGID_H_ */
