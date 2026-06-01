/*
 * springmass.h
 *
 *  Created on: 2012/10/17
 *      Author: sase
 */

#ifndef SPRINGMASS_H_
#define SPRINGMASS_H_

#include <iostream>
#include <fstream>
#include <string>
#include <sstream>
#include <math.h>
#include <list>
#include <pthread.h>
#include <stdlib.h> // for exit();
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "DeformableModel.h"
#include "define.h"
#include "dirope.h"


const t_f gravity = 9.8;


class SpringMass:public DeformableModel{

public:
	enum SurfaceOrInner{
		Sur, Inner
	};
	enum Integration{
		Euler, Trapezoidal, RungeKutta4
	};

	t_VectorX_f M;
	t_MatrixX3_f Vel;
	t_MatrixX3_f Acl;
	t_MatrixX3_f PosPrev1;
	t_MatrixX3_f PosPrev2;
	t_MatrixX3_f VelPrev1;
	t_MatrixX3_f VelPrev2;
	t_MatrixX3_f AclPrev1;
	t_MatrixX3_f AclPrev2;
	t_MatrixX3_f Force;
	Eigen::VectorXi SurfaceInner; // SurfaceOrInner

	int SurfaceNodes;
	int LinkNum;
	t_MatrixX2_i Link;
	t_VectorX_f K; // ばね定数
	t_VectorX_f D; // 粘性定数
	t_VectorX_f Len;
	t_VectorX_f InitLen;
	t_VectorX_f LenPrev;

	/* バネマスの形状モデルをファイルから読み込んで初期化
	 * ファイルのフォーマットは以下のとおり
	 *
	 * (ノード数) (バネ数)
	 * (ノード0のX座標) (ノード0のY座標) (ノード0のZ座標)
	 * (ノード1のX座標) (ノード1のY座標) (ノード1のZ座標)
	 * ・・・
	 * (バネ1の端ノード1) (バネ1の端ノード2)
	 * (バネ2の端ノード1) (バネ2の端ノード2)
	 * ・・・
	 *
	 * */
	SpringMass(const char* MeshFilePath);
	void Fix();
	void Contact();
	void Unfix();
	void UcontactDisplacement(const t_Vector3_f  & Translation, const t_Quaternion_f& Rotation);
	void Transport(const t_Vector3_f  & trans);
	void ForceField();
	void ContactForce(t_Vector3_f  & toolForce);
	void CalcPos();
	void CollisionDetection(t_f depth);
	~SpringMass();
private:
	bool comp2int(int x[2], int y[2]);
	std::string MeshFilePath;
	t_f mass;
	t_f spring;
	t_f damper;
	t_f dt;
	int delay_time;
	Integration integral;
	VectorXi FixedNodeList;
	VectorXi ContactNodeList;
	void ReadConfig(const char*);

};


#endif /* SPRINGMASS_H_ */
