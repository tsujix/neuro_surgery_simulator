/*
 * DeformableModel.cpp
 *
 *  Created on: 2012/10/21
 *      Author: sase
 */

#include "DeformableModel.h"

DeformableModel::DeformableModel(){
	pthread_mutex_init(&mutex, NULL);
}

DeformableModel::~DeformableModel(){};

int DeformableModel::DataLoad(const char* MeshFilePath){
	FileIO::DataLoad(MeshFilePath);
	Pos.resize(PosNum,3);
	Pos = InitPos;
	Status.resize(PosNum);
	Status = VectorXi::Zero(PosNum); // Internal
	return EXIT_SUCCESS;
}

int DeformableModel::CalcTetraCenter(){
	TetCenter.resize(TetNum,3);
	for(int i=0; i<TetCenter.rows(); i++){
		TetCenter.row(i) = ( Pos.row((int)Tetra(i,0)) + Pos.row((int)Tetra(i,1)) + Pos.row((int)Tetra(i,2)) )/3.0;
	}
	return EXIT_SUCCESS;
}

int DeformableModel::CalcSurfaceCenter() {
	SurCenter.resize(SurNum, 3);
	SurRad.resize(SurNum);
	t_Matrix3_f dist;
	double rad;
	for (int i = 0; i < SurNum; i++) {
		int node[3];
		for (int j = 0; j < 3; j++)
			node[j] = Surface(i, j);
		SurCenter.row(i) = (Pos.row(node[0]) + Pos.row(node[1])
				+ Pos.row(node[2])) / 3.0;
		for (int j = 0; j < 3; j++) {
			dist.row(j) = Pos.row(node[j]) - SurCenter.row(i);
		}
		rad = dist.row(0).norm();
		if (rad < dist.row(1).norm())
			rad = dist.row(1).norm();
		if (rad < dist.row(2).norm())
			rad = dist.row(2).norm();
		SurRad(i) = rad;
	}
	return EXIT_SUCCESS;
}
