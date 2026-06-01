/*
 * FileIO.h
 *
 *  Created on: 2012/07/04
 *      Author: tsujita
 */

#ifndef FILEIO_H_
#define FILEIO_H_
#include <vector>
#include <iostream>
#include "Eigen/Dense"
#include "Eigen/SparseCore"
using namespace std;
using namespace Eigen;
#include "define.h"


class FileIO {
public:
	FileIO();
	virtual ~FileIO();
	int			PosNum,TetNum,SurNum;	//ノード数、四面体要素数、表面メッシュ数
	t_MatrixX3_f	InitPos; 					//ノードの初期位置
	t_MatrixX4_i Tetra;			   			//四面体要素配列
	t_MatrixX3_i Surface;					//表面メッシュ配列
	t_MatrixX_i	TetToSur;
	VectorXi	SurToTet;
	vector< vector<int> > NodeToTet;

	int DataLoad(const char*);
	/**
	 * SurNum, Surface, SurToTet, TetToSur を作成
	 */
	void MakeSurface();

private:
	void InitDilationContraction(double dil);
	void InitTranslation(const t_Vector3_f& trans);
	void InitRotation(const t_Quaternion_f& Rotation);
};

#endif /* FILEIO_H_ */
