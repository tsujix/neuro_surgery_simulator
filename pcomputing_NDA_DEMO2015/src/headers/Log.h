/*
 * Log.h
 *
 *  Created on: 2012/08/18
 *      Author: tsujita
 */

#ifndef LOG_H_
#define LOG_H_
#include <fstream>
#include <string>
#include <iostream>
#include <stdlib.h>
#include "FEM.h"
#include "Eigen/Dense"
#include "Eigen/SparseCore"
using namespace std;
using namespace Eigen;

void MatrixSave(SparseMatrix<double> &,char *);
void MatrixSave(SparseMatrix<float> &,char *);
void MatrixSave(MatrixXd &,char *);
void MatrixSave(MatrixXf &,char *);
void MatrixSave(t_MatrixX_i &,char *);
void MatrixSaveCompress(SparseMatrix<double> &mat, char *filename);
void MatrixSaveCompress(SparseMatrix<float> &mat, char *filename);
void MatrixLoadCompress(SparseMatrix<double> &mat, char *filename);
void MatrixLoadCompress(SparseMatrix<float> &mat, char *filename);
void VectorSave(t_VectorX_f &, char *filename);
void VectorSave(VectorXi &, char *filename);
void MatrixLoad(t_MatrixX_f &, char *);
void VectorLoad(t_MatrixX_f &, char *);


class SaveLog {
public:
	SaveLog(char*);
	~SaveLog();
	int SaveSur(int,FEM &);
	int SavePos(int,FEM &);
	int SaveForce(int,FEM &);
	int SaveK(int ,FEM &);
	int SaveKparts(int ,FEM &);
	int SaveStress(int ,FEM &);
	int SaveSurfaceConditions(int,FEM &);

private:

	char dirname[256];
};


class LoadLog {
public:
	LoadLog(char*);
	~LoadLog();
	int LoadK(int , FEM &);
	int LoadKparts(int , FEM &);
	int LoadSurfaceConditions(int,FEM &);
private:

	char dirname[256];
};

#endif /* LOG_H_ */
