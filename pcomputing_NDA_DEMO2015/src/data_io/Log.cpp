/*
 * Log.cpp
 *
 *  Created on: 2012/08/18
 *      Author: tsujita
 */

#include "Log.h"
#include <sys/stat.h>
#include <stdio.h>
#include <time.h>
#include "define.h"

void MatrixSave(SparseMatrix<double> &mat, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			ofs1 << mat.coeffRef(i,j) <<",";
		}
		ofs1 << endl;
	}
}

void MatrixSave(SparseMatrix<float> &mat, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			ofs1 << mat.coeffRef(i,j) <<",";
		}
		ofs1 << endl;
	}
}


//非ゼロ要素のみ保存
void MatrixSaveCompress(SparseMatrix<double> &mat, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	ofs1 << mat.nonZeros() << endl;;
	ofs1 << mat.rows() << endl;;
	ofs1 << mat.cols() << endl;;

	int innersize,outersize;
	innersize=mat.innerSize();
	outersize=mat.outerSize();

	double *data;
	int *inner, *outer;

	inner=mat.innerIndexPtr();
	outer=mat.outerIndexPtr();
	data=mat.valuePtr();

	//column major representation
	int col=0;
	for (int i=0;i<mat.nonZeros();i++){
		ofs1 << inner[i] << ",";//raw
		if(i==outer[col+1]){
			++col;
		}
		ofs1 << col << ",";
		ofs1 << data[i]  << endl;
	}


}

//非ゼロ要素のみ保存
void MatrixSaveCompress(SparseMatrix<float> &mat, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	ofs1 << mat.nonZeros() << endl;;
	ofs1 << mat.rows() << endl;;
	ofs1 << mat.cols() << endl;;

	int innersize,outersize;
	innersize=mat.innerSize();
	outersize=mat.outerSize();

	float *data;
	int *inner, *outer;

	inner=mat.innerIndexPtr();
	outer=mat.outerIndexPtr();
	data=mat.valuePtr();

	//column major representation
	int col=0;
	for (int i=0;i<mat.nonZeros();i++){
		ofs1 << inner[i] << ",";//raw
		if(i==outer[col+1]){
			++col;
		}
		ofs1 << col << ",";
		ofs1 << data[i]  << endl;
	}


}

void MatrixLoadCompress(SparseMatrix<double> &mat, char *filename){
	std::ifstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	int nonzero,rows,cols;
	ofs1 >> nonzero;
	ofs1 >> rows;
	ofs1 >> cols;
	mat.resize(rows,cols);
	vector<T> tList;
	int x,y;
	double data;
	char comma;
	tList.reserve(sizeof(double)*nonzero);
	for (int i=0;i<nonzero;i++){
		ofs1 >> x >> comma >> y >> comma >> data;
		tList.push_back(T(x,y,data));
	}
	mat.setFromTriplets(tList.begin(),tList.end());
}


void MatrixLoadCompress(SparseMatrix<float> &mat, char *filename){
	std::ifstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	int nonzero,rows,cols;
	ofs1 >> nonzero;
	ofs1 >> rows;
	ofs1 >> cols;
	mat.resize(rows,cols);
	vector<T> tList;
	int x,y;
	double data;
	char comma;
	tList.reserve(sizeof(double)*nonzero);
	for (int i=0;i<nonzero;i++){
		ofs1 >> x >> comma >> y >> comma >> data;
		tList.push_back(T(x,y,data));
	}
	mat.setFromTriplets(tList.begin(),tList.end());
}


void MatrixSave(MatrixXd &mat, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	ofs1<<mat.rows() << endl;
	ofs1<<mat.cols() << endl;
	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			ofs1 << mat.coeffRef(i,j) <<",";
		}
		ofs1 << endl;
	}
}

void MatrixSave(MatrixXf &mat, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	ofs1<<mat.rows() << endl;
	ofs1<<mat.cols() << endl;
	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			ofs1 << mat.coeffRef(i,j) <<",";
		}
		ofs1 << endl;
	}
}

void MatrixLoad(MatrixXd &mat, char *filename){
	std::ifstream ifs1(filename);
	char comma;
	int rows,cols;
	ifs1 >> rows;
	ifs1 >> cols;

	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			//ofs1 << mat.coeffRef(i,j) <<",";
			ifs1 >> mat(i,j);
			ifs1 >> comma;
		}
	}

}

void MatrixLoad(MatrixXf &mat, char *filename){
	std::ifstream ifs1(filename);
	char comma;
	int rows,cols;
	ifs1 >> rows;
	ifs1 >> cols;

	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			//ofs1 << mat.coeffRef(i,j) <<",";
			ifs1 >> mat(i,j);
			ifs1 >> comma;
		}
	}


}

void MatrixSave(t_MatrixX_i &mat, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	ofs1<<mat.rows() << endl;
	ofs1<<mat.cols() << endl;
	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			ofs1 << mat.coeffRef(i,j) <<",";
		}
		ofs1 << endl;
	}
}


void MatrixLoad(t_MatrixX_i &mat, char *filename){
	std::ifstream ifs1(filename);
	char comma;
	int rows,cols;
	ifs1 >> rows;
	ifs1 >> cols;

	for(int i=0;i<mat.rows();i++){
		for(int j=0;j<mat.cols();j++){
			//ofs1 << mat.coeffRef(i,j) <<",";
			ifs1 >> mat(i,j);
			ifs1 >> comma;
		}
	}


}

void VectorSave(VectorXd &vec, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	for(int i=0;i<vec.rows();i++){
		ofs1 << vec(i) <<endl;
	}

}


void VectorSave(VectorXf &vec, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	for(int i=0;i<vec.rows();i++){
		ofs1 << vec(i) <<endl;
	}

}

void VectorSave(VectorXi &vec, char *filename){
	std::ofstream ofs1(filename);
	ofs1.precision(LOG_PRECISION);
	for(int i=0;i<vec.rows();i++){
		ofs1 << vec(i) <<endl;
	}

}

SaveLog::SaveLog(char *dname){
	char str[256];
	time_t timer=time(NULL);
	struct tm *tm;
	tm=localtime(&timer);
	strftime(str,sizeof(str),"%c",tm);
	cout << "LOG START: "<<str << endl;
	strftime(str,sizeof(str),"%y%m%d-%H%M",tm);
	sprintf(dirname,"%s%s",str,dname);
	mkdir(dirname,0755);
}


SaveLog::~SaveLog(){
}



LoadLog::LoadLog(char *dname){
		sprintf(dirname,"%s",dname);
}

LoadLog::~LoadLog(){

}

int SaveLog::SaveSur(int i,FEM &brain){
	char filename[256];

	sprintf(filename,"%s/Sur_%d.csv",dirname,i);
	ofstream ofs(filename);
	ofs.precision(LOG_PRECISION);
	if(!ofs){
		cout << "Error: Cannot create surface log file" << endl;
		return EXIT_FAILURE;
	}


	ofs << brain.SurNum <<endl;

	for(int i=0;i<brain.SurNum;i++){
		for(int j=0;j<3;j++){
			for(int k=0;k<3;k++){
			ofs << (float)brain.Pos(brain.Surface(i,j),k);
			ofs << ",";
			}
		}
		ofs << endl;
	}

	return EXIT_SUCCESS;
}

int SaveLog::SavePos(int i,FEM &brain){
	char filename[256];

	sprintf(filename,"%s/Pos_%d.csv",dirname,i);
	ofstream ofs(filename);
	ofs.precision(LOG_PRECISION);
	if(!ofs){
		cout << "Error: Cannot create position log file" << endl;
		return EXIT_FAILURE;
	}

	for(int i=0; i<brain.PosNum; i++){
		for(int j=0; j<3; j++){
			ofs << (float)brain.Pos(i,j);
			ofs << ",";
		}
		ofs << endl;
	}

	return EXIT_SUCCESS;
}

int SaveLog::SaveForce(int i,FEM &brain){
	char filename[256];

	sprintf(filename,"%s/F_%d.csv",dirname,i);
	ofstream ofs(filename);
	ofs.precision(LOG_PRECISION);

	if(!ofs){
		cout << "Error: Cannot create force log file" << endl;
		return EXIT_FAILURE;
	}

	ofs << brain.ContactNodes <<endl;
	for(int i=0;i<brain.ContactNodes;i++){
		for(int j=0;j<3;j++){
			ofs << brain.Pos(brain.InvUSort(i),j) << ",";
		}
		for(int j=0;j<3;j++){
			ofs << brain.f_contact(i*3+j) ;
			ofs << ",";
		}
		ofs << endl;
	}

	return EXIT_SUCCESS;
}

int SaveLog::SaveStress(int i,FEM &brain){
	char filename[256];
	sprintf(filename,"%s/Sigma_%d.csv",dirname,i);
	ofstream ofs(filename);
	ofs.precision(LOG_PRECISION);

	if(!ofs){
		cout << "Error: Cannot create force log file" << endl;
		return EXIT_FAILURE;
	}

	ofs << brain.Sigma.rows() <<endl;
	for(int i=0;i<brain.Sigma.rows();i++){
		ofs << brain.Sigma(i) << endl;
	}

	return EXIT_SUCCESS;

}

int SaveLog::SaveKparts(int i,FEM &brain){
	char filename[256];

	cout << "Saving Kcc, Kcf, Kff, Kff" << endl;

	sprintf(filename,"%s/Kcc_%d.csv",dirname,i);
	MatrixSaveCompress(brain.Kcc,filename);
	sprintf(filename,"%s/Kcf_%d.csv",dirname,i);
	MatrixSaveCompress(brain.Kcf,filename);
	sprintf(filename,"%s/Kfc_%d.csv",dirname,i);
	MatrixSaveCompress(brain.Kfc,filename);
	sprintf(filename,"%s/Kff_%d.csv",dirname,i);
	MatrixSaveCompress(brain.Kff,filename);

	cout << "Saving K matrices is finished" << endl;

	return EXIT_SUCCESS;
}

int LoadLog::LoadKparts(int i, FEM &brain){

	char filename[256];
	sprintf(filename,"%s/Kcc_%d.csv",dirname,i);
	MatrixLoadCompress(brain.Kcc,filename);
	sprintf(filename,"%s/Kcf_%d.csv",dirname,i);
	MatrixLoadCompress(brain.Kcf,filename);
	sprintf(filename,"%s/Kfc_%d.csv",dirname,i);
	MatrixLoadCompress(brain.Kfc,filename);
	sprintf(filename,"%s/Kff_%d.csv",dirname,i);
	MatrixLoadCompress(brain.Kff,filename);

	return EXIT_SUCCESS;
}

int SaveLog::SaveK(int i,FEM &brain){
	char filename[256];

	cout << "Saving K matrix" << endl;

	sprintf(filename,"%s/K_%d.csv",dirname,i);
//	MatrixSaveCompress(brain.K,filename);
	MatrixSave(brain.K,filename);
	cout << "Saving K matrix is finished" << endl;

	return EXIT_SUCCESS;
}

int LoadLog::LoadK(int i, FEM &brain){

	char filename[256];
	sprintf(filename,"%s/K_%d.csv",dirname,i);
	MatrixLoadCompress(brain.K,filename);



	return EXIT_SUCCESS;
}

int SaveLog::SaveSurfaceConditions(int i,FEM &brain){
	char filename[256];

	sprintf(filename,"%s/TetToSur_%d.csv",dirname,i);
	MatrixSave(brain.TetToSur,filename);
	sprintf(filename,"%s/SurToTet_%d.csv",dirname,i);
	VectorSave(brain.SurToTet,filename);

	return EXIT_SUCCESS;
}

int LoadLog::LoadSurfaceConditions(int i, FEM &brain){

	char filename[256];
	sprintf(filename,"%s/TetToSur_%d.csv",dirname,i);
	MatrixLoad(brain.TetToSur,filename);
	//sprintf(filename,"%s/SurToTet_%d.csv",dirname,i);


	return EXIT_SUCCESS;
}

