/*
 * KMatrix.cpp
 *
 *  Created on: 2012/07/04
 *      Author: tsujita
 */

#include <iostream>
#include <stdlib.h>
#include <fstream>
#include <omp.h>
#include <float.h>

#include "FEM.h"

#include "ope.h"
#include "FileIO.h"
#include "Log.h"
#include "Eigen/Dense" //Eigne
#include "GetTimeofDay.h"
#include "CGSolver.h"
#include "define.h"
using namespace Eigen;

FEM::FEM(const char* confFilePath):DeformableModel(){
	// 幾何に関するデータ作成
	ReadConfig(confFilePath);
	DeformableModel::DataLoad(MeshFilePath.c_str());
	RegisteredCollisionPair=0;

	for(int i=0;i<MaxCollisionPairs;++i){
		Collision[i].num_collision=0;
		Collision[i].Status = VectorXi::Zero(PosNum);
		Collision[i].Pos = t_MatrixX3_f::Zero(PosNum,3);
		Collision[i].U = t_MatrixX3_f::Zero(PosNum,3);
	}

	init();
}

FEM::FEM(const char* confFilePath,const t_Vector3_f& TransW, const t_Quaternion_f& RotW, t_f scale):DeformableModel(),Trans(t_Vector3_f::Zero()),Rot(t_Quaternion_f(1,0,0,0)),TransWorld(TransW/scale), RotWorld(RotW){
	// 幾何に関するデータ作成
	ReadConfig(confFilePath);
	DeformableModel::DataLoad(MeshFilePath.c_str());
	RegisteredCollisionPair=0;

	for(int i=0;i<MaxCollisionPairs;++i){
		Collision[i].num_collision=0;
		Collision[i].Status = VectorXi::Zero(PosNum);
		Collision[i].Pos = t_MatrixX3_f::Zero(PosNum,3);
		Collision[i].U = t_MatrixX3_f::Zero(PosNum,3);
	}
	CalcPos(t_Vector3_f(0,0,0),t_Quaternion_f(1,0,0,0));
	InitPos=Pos*scale;
	Pos=Pos*scale;
	init();

}

FEM::FEM(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz, const char* dummy){

	// 幾何に関するデータ初期化
	ReadConfig(dummy);
	DeformableModel::DataLoad(MeshFilePath.c_str());

	// 直方体モデルの作成
	// PosNum, InitPos, Pos, TetNum, Tetra の作成
//	MakeCuboidModelB(w,d,h,x,y,z,divx,divy,divz);
	MakeCuboidModelA(w,d,h,x,y,z,divx,divy,divz);

	// Surface, SurNum, SurToTet, TetToSur の作成
	MakeSurface();

	// NodeToTetの作成
	NodeToTet.clear();
	NodeToTet.resize(PosNum);
	for(int i=0; i<PosNum; i++)
		NodeToTet[i].clear();

	for(int i=0; i<TetNum; i++){
		for(int j=0; j<4; j++){
			NodeToTet[(int)Tetra(i,j)].push_back(i);
		}
	}

	Status.resize(PosNum);
	Status = VectorXi::Zero(PosNum); // Internal

	init();

}

void FEM::init(){
	// 表面三角形の中心ベクトル作成
	CalcSurfaceCenter();
	// 四面体要素の中心ベクトル作成
	CalcTetraCenter();

	// 材料に関するデータ初期化
	material = new Material[4];
	// 材料1　脳実質
	material[0].young =  1000;
	material[0].poisson = 0.3;
	material[0].density = 1000;
	// 材料2　血管
	material[1].young =  3000;
	material[1].poisson = 0.3;
	material[1].density = 500;
	// 材料3　腫瘍
	material[2].young = 10000;
	material[2].poisson = 0.3;
	material[2].density = 500;
	// 材料4　結合組織
	material[3].young = 100;
	material[3].poisson = 0.3;
	material[3].density = 500;
	// レイリー減衰は今のところ材料共通
	//alpha = 1.0;
	//beta = 2.0;
	//alpha = 0.5;
	//beta = 1.0;
	alpha = 0.5;
	beta = 0.5;


	// 材料IDマトリクスの初期化

	// 材料IDの指定
	//materialID.resize(TetNum);
	materialID = VectorXi::Zero(TetNum);
	ifstream ifs(MaterialFile);
	if(!ifs){
		cout << "Warning: Cannot open a material file." << endl;
		cout << "Warning: All material IDs are set zero." << endl;
		materialID.Zero(TetNum);
	}else{
		int temp;
		for (int i = 0; i < TetNum; i++)
			ifs >> temp >> materialID(i);
	}

//	for(int i=0; i<TetNum; i++){
//		if(TetCenter(i,2)<-0.01)
//			materialID(i)=1;
//		else if(TetCenter(i,2)<0)
//			materialID(i)=3;
//		else if(TetCenter(i,2)<0.01)
//			materialID(i)=0;
//		else
//			materialID(i)=2;
//	}

	// 有限要素法に関するデータ初期化
	DeBe = new t_Matrix6_12_f[TetNum];
	Ke = new t_Matrix12_f[TetNum];
	u = t_VectorX_f::Zero(3*PosNum);
	v = t_VectorX_f::Zero(3*PosNum);
	Sigma = t_VectorX_f::Zero(TetNum);

	// 破壊処理に関するデータ初期化
	RemTetFlag.resize(TetNum);
	for (int i = 0; i < TetNum; i++)
		RemTetFlag(i) = AsIs;

	// 描画用データの更新
	updateDrawData();


#ifdef GPGPU
	// CUDAの初期化
	gpu.CudaInit(devID);
#endif

	cout << "======== Model Information =========" << endl;
	cout << "PosNum\t" << PosNum << endl;
	cout << "TetNum\t" << TetNum << endl;


}

FEM::~FEM() {
	delete[] DeBe;
	delete[] Ke;
	cout << "end of FEM" << endl;
}

int FEM::DivideKMatrix() {
	unsigned int FreeNodes;
	FreeNodes = SurfaceNodes + InternalNodes;
	vector<T> tList_Pcontact, tList_Pfree;
	SparseMatrix<t_f> Pcontact;
	SparseMatrix<t_f> Pfree;
	if (ContactNodes > 0) {
		Kcc.resize(ContactNodes * 3, ContactNodes * 3);
		Kcf.resize(ContactNodes * 3, FreeNodes * 3);
		Kfc.resize(FreeNodes * 3, ContactNodes * 3);
		Pcontact.resize(ContactNodes * 3, PosNum * 3);
		tList_Pcontact.reserve(sizeof(int) * ContactNodes * 3);
		tList_Pcontact.clear();
	}
	Kff.resize(FreeNodes * 3, FreeNodes * 3);
	Pfree.resize(FreeNodes * 3, PosNum * 3);
	tList_Pfree.reserve(sizeof(int) * FreeNodes * 3);
	tList_Pfree.clear();

	int i;
	int row1 = 0, row2 = 0;
	for (i = 0; i < PosNum; i++) {
		if (i < ContactNodes) {
			for (int j = 0; j < 3; j++) {
				tList_Pcontact.push_back(T(row1, InvUSort(i) * 3 + j, 1.));
				++row1;
			}
		} else if (i < (ContactNodes + FreeNodes)) {
			for (int j = 0; j < 3; j++) {
				tList_Pfree.push_back(T(row2, InvUSort(i) * 3 + j, 1.));
				++row2;
			}
		} else {
			//固定ノードは計算しない
		}
	}
	if (ContactNodes > 0) {
		Pcontact.setFromTriplets(tList_Pcontact.begin(), tList_Pcontact.end());
	}
	Pfree.setFromTriplets(tList_Pfree.begin(), tList_Pfree.end());

	if (ContactNodes > 0) {
#pragma omp parallel sections
		{
#pragma omp section
			Kcc = Pcontact * K * Pcontact.transpose();
#pragma omp section
			Kcf = Pcontact * K * Pfree.transpose();
#pragma omp section
			Kfc = Pfree * K * Pcontact.transpose();
#pragma omp section
			Kff = Pfree * K * Pfree.transpose();
		}
	} else {
		Kff = Pfree * K * Pfree.transpose();
	}

	return EXIT_SUCCESS;
}

int FEM::CalcKMatrix() {


	K.resize(PosNum * 3, PosNum * 3);

	unsigned int FreeNodes;
	FreeNodes = SurfaceNodes + InternalNodes;

	//#define _OPENMP
	/*
	 * _OPENMPはインテルコンパイラでopenmpを選択した時に定義されるが、eclipseは
	 * それを知らないので、コードを書くときだけ、#define _OPENMPをコメントアウトしてやる
	 * そうすればeclipseのインデックスも使える
	 * ただし、誤ってシリアルコードを吐きたいときにOpenMP用コードを選択してしまうので、
	 * 中身を改変したあとはコメントアウトしておくこと
	 */
	int threads;
#ifdef _OPENMP
	threads=omp_get_max_threads();
#else
	threads = 1;
#endif

	cout << "OMP_NUM_THREADS=" << threads << endl;

	SparseMatrix<t_f> *KTMP;
	KTMP = new SparseMatrix<t_f> [threads];
	for (int i = 0; i < threads; i++)
		KTMP[i].resize(PosNum * 3, PosNum * 3);

#pragma omp parallel
{
	int id;
#ifdef _OPENMP
	id=omp_get_thread_num();
#else
	id = 0;
#endif

	vector<T> tList_K;
	tList_K.reserve(sizeof(t_f) * 12 * 12);
	t_f Ve;
	unsigned int node[4];

#pragma omp for
	for (int element = 0; element < TetNum; element++) {
		// Bマトリクスの作成
		t_Matrix6_12_f Be = t_Matrix6_12_f::Zero();
		for (int n = 0; n < 4; n++)
			node[n] = Tetra(element, n);

		Ve = CalcTetraVolume(node);
		CalcBeMatrix(node, Ve, Be);
		// Dマトリクスの作成
		t_MatrixX_f De = t_MatrixX_f::Zero(6, 6);
		CalcDeMatrix(material[(int)materialID(element)].young, material[(int)materialID(element)].poisson, De);
		DeBe[element] = De * Be;
		Ke[element] = Ve * Be.transpose() * DeBe[element];

		for(int i=0; i<4; i++)
			for(int j=0; j<4; j++)
				for(int l=0; l<3; l++)
					for(int m=0; m<3; m++)
						tList_K.push_back(
								T(node[i]*3+l, node[j]*3+m,
										Ke[element](i*3+l, j*3+m)));
	}
	KTMP[id].setFromTriplets(tList_K.begin(), tList_K.end());
}

	cout << "start collection" << endl;
	for (int i = 0; i < threads; i++) {
		K += KTMP[i];
	}


	delete[] KTMP;



	return EXIT_SUCCESS;
}

int FEM::CalcMMatrix(){
	mass = t_VectorX_f::Zero(PosNum);
	t_f vol;
	unsigned int node[4];
	for(int i=0; i<TetNum; i++){
		for(int j=0; j<4; j++)
			node[j] = Tetra(i,j);
		vol = CalcTetraVolume(node);
		for(int j=0; j<4; j++)
			mass((int)Tetra(i,j))+=vol*material[(int)materialID(i)].density*0.25;
	}
	return EXIT_SUCCESS;
}

int FEM::CalcBeMatrix(unsigned int *node, t_f Volume,
		t_Matrix6_12_f& Belement) {
	//要素elementのBマトリックスの計算
	t_Matrix3_f tmp = t_Matrix3_f::Ones();
	t_f b1, c1, d1, b2, c2, d2, b3, c3, d3, b4, c4, d4;

	//小林亮介修論eq(3.26)-(3.30)
	tmp(1, 0) = InitPos(node[1], 1);
	tmp(2, 0) = InitPos(node[1], 2);
	tmp(1, 1) = InitPos(node[2], 1);
	tmp(2, 1) = InitPos(node[2], 2);
	tmp(1, 2) = InitPos(node[3], 1);
	tmp(2, 2) = InitPos(node[3], 2);
	b1 = -ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[1], 0);
	tmp(2, 0) = InitPos(node[1], 2);
	tmp(1, 1) = InitPos(node[2], 0);
	tmp(2, 1) = InitPos(node[2], 2);
	tmp(1, 2) = InitPos(node[3], 0);
	tmp(2, 2) = InitPos(node[3], 2);
	c1 = ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[1], 0);
	tmp(2, 0) = InitPos(node[1], 1);
	tmp(1, 1) = InitPos(node[2], 0);
	tmp(2, 1) = InitPos(node[2], 1);
	tmp(1, 2) = InitPos(node[3], 0);
	tmp(2, 2) = InitPos(node[3], 1);
	d1 = -ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 1);
	tmp(2, 0) = InitPos(node[0], 2);
	tmp(1, 1) = InitPos(node[2], 1);
	tmp(2, 1) = InitPos(node[2], 2);
	tmp(1, 2) = InitPos(node[3], 1);
	tmp(2, 2) = InitPos(node[3], 2);
	b2 = ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 0);
	tmp(2, 0) = InitPos(node[0], 2);
	tmp(1, 1) = InitPos(node[2], 0);
	tmp(2, 1) = InitPos(node[2], 2);
	tmp(1, 2) = InitPos(node[3], 0);
	tmp(2, 2) = InitPos(node[3], 2);
	c2 = -ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 0);
	tmp(2, 0) = InitPos(node[0], 1);
	tmp(1, 1) = InitPos(node[2], 0);
	tmp(2, 1) = InitPos(node[2], 1);
	tmp(1, 2) = InitPos(node[3], 0);
	tmp(2, 2) = InitPos(node[3], 1);
	d2 = ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 1);
	tmp(2, 0) = InitPos(node[0], 2);
	tmp(1, 1) = InitPos(node[1], 1);
	tmp(2, 1) = InitPos(node[1], 2);
	tmp(1, 2) = InitPos(node[3], 1);
	tmp(2, 2) = InitPos(node[3], 2);
	b3 = -ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 0);
	tmp(2, 0) = InitPos(node[0], 2);
	tmp(1, 1) = InitPos(node[1], 0);
	tmp(2, 1) = InitPos(node[1], 2);
	tmp(1, 2) = InitPos(node[3], 0);
	tmp(2, 2) = InitPos(node[3], 2);
	c3 = ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 0);
	tmp(2, 0) = InitPos(node[0], 1);
	tmp(1, 1) = InitPos(node[1], 0);
	tmp(2, 1) = InitPos(node[1], 1);
	tmp(1, 2) = InitPos(node[3], 0);
	tmp(2, 2) = InitPos(node[3], 1);
	d3 = -ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 1);
	tmp(2, 0) = InitPos(node[0], 2);
	tmp(1, 1) = InitPos(node[1], 1);
	tmp(2, 1) = InitPos(node[1], 2);
	tmp(1, 2) = InitPos(node[2], 1);
	tmp(2, 2) = InitPos(node[2], 2);
	b4 = ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 0);
	tmp(2, 0) = InitPos(node[0], 2);
	tmp(1, 1) = InitPos(node[1], 0);
	tmp(2, 1) = InitPos(node[1], 2);
	tmp(1, 2) = InitPos(node[2], 0);
	tmp(2, 2) = InitPos(node[2], 2);
	c4 = -ope::determinant3x3(tmp);

	tmp(1, 0) = InitPos(node[0], 0);
	tmp(2, 0) = InitPos(node[0], 1);
	tmp(1, 1) = InitPos(node[1], 0);
	tmp(2, 1) = InitPos(node[1], 1);
	tmp(1, 2) = InitPos(node[2], 0);
	tmp(2, 2) = InitPos(node[2], 1);
	d4 = ope::determinant3x3(tmp);

	//小林亮介修論eq(3.26)
	t_f Coef;
	Coef = 1 / (6 * Volume);
	Belement(0, 0) = Coef * b1;
	Belement(0, 3) = Coef * b2;
	Belement(0, 6) = Coef * b3;
	Belement(0, 9) = Coef * b4;
	Belement(1, 1) = Coef * c1;
	Belement(1, 4) = Coef * c2;
	Belement(1, 7) = Coef * c3;
	Belement(1, 10) = Coef * c4;
	Belement(2, 2) = Coef * d1;
	Belement(2, 5) = Coef * d2;
	Belement(2, 8) = Coef * d3;
	Belement(2, 11) = Coef * d4;
	Belement(3, 0) = Coef * c1;
	Belement(3, 1) = Coef * b1;
	Belement(3, 3) = Coef * c2;
	Belement(3, 4) = Coef * b2;
	Belement(3, 6) = Coef * c3;
	Belement(3, 7) = Coef * b3;
	Belement(3, 9) = Coef * c4;
	Belement(3, 10) = Coef * b4;
	Belement(4, 1) = Coef * d1;
	Belement(4, 2) = Coef * c1;
	Belement(4, 4) = Coef * d2;
	Belement(4, 5) = Coef * c2;
	Belement(4, 7) = Coef * d3;
	Belement(4, 8) = Coef * c3;
	Belement(4, 10) = Coef * d4;
	Belement(4, 11) = Coef * c4;
	Belement(5, 0) = Coef * d1;
	Belement(5, 2) = Coef * b1;
	Belement(5, 3) = Coef * d2;
	Belement(5, 5) = Coef * b2;
	Belement(5, 6) = Coef * d3;
	Belement(5, 8) = Coef * b3;
	Belement(5, 9) = Coef * d4;
	Belement(5, 11) = Coef * b4;

	return EXIT_SUCCESS;
}

int FEM::CalcDeMatrix(t_f e, t_f mu, t_MatrixX_f& Delement) {
	//要素Dマトリックスの計算
	t_f Emu, Emu1, Emu2;

	Emu = e * (1 - mu) / ((1 + mu) * (1 - 2 * mu));
	Emu1 = Emu * mu / (1 - mu);
	Emu2 = Emu * (1 - 2 * mu) / (2 * (1 - mu));
	//Delement.Random();
	Delement(0, 0) = Emu;
	Delement(1, 1) = Emu;
	Delement(2, 2) = Emu;
	Delement(3, 3) = Emu2;
	Delement(4, 4) = Emu2;
	Delement(5, 5) = Emu2;
	Delement(0, 1) = Emu1;
	Delement(0, 2) = Emu1;
	Delement(1, 0) = Emu1;
	Delement(1, 2) = Emu1;
	Delement(2, 0) = Emu1;
	Delement(2, 1) = Emu1;

	return EXIT_SUCCESS;
}

t_f FEM::CalcTetraVolume(unsigned int *node) {
	//要素体積の計算
	//小林亮介修論eq(3.25)
	t_f tetra_volume;
	t_f vecA[3], vecB[3], vecC[3];

	for (int i = 0; i < 3; i++) {
		vecA[i] = (InitPos(node[0], i) - InitPos(node[1], i));
		vecB[i] = (InitPos(node[0], i) - InitPos(node[2], i));
		vecC[i] = (InitPos(node[0], i) - InitPos(node[3], i));
	}

	tetra_volume = fabs(
			vecA[0] * vecB[1] * vecC[2] + vecA[1] * vecB[2] * vecC[0]
					+ vecA[2] * vecB[0] * vecC[1] - vecA[0] * vecB[2] * vecC[1]
					- vecA[1] * vecB[0] * vecC[2] - vecA[2] * vecB[1] * vecC[0])
			/ 6.0;

	return (tetra_volume);

}

void FEM::UcontactDisplacement(const t_Vector3_f& disp) {

	//表面、内部、固定ノードの順にソートする
	Status = VectorXi::Zero(PosNum); //表面:1, 内部:0, 固定:2
	USort = VectorXi::Zero(PosNum);
	InvUSort = VectorXi::Zero(PosNum);

	//まずはすべてを内部ノードに設定して、上書きしていく
	for (int i = 0; i < PosNum; i++)
		Status(i) = InternalFlag;

	//表面ノードの設定
	for (int i = 0; i < SurNum; i++) {
		for (int j = 0; j < 3; j++) {
			Status(Surface(i, j)) = SurfaceFlag;
		}
	}
	SurfaceNodes = Status.sum() / SurfaceFlag;

	//強制変位点の探索
	DupNodes = 0;

//	if(ContactNodeList.rows()>0){
//		ContactNodes = ContactNodeList.rows();
//		for(unsigned int i=0; i<ContactNodes; i++){
//			if(Status(ContactNodeList(i)==SurfaceFlag))
//				++DupNodes;
//			Status(ContactNodeList(i)) = ContactFlag;
//		}
//	}else{
//		ContactNodes = 0;
//		for (int i = 0; i < PosNum; i++) {
//			if (InitPos(i, 1) >= 0.0499) { //Zcontact以上のノードを強制変位点とする
//				if (Status(i) == SurfaceFlag)
//					++DupNodes;
//				Status(i) = ContactFlag;
//				++ContactNodes;
//			}
//		}
//	}

	// Collision Detectorからの接触条件を取り込む
	ContactNodes=0;
	for(int i=0;i<RegisteredCollisionPair;++i){
		if(Collision[i].num_collision>0){
			for(int j=0;j<PosNum && ContactNodes<Collision[i].num_collision;++j){
				if(Collision[i].Status(j)==ContactFlag){
					t_Vector3_f tmp;
					if(Status(j)==SurfaceFlag) {
						++DupNodes;
					}
					if(Status(j)!=ContactFlag){
						Status(j)=ContactFlag;
						tmp=Collision[i].U.row(j);//-InitPos.row(node);
						u.block(j*3,0,3,1) << tmp.block(0,0,3,1);
						//u(j*3+0)=tmp(0);
						//u(j*3+1)=tmp(1);
						//u(j*3+2)=tmp(2);
						++ContactNodes;
					}
				}
			}

		}
	}


	//固定点の探索
	//破壊によって生じた浮遊ノードの探索 (浮遊ノード：どの要素にも共有されないノード)
//	if(FixedNodeList.rows()>0){
//		FixedNodes = FixedNodeList.rows();
//		for(int i=0; i<FixedNodes; i++){
//			if(Status(FixedNodeList(i)==SurfaceFlag))
//				++DupNodes;
//			Status(FixedNodeList(i)) = FixedFlag;
//		}
//		for(int i=0; i<FloatNodeList.size(); i++){
//			if(Status(FloatNodeList[i])!=ContactFlag){
//				Status(FloatNodeList[i]) = FixedFlag;
//				++FixedNodes;
//			}
//		}
//	}else{

		FixedNodes = 0;
		for (int i = 0; i < PosNum; i++) {
			//if(InitPos(i,1)<=-0.04999){ //Z=0のノードを固定点とする
			//if(InitPos(i,2)<=0.001){ //Z=0のノードを固定点とする
			//if(InitPos(i,0) <0 || InitPos(i,1) < -0.06 || InitPos(i,1) > 0.04 ||InitPos(i,2)<0.02 || InitPos(i,2) > 0.07 ){ //シルビウス裂周辺
			//if(InitPos(i,0) < 0.02 || InitPos(i,1) < -0.03 || InitPos(i,1) > 0.03 ||InitPos(i,2)<0.06 ){ //左脳上部
			//if(InitPos(i,0) < 0.02 || InitPos(i,1) < -0.02 || InitPos(i,1) > 0.03 ||InitPos(i,2)<0.07 ){ //左脳上部（小）
			if(InitPos(i,2)<0.05 ){ //vessel
				if (Status(i) == SurfaceFlag)
					++DupNodes;
				Status(i) = FixedFlag;
				++FixedNodes;
			}
		}
		for(int i=0; i<FloatNodeList.size(); i++){
			if(Status(FloatNodeList[i])!=ContactFlag){
				Status(FloatNodeList[i]) = FixedFlag;
				++FixedNodes;
			}
		}
	//}





	SurfaceNodes = SurfaceNodes - DupNodes;
	InternalNodes = PosNum - ContactNodes - SurfaceNodes - FixedNodes;

	int con = 0, in = 0, sur = 0, fix = 0;
	for (volatile int i = 0; i < PosNum; i++) {
		switch (Status(i)) {
		case ContactFlag:
			USort(i) = con;
			InvUSort(con) = i;
			++con;
			break;
		case SurfaceFlag:
			USort(i) = sur + ContactNodes;
			InvUSort(sur + ContactNodes) = i;
			++sur;
			break;
		case InternalFlag:
			USort(i) = in + ContactNodes + SurfaceNodes;
			InvUSort(in + ContactNodes + SurfaceNodes) = i;
			++in;
			break;
		case FixedFlag:
			USort(i) = fix + ContactNodes + SurfaceNodes + InternalNodes;
			InvUSort(fix + ContactNodes + SurfaceNodes + InternalNodes) = i;
			++fix;
			break;
		}
	}

	DivideKMatrix();

	u_contact.resize(ContactNodes * 3);



	for(int i=0;i<PosNum;i++){
		if(Status(InvUSort(i))==ContactFlag){
			u_contact(i*3+0)=u(InvUSort(i)*3+0);
			u_contact(i*3+1)=u(InvUSort(i)*3+1);
			u_contact(i*3+2)=u(InvUSort(i)*3+2);
		}
	}



//	for (int i = 0; i < ContactNodes; i++) {
//		u_contact(i * 3 + 0) = disp(0);
//		u_contact(i * 3 + 1) = disp(1);
//		u_contact(i * 3 + 2) = disp(2);
//
//		// 回転変位を与えたいとき
//		// 下のコメントアウトをはずす
////		t_Vector3_f xtmp,xnew;
////		AngleAxis<t_f> *a;
////		Matrix3d RX, RY, RZ;
////		t_f phy = disp(0);
////		t_f th = disp(1);
////		t_f xsi = disp(2);
////		xtmp(0) = InitPos(InvUSort(i),0);
////		xtmp(1) = InitPos(InvUSort(i),1);
////		xtmp(2) = InitPos(InvUSort(i),2);
////		a = new AngleAxis<t_f>(th,t_Vector3_f(0,1,0));
////		RY = a->toRotationMatrix();
////		a = new AngleAxis<t_f>(phy,t_Vector3_f(1,0,0));
////		RX = a->toRotationMatrix();
////		a = new AngleAxis<t_f>(xsi,t_Vector3_f(0,1,0));
////		RZ = a->toRotationMatrix();
////		xnew = RZ*RX*RY*xtmp;
////		u_contact(i * 3 + 0) = xnew(0) - xtmp(0);
////		u_contact(i * 3 + 1) = xnew(1) - xtmp(1);
////		u_contact(i * 3 + 2) = xnew(2) - xtmp(2);
//	}

	f_free = t_VectorX_f::Zero((SurfaceNodes + InternalNodes)*3);
	//重力を考慮したい場合は以下のコメントアウトをはずす
//	for(int i=0; i<SurfaceNodes+InternalNodes; i++){
//		f_free(i*3+2) = -9.8*mass((int)InvUSort(ContactNodes+i));
//	}

	v_free = t_VectorX_f::Zero((SurfaceNodes + InternalNodes)*3);
	for(int i=0; i<SurfaceNodes+InternalNodes; i++)
		v_free.block(3*i,0,3,1) = v.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	u_free = t_VectorX_f::Zero((SurfaceNodes + InternalNodes)*3);
	for(int i=0; i<SurfaceNodes+InternalNodes; i++)
		u_free.block(3*i,0,3,1) = u.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

}

#ifdef GPGPU
void FEM::UpdateStableGpuContactState(t_VectorX_f& contact_target_u) {
	Status = VectorXi::Zero(PosNum);
	USort = VectorXi::Zero(PosNum);
	InvUSort = VectorXi::Zero(PosNum);
	contact_target_u = u;

	for (int i = 0; i < PosNum; i++)
		Status(i) = InternalFlag;

	for (int i = 0; i < SurNum; i++)
		for (int j = 0; j < 3; j++)
			Status(Surface(i, j)) = SurfaceFlag;
	SurfaceNodes = Status.sum() / SurfaceFlag;

	ContactNodes = 0;
	DupNodes = 0;
	for(int i = 0; i < RegisteredCollisionPair; ++i) {
		if(Collision[i].num_collision <= 0) continue;
		for(int j = 0; j < PosNum && ContactNodes < Collision[i].num_collision; ++j) {
			if(Collision[i].Status(j) != ContactFlag) continue;
			if(Status(j) == ContactFlag) continue;
			if(Status(j) == SurfaceFlag) ++DupNodes;
			Status(j) = ContactFlag;
			t_Vector3_f tmp = Collision[i].U.row(j);
			contact_target_u.block(j * 3, 0, 3, 1) << tmp.block(0, 0, 3, 1);
			++ContactNodes;
		}
	}

	FixedNodes = 0;
	for (int i = 0; i < PosNum; i++) {
		if(Status(i) == ContactFlag) continue;
		if(InitPos(i,2) < 0.05) {
			if (Status(i) == SurfaceFlag) ++DupNodes;
			Status(i) = FixedFlag;
			++FixedNodes;
		}
	}
	for(int i = 0; i < FloatNodeList.size(); i++) {
		int node = FloatNodeList[i];
		if(Status(node) == ContactFlag || Status(node) == FixedFlag) continue;
		Status(node) = FixedFlag;
		++FixedNodes;
	}

	SurfaceNodes = SurfaceNodes - DupNodes;
	InternalNodes = PosNum - ContactNodes - SurfaceNodes - FixedNodes;

	int con = 0, sur = 0, in = 0, fix = 0;
	for (int i = 0; i < PosNum; i++) {
		switch (Status(i)) {
		case ContactFlag:
			USort(i) = con;
			InvUSort(con) = i;
			++con;
			break;
		case SurfaceFlag:
			USort(i) = sur + ContactNodes;
			InvUSort(sur + ContactNodes) = i;
			++sur;
			break;
		case InternalFlag:
			USort(i) = in + ContactNodes + SurfaceNodes;
			InvUSort(in + ContactNodes + SurfaceNodes) = i;
			++in;
			break;
		case FixedFlag:
			USort(i) = fix + ContactNodes + SurfaceNodes + InternalNodes;
			InvUSort(fix + ContactNodes + SurfaceNodes + InternalNodes) = i;
			++fix;
			break;
		}
	}
}

int FEM::UstableDispDynamicGpu(t_f dt) {
	t_VectorX_f contact_target_u(PosNum * 3);
	UpdateStableGpuContactState(contact_target_u);

	SparseMatrix<t_f> A = dt * (beta + dt) * K;
	t_VectorX_f y = t_VectorX_f::Zero(PosNum * 3);
	for(int i = 0; i < PosNum; ++i)
		for(int j = 0; j < 3; ++j)
			y(i * 3 + j) = mass(i) * v(i * 3 + j);
	y += dt * (-K * u);

	t_VectorX_f diag = K.diagonal().cwiseAbs();
	t_f stiffness_scale = diag.size() > 0 ? diag.maxCoeff() : 1.0;
	if(stiffness_scale < 1.0) stiffness_scale = 1.0;
	const t_f mass_scale = mass.size() > 0 ? mass.maxCoeff() / dt : 1.0;
	const t_f constraint_weight = stiffness_scale * 1.0e4 + mass_scale * 1.0e3;

	for(int node = 0; node < PosNum; ++node) {
		if(Status(node) != ContactFlag && Status(node) != FixedFlag) continue;
		for(int j = 0; j < 3; ++j) {
			const int dof = node * 3 + j;
			const t_f target_u = (Status(node) == ContactFlag) ? contact_target_u(dof) : 0.0;
			const t_f target_v = (target_u - u(dof)) / dt;
			A.coeffRef(dof, dof) += constraint_weight;
			y(dof) += constraint_weight * target_v;
		}
	}
	A.makeCompressed();

	gpu.Solve(A.valuePtr(), A.outerIndexPtr(), A.innerIndexPtr(), A.rows(), A.nonZeros(),
			y.data(), v.data());

	u += v * dt;
	for(int node = 0; node < PosNum; ++node) {
		if(Status(node) != ContactFlag && Status(node) != FixedFlag) continue;
		for(int j = 0; j < 3; ++j) {
			const int dof = node * 3 + j;
			const t_f target_u = (Status(node) == ContactFlag) ? contact_target_u(dof) : 0.0;
			v(dof) = (target_u - (u(dof) - v(dof) * dt)) / dt;
			u(dof) = target_u;
		}
	}

	pthread_mutex_lock(&mutex);
	for (int i = 0; i < PosNum; i++)
		for (int j = 0; j < 3; j++)
			Pos(i, j) = InitPos(i, j) + u(i * 3 + j);
	pthread_mutex_unlock(&mutex);

	t_VectorX_f full_force = K * u;
	f_contact = t_VectorX_f::Zero(PosNum * 3);
	for(int node = 0; node < PosNum; ++node)
		f_contact.block(USort(node) * 3, 0, 3, 1) = full_force.block(node * 3, 0, 3, 1);

	return EXIT_SUCCESS;
}
#endif

void	FEM::UcontactDisplacement(const VectorXi& contactNodes, const t_MatrixX_f& contactDisps){
	//表面、内部、固定ノードの順にソートする
	Status = VectorXi::Zero(PosNum); //表面:1, 内部:0, 固定:2
	USort = VectorXi::Zero(PosNum);
	InvUSort = VectorXi::Zero(PosNum);

	//まずはすべてを内部ノードに設定して、上書きしていく
	for (int i = 0; i < PosNum; i++)
		Status(i) = InternalFlag;

	//表面ノードの設定
	for (int i = 0; i < SurNum; i++) {
		for (int j = 0; j < 3; j++) {
			Status(Surface(i, j)) = SurfaceFlag;
		}
	}
	SurfaceNodes = Status.sum() / SurfaceFlag;

	//強制変位点の探索
	DupNodes = 0;

	if(contactNodes.rows()>0){
		ContactNodes = contactNodes.rows();
		for(unsigned int i=0; i<ContactNodes; i++){
			if(Status(contactNodes(i)==SurfaceFlag))
				++DupNodes;
			Status(contactNodes(i)) = ContactFlag;
		}
	}else{
		ContactNodes = 0;
	}


	//固定点の探索
	//破壊によって生じた浮遊ノードの探索 (浮遊ノード：どの要素にも共有されないノード)
	if(FixedNodeList.rows()>0){
		FixedNodes = FixedNodeList.rows();
		for(int i=0; i<FixedNodes; i++){
			if(Status(FixedNodeList(i)==SurfaceFlag))
				++DupNodes;
			Status(FixedNodeList(i)) = FixedFlag;
		}
		for(int i=0; i<FloatNodeList.size(); i++){
			if(Status(FloatNodeList[i])!=ContactFlag){
				Status(FloatNodeList[i]) = FixedFlag;
				++FixedNodes;
			}
		}
	}else{
		cout << "FixedNode" << endl;
		FixedNodes = 0;
		for (int i = 0; i < PosNum; i++) {
			if(InitPos(i,2)<=0){ //Z=0のノードを固定点とする
				if (Status(i) == SurfaceFlag)
					++DupNodes;
				Status(i) = FixedFlag;
				++FixedNodes;
				cout << i << " ";
			}
		}
		cout << endl;
		cout << "FixedNodes = " << FixedNodes << endl;
	}

	SurfaceNodes = SurfaceNodes - DupNodes;
	InternalNodes = PosNum - ContactNodes - SurfaceNodes - FixedNodes;

	int con = 0, in = 0, sur = 0, fix = 0;
	for (volatile int i = 0; i < PosNum; i++) {
		switch (Status(i)) {
		case ContactFlag:
			USort(i) = con;
			InvUSort(con) = i;
			++con;
			break;
		case SurfaceFlag:
			USort(i) = sur + ContactNodes;
			InvUSort(sur + ContactNodes) = i;
			++sur;
			break;
		case InternalFlag:
			USort(i) = in + ContactNodes + SurfaceNodes;
			InvUSort(in + ContactNodes + SurfaceNodes) = i;
			++in;
			break;
		case FixedFlag:
			USort(i) = fix + ContactNodes + SurfaceNodes + InternalNodes;
			InvUSort(fix + ContactNodes + SurfaceNodes + InternalNodes) = i;
			++fix;
			break;
		}
	}

	cout << "ContactNodes=" << ContactNodes << endl;
	cout << "DupNodes=" << DupNodes << endl;
	cout << "SurfaceNodes=" << SurfaceNodes << endl;
	cout << "InternalNodes=" << InternalNodes << endl;
	cout << "FixedNodes=" << FixedNodes << endl;

	DivideKMatrix();

	u_contact.resize(ContactNodes * 3);
	for(int i=0; i<ContactNodes; i++)
		u_contact.block(3*i,0,3,1) = contactDisps.row(i).transpose();
}



int FEM::UfreeDisplacement() {


	//Choosing solver
#ifdef EIGEN_USE_MKL_ALL
	//PardisoLU<t_SparseMatrix_f> solver;
	//PardisoLLT<t_SparseMatrix_f> solver;
	//PardisoLDLT<t_SparseMatrix_f> solver;
	//SimplicialLLT <t_SparseMatrix_f> solver;
	//SimplicialLDLT <t_SparseMatrix_f> solver;
	//ConjugateGradient<t_SparseMatrix_f, Eigen::Upper> solver;
	//BiCGSTAB<t_SparseMatrix_f > solver;
	//solver.setTolerance(0.001);
	//solver.setMaxIterations(500);
	CGSolver solver;
#else
	//SimplicialLLT <t_SparseMatrix_f> solver;
	//SimplicialLDLT <t_SparseMatrix_f> solver;
	ConjugateGradient<t_SparseMatrix_f, Eigen::Upper> solver;
	//BiCGSTAB<t_SparseMatrix_f > solver;
	solver.setTolerance(0.001);
	//solver.setMaxIterations(500);
#endif

	solver.compute(Kff);
	if (solver.info() != Success) {
		cout << "decomposition failed" << endl;
		return EXIT_FAILURE;
	}

	t_VectorX_f y;
	if (ContactNodes == 0)
		y = f_free;
	else
		y = f_free - Kfc*u_contact;

	u_free = solver.solve(y);
	if (solver.info() != Success) {
		cout << "solving failed" << endl;
		return EXIT_FAILURE;
	}

	u = t_VectorX_f(PosNum*3);
	pthread_mutex_lock(&mutex);
	//ノードの現在位置の更新
	for (int i = 0; i < PosNum; i++) {
		if (USort(i) < ContactNodes) {
			for (int j = 0; j < 3; j++) {
				u(i*3+j) = u_contact(USort(i) * 3 + j);
				Pos(i, j) = InitPos(i, j) + u(i * 3 + j);
			}
//		} else if (USort(i) < (SurfaceNodes + InternalNodes)) {
		} else if (USort(i) < (ContactNodes + SurfaceNodes + InternalNodes)) {
			for (int j = 0; j < 3; j++) {
				u(i*3+j) = u_free((USort(i)-ContactNodes)*3+j);
				Pos(i, j) = InitPos(i, j) + u(i * 3 + j);
			}
		}
	}
	pthread_mutex_unlock(&mutex);
	return EXIT_SUCCESS;

}


int FEM::UfreeDispDynamic(t_f dt){

	vector<T> tList_A;
	SparseMatrix<t_f> A((SurfaceNodes+InternalNodes)*3,(SurfaceNodes+InternalNodes)*3);
	tList_A.reserve((SurfaceNodes+InternalNodes)*3);
	tList_A.clear();
	for(int i=0; i<SurfaceNodes+InternalNodes; i++)
		for(int j=0; j<3; j++)
			tList_A.push_back(T(3*i+j,3*i+j,(1+alpha*dt)*mass(InvUSort(ContactNodes+i))));
	A.setFromTriplets(tList_A.begin(),tList_A.end());
	A += dt*(beta+dt)*Kff;

	t_VectorX_f y((SurfaceNodes+InternalNodes)*3);
	for(int i=0; i<SurfaceNodes+InternalNodes; i++){
		for(int j=0; j<3; j++){
			y(3*i+j) = mass((int)InvUSort(ContactNodes+i))*v_free(3*i+j);
		}
	}
	if (ContactNodes == 0)
		y = y + dt*(-Kff*u_free+f_free);
	else
		y = y + dt*(-Kff*u_free-Kfc*u_contact+f_free);

#ifdef GPGPU
	v_free.resize(y.rows());
	gpu.Solve(A.valuePtr(),A.outerIndexPtr(),A.innerIndexPtr(),A.rows(),A.nonZeros(),y.data(),v_free.data());

#else
	//Choosing solver
#ifdef EIGEN_USE_MKL_ALL
	//PardisoLU<t_SparseMatrix_f> solver;
	//PardisoLLT<t_SparseMatrix_f> solver;
	//PardisoLDLT<t_SparseMatrix_f> solver;
	//SimplicialLLT <t_SparseMatrix_f> solver;
	//SimplicialLDLT <t_SparseMatrix_f> solver;
	//ConjugateGradient<t_SparseMatrix_f, Eigen::Upper> solver;
	//BiCGSTAB<t_SparseMatrix_f > solver;
	//solver.setTolerance(0.001);
	//solver.setMaxIterations(500);
	CGSolver solver;
#else
	//SimplicialLLT <t_SparseMatrix_f> solver;
	//SimplicialLDLT <t_SparseMatrix_f> solver;
	//ConjugateGradient<t_SparseMatrix_f, Eigen::Upper> solver;
	//BiCGSTAB<t_SparseMatrix_f > solver;
	//solver.setTolerance(0.001);
	//solver.setMaxIterations(500);
	CGSolver solver;
#endif

	solver.compute(A);
	if (solver.info() != Success) {
		cout << "decomposition failed" << endl;
		return EXIT_FAILURE;
	}



	v_free = solver.solve(y);
	if (solver.info() != Success) {
		cout << "solving failed" << endl;
		return EXIT_FAILURE;
	}

#endif



	u_free += v_free*dt;

	u = t_VectorX_f::Zero(PosNum*3);
	pthread_mutex_lock(&mutex);
	//ノードの現在位置の更新
	for (int i = 0; i < PosNum; i++) {
		if (USort(i) < ContactNodes) {
			for (int j = 0; j < 3; j++) {
				u(i * 3 + j) = u_contact(USort(i) * 3 + j);
				Pos(i, j) = InitPos(i, j) + u(i * 3 + j);
			}
//		} else if (USort(i) < (SurfaceNodes + InternalNodes)) {
		} else if (USort(i) < (ContactNodes + SurfaceNodes + InternalNodes)) {
			for (int j = 0; j < 3; j++) {
				u(i * 3 + j) = u_free((USort(i) - ContactNodes) * 3 + j);
				Pos(i, j) = InitPos(i, j) + u(i * 3 + j);
			}
		}
	}
	pthread_mutex_unlock(&mutex);
	return EXIT_SUCCESS;

}


void FEM::ContactForce(t_Vector3_f& toolForce) {
	if(ContactNodes>0){
		f_contact.resize(ContactNodes * 3);
		f_contact = Kcc * u_contact + Kcf * u_free;
		t_Vector3_f toolForceTmp;
		toolForceTmp << 0,0,0;
		for(int i=0; i<ContactNodes; i++){
			for(int j=0; j<3; j++)
				toolForceTmp(j)+= - f_contact(3*i+j);
		}
		toolForce = toolForceTmp;
	}else{
		t_Vector3_f toolForceTmp;
		toolForceTmp << 0,0,0;
		toolForce = toolForceTmp;
	}

}

void FEM::ContactForce() {
	if(ContactNodes>0){
		f_contact.resize(ContactNodes * 3);
		f_contact = Kcc * u_contact + Kcf * u_free;
	}
}

void FEM::CalcPrincipalStress() {
	Sigma.resize(TetNum);
	Sigma = t_VectorX_f::Zero(TetNum);

	int threads;
#ifdef _OPENMP
	threads=omp_get_max_threads();
#else
	threads = 1;
#endif

	t_VectorX_f SigmaTMP[threads];
	for (int i = 0; i < threads; i++) {
		SigmaTMP[i].resize(TetNum);
		SigmaTMP[i] = t_VectorX_f::Zero(TetNum);
	}
#pragma omp parallel
{
#ifdef _OPENMP
	int id=omp_get_thread_num();
#else
	int id = 0;
#endif
	Matrix<t_f, 6, 1> stress;
	Matrix<t_f, 12, 1> displacement;
	t_Matrix3_f S;
	t_Vector3_f PStress;

#pragma omp parallel for
	for (int i = 0; i < TetNum; i++) {
		for (int j = 0; j < 4; j++) {
			displacement.block(j * 3, 0, 3, 1) = u.block((int) Tetra(i, j) * 3,
					0, 3, 1);
		}
		stress = DeBe[i] * displacement;
		// 固有値を用いる解法
		S <<
				stress(0), stress(3), stress(5),
				stress(3), stress(1), stress(4),
				stress(5), stress(4), stress(2);
		SelfAdjointEigenSolver<t_Matrix3_f> eigensolver(S);
		PStress = eigensolver.eigenvalues();
		PStress(0) = fabs((t_f)PStress(0));
		PStress(1) = fabs((t_f)PStress(1));
		PStress(2) = fabs((t_f)PStress(2));
		SigmaTMP[id](i) = PStress.maxCoeff();
	}
}

	for (int i = 0; i < threads; i++)
		Sigma += SigmaTMP[i];

}

int FEM::RemoveElement() {
	pthread_mutex_lock(&mutex);

//	主応力を破壊指標とする
	if(Sigma.rows()>0){
		int RemTetKouho = -1;
		t_f priStMax;
		for(int i=0; i<TetNum; i++){
			priStMax = material[(int)materialID(i)].young;
			if(priStMax<Sigma(i)&&RemTetFlag(i)==AsIs){
				priStMax=Sigma(i);
				RemTetKouho = i;
			}
		}
		if(RemTetKouho!=-1){
			RemTetQue.push(RemTetKouho);
		}
	}

	if (SurNum == 0) {
		pthread_mutex_unlock(&mutex);
		return 0;
	}

	// キューから削除するテトラを取り出す
	int remTet;
	do {
		if (RemTetQue.empty()) {
			pthread_mutex_unlock(&mutex);
			return 0;
		}
		remTet = RemTetQue.front();
		RemTetQue.pop();
	} while (RemTetFlag(remTet) == Removed);
	RemTetFlag(remTet) = Removed;

	// Surface, SurToTet, TetToSurの更新
	UpdateGeometry(remTet);

	///////////////////////// Kの更新 /////////////////////////
	vector<T> tList_Kupdate;
	SparseMatrix<t_f> KeEx(3*PosNum,3*PosNum);
	tList_Kupdate.reserve(12*12);
	tList_Kupdate.clear();
	for(int i=0; i<4; i++)
		for(int j=0; j<4; j++)
			for(int k=0; k<3; k++)
				for(int l=0; l<3; l++){
					tList_Kupdate.push_back(T(3*Tetra(remTet,i)+k,3*Tetra(remTet,j)+l,Ke[remTet](3*i+k,3*j+l)));
				}
	KeEx.setFromTriplets(tList_Kupdate.begin(),tList_Kupdate.end());
	K -= KeEx;

	pthread_mutex_unlock(&mutex);
	return 1;
}

int FEM::UpdateGeometry(int remTet) {
	int remSurNum = TetToSur(remTet, 0); // 削除する面の数 = 表面メッシュに属する面の数
	t_MatrixX_i remSurNodes(remSurNum, 3); // 削除する面を構成するノード番号リスト
	TetToSur(remTet, 0) = 0;

	for (int i = 0; i < remSurNum; i++) {
		int tmp = TetToSur(remTet, i + 1);
		remSurNodes.row(i) = Surface.block(tmp, 0, 1, 3);
	}

	// リストに表面メッシュに属する面番号を入れ,降順に並べる
	list<int> TetSurList;
	for (int i = 0; i < remSurNum; i++) {
		int tmp = TetToSur(remTet, i + 1);
		TetSurList.push_back(tmp);
	}
	TetSurList.sort(greater<int>());

	t_MatrixX3_i SurfaceU;
	t_MatrixX3_i SurfaceD;
	VectorXi SurToTetU;
	VectorXi SurToTetD;
	int Usize, Dsize;

	// Surface, SurToTetからの面の削除
	list<int>::iterator itTetSur = TetSurList.begin();
	while (itTetSur != TetSurList.end()) {
		Usize = *itTetSur;
		Dsize = SurNum - Usize - 1;
		SurfaceU.resize(Usize, 3);
		SurfaceD.resize(Dsize, 3);
		SurfaceU = Surface.block(0, 0, Usize, 3); // 削除する面番号に該当する行の上側を退避
		SurfaceD = Surface.block(Usize + 1, 0, Dsize, 3); // 削除する面番号に該当する行の下側を退避
		--SurNum;
		Surface.resize(SurNum, 3); // 退避した部分行列を結合
		Surface.block(0, 0, Usize, 3) = SurfaceU;
		Surface.block(Usize, 0, Dsize, 3) = SurfaceD;

		SurToTetU.resize(Usize, 3);
		SurToTetD.resize(Dsize, 3);
		SurToTetU = SurToTet.head(Usize);
		SurToTetD = SurToTet.tail(Dsize);
		SurToTet.resize(SurNum);
		SurToTet.head(Usize) = SurToTetU;
		SurToTet.tail(Dsize) = SurToTetD;

		// TetToSur内の面番号の更新
		for(int j=0; j<TetToSur.rows(); j++){
			for(int k=0; k<TetToSur(j,0); k++){
				if(TetToSur(j,k+1)>*itTetSur)--TetToSur(j,k+1);
			}
		}
		++itTetSur;
	}

	// 面の追加
	// テトラの4つの面のうち削除したものでない面を判定し追加する
	Matrix<int, 4, 4> newSurNodes; // 追加する面の候補
	newSurNodes(0, 0) = Tetra(remTet, 0);
	newSurNodes(0, 1) = Tetra(remTet, 1);
	newSurNodes(0, 2) = Tetra(remTet, 2);
	newSurNodes(0, 3) = Tetra(remTet, 3);

	newSurNodes(1, 0) = Tetra(remTet, 1);
	newSurNodes(1, 1) = Tetra(remTet, 2);
	newSurNodes(1, 2) = Tetra(remTet, 3);
	newSurNodes(1, 3) = Tetra(remTet, 0);

	newSurNodes(2, 0) = Tetra(remTet, 2);
	newSurNodes(2, 1) = Tetra(remTet, 3);
	newSurNodes(2, 2) = Tetra(remTet, 0);
	newSurNodes(2, 3) = Tetra(remTet, 1);

	newSurNodes(3, 0) = Tetra(remTet, 3);
	newSurNodes(3, 1) = Tetra(remTet, 0);
	newSurNodes(3, 2) = Tetra(remTet, 1);
	newSurNodes(3, 3) = Tetra(remTet, 2);

	Vector3i a; // 新しい面候補のノードを格納する行列
	Vector3i b; // 削除した面のノードを格納する行列
	t_MatrixX_i SurfacePast; // 更新するSurfaceを退避させる行列
	VectorXi SurToTetPast; // 更新するSurToTetを退避させる行列
	// 新しい面候補が削除した面と一致しないならば
	// 面の法線ベクトルが四面体の内側になるように
	// ノードを配列しなおしてSurfaceに追加
	for (int i = 0; i < 4; i++) {
		a = newSurNodes.block(i, 0, 1, 3).transpose();
		bool newSurFlag = true;
		for (int j = 0; j < remSurNum; j++) {
			b = remSurNodes.block(j, 0, 1, 3).transpose();
			if (Compare3i(a, b))
				newSurFlag = false;
		}
		if (newSurFlag) {
			t_Vector3_f v1, v2, v3, v4;
			int temp1, temp2;
			temp1 = a(1);
			temp2 = a(0);
			v1 = InitPos.row(temp1).transpose()
					- InitPos.row(temp2).transpose();
			temp1 = a(2);
			temp2 = a(0);
			v2 = InitPos.row(temp1).transpose()
					- InitPos.row(temp2).transpose();
			temp1 = newSurNodes(i, 3);
			temp2 = a(0);
			v3 = InitPos.row(temp1).transpose()
					- InitPos.row(temp2).transpose();
			v4 = v1.cross(v2);
			t_f naiseki = v3.transpose() * v4;
			if (naiseki < 0) {
				int buf;
				buf = a(1);
				a(1) = a(2);
				a(2) = buf;
			}
			SurfacePast.resize(SurNum, 3);
			SurfacePast = Surface;
			SurToTetPast.resize(SurNum);
			SurToTetPast = SurToTet;
			++SurNum;
			Surface.resize(SurNum, 3);
			Surface.block(0, 0, SurNum - 1, 3) = SurfacePast;
			Surface.block(SurNum - 1, 0, 1, 3) = a.transpose();

			int newTet = Node3ToTet((int) a(0), (int) a(1), (int) a(2));
			SurToTet.resize(SurNum);
			SurToTet.head(SurNum - 1) = SurToTetPast;
			SurToTet(SurNum - 1) = newTet;
			++TetToSur(newTet, 0);
			TetToSur(newTet, TetToSur(newTet, 0)) = SurNum - 1;
		}
	}

	//FloatNodeListの更新
	for(int i=0; i<4; i++){
		int node = Tetra(remTet,i);
		vector<int>::iterator end_it = remove(NodeToTet[node].begin(),NodeToTet[node].end(),remTet);
		NodeToTet[node].erase(end_it,NodeToTet[node].end());
		if(NodeToTet[node].empty()){
			FloatNodeList.push_back(node);
		}
	}

	return EXIT_SUCCESS;
}

void	FEM::MakeCuboidModelA(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz){
	// InitPosの作成
	int PosNumA = (divx+1)*(divy+1)+divx*divy;
	int PosNumB = divx*(divy+1)+divy*(divx+1)+divx*divy;
	PosNum = (divz+1)*PosNumA+divz*PosNumB;
	InitPos.resize(PosNum,3);
	t_f ddx = w / (t_f)divx;
	t_f ddy = d / (t_f)divy;
	t_f ddz = h / (t_f)divz;
	t_f x0 = x - w*0.5;
	t_f y0 = y - d*0.5;
	t_f z0 = z - h*0.5;

	int n, n0;
	t_f zplane;
	// 底面(=typeA)の頂点を作成
	n0 = 0;
	zplane = z0;
	for(int i=0; i<divx+1; i++){
		n = i+n0;
		InitPos(n,0) = ddx*i+x0;
		InitPos(n,1) = y0;
		InitPos(n,2) = zplane;
	}
	for(int i=0; i<divy; i++){
		for(int j=0; j<divx; j++){
			n = n0+divx+1+(2*divx+1)*i+j;
			InitPos(n,0) = 0.5*ddx+ddx*j+x0;
			InitPos(n,1) = 0.5*ddy+ddy*i+y0;
			InitPos(n,2) = zplane;
		}
		for(int j=0; j<divx+1; j++){
			n = n0+divx+1+(2*divx+1)*i+divx+j;
			InitPos(n,0) = ddx*j+x0;
			InitPos(n,1) = ddy*(i+1)+y0;
			InitPos(n,2) = zplane;
		}
	}
	// 底面より上の面の頂点を作成
	for(int zp=0; zp<divz; zp++){
		// 面typeB
		n0 = PosNumA+(PosNumA+PosNumB)*zp;
		zplane = 0.5*ddz+ddz*zp+z0;
		for(int i=0; i<divx; i++){
			n = n0+i;
			InitPos(n,0) = 0.5*ddx+ddx*i+x0;
			InitPos(n,1) = y0;
			InitPos(n,2) = zplane;
		}
		for(int i=0; i<divy; i++){
			for(int j=0; j<2*divx+1; j++){
				n = n0+divx+(3*divx+1)*i+j;
				InitPos(n,0) = 0.5*ddx*j+x0;
				InitPos(n,1) = 0.5*ddy+ddy*i+y0;
				InitPos(n,2) = zplane;
			}
			for(int j=0; j<divx; j++){
				n = n0+divx+(3*divx+1)*i+2*divx+1+j;
				InitPos(n,0) = 0.5*ddx+ddx*j+x0;
				InitPos(n,1) = ddy*(i+1)+y0;
				InitPos(n,2) = zplane;
			}
		}
		// 面typeA
		n0 = PosNumA+(PosNumA+PosNumB)*zp+PosNumB;
		zplane = ddz*(zp+1)+z0;
		for(int i=0; i<divx+1; i++){
			n = i+n0;
			InitPos(n,0) = ddx*i+x0;
			InitPos(n,1) = y0;
			InitPos(n,2) = zplane;
		}
		for(int i=0; i<divy; i++){
			for(int j=0; j<divx; j++){
				n = n0+divx+1+(2*divx+1)*i+j;
				InitPos(n,0) = 0.5*ddx+ddx*j+x0;
				InitPos(n,1) = 0.5*ddy+ddy*i+y0;
				InitPos(n,2) = zplane;
			}
			for(int j=0; j<divx+1; j++){
				n = n0+divx+1+(2*divx+1)*i+divx+j;
				InitPos(n,0) = ddx*j+x0;
				InitPos(n,1) = ddy*(i+1)+y0;
				InitPos(n,2) = zplane;
			}
		}
	}
	// Hexaの作成(Tetra作成の前準備)
	int HexaNum = divx*divy*divz;
	t_MatrixX_f Hexa(HexaNum,15);
	int hCount = 0;
	for(int i=0; i<divz; i++){
		for(int j=0; j<divy; j++){
			for(int k=0; k<divx; k++){
				hCount = divx*divy*i + divx*j + k;
				Hexa(hCount, 0) = (PosNumA+PosNumB)*i+(2*divx+1)*j+k;
				Hexa(hCount, 1) = Hexa(hCount,0)+1;
				Hexa(hCount, 2) = Hexa(hCount,0)+(2*divx+1)+1;
				Hexa(hCount, 3) = Hexa(hCount,0)+2*divx+1;
				Hexa(hCount, 4) = Hexa(hCount,0)+PosNumA+PosNumB;
				Hexa(hCount, 5) = Hexa(hCount,1)+PosNumA+PosNumB;
				Hexa(hCount, 6) = Hexa(hCount,2)+PosNumA+PosNumB;
				Hexa(hCount, 7) = Hexa(hCount,3)+PosNumA+PosNumB;
				Hexa(hCount, 8) = PosNumA+(PosNumA+PosNumB)*i+(3*divx+1)*j+divx-1+2*(k+1);
				Hexa(hCount, 9) = Hexa(hCount,0)+divx+1;
				Hexa(hCount,10) = Hexa(hCount,8)-(divx+1)-k;
				Hexa(hCount,11) = Hexa(hCount,8)+1;
				Hexa(hCount,12) = Hexa(hCount,8)+(2*divx+1)-2*(k+1)+k+1;
				Hexa(hCount,13) = Hexa(hCount,8)-1;
				Hexa(hCount,14) = Hexa(hCount,9)+PosNumA+PosNumB;
			}
		}
	}

	// Tetraの作成
	TetNum = 24*HexaNum;
	Tetra.resize(TetNum,4);
	int hexaToTet[24][4] = {
	        {0,1,9,8,}, {1,2,9,8,}, {2,3,9,8,}, {3,0,9,8,},
	        {0,1,10,8,}, {1,5,10,8,}, {5,4,10,8,}, {4,0,10,8,},
	        {1,2,11,8,}, {2,6,11,8,}, {6,5,11,8,}, {5,1,11,8,},
	        {2,3,12,8,}, {3,7,12,8,}, {7,6,12,8,}, {6,2,12,8,},
	        {3,0,13,8,}, {0,4,13,8,}, {4,7,13,8,},  {7,3,13,8,},
	        {4,5,14,8,}, {5,6,14,8,}, {6,7,14,8,},  {7,4,14,8,},
	};
	for(int i=0; i<HexaNum; i++){
		for(int j=0; j<24; j++){
			for(int k=0; k<4; k++){
				Tetra(24*i+j,k) = Hexa(i,hexaToTet[j][k]);
			}
		}
	}
	Pos.resize(PosNum,3);
	Pos = InitPos;
}

void	FEM::MakeCuboidModelB(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz){
	cout << "MakeCuboidModelB" << endl;
	// InitPosの作成
	PosNum = (divx+1)*(divy+1)*(divz+1);
	InitPos.resize(PosNum,3);
	t_f ddx = w / (t_f)divx;
	t_f ddy = d / (t_f)divy;
	t_f ddz = h / (t_f)divz;
	t_f x0 = x - w*0.5;
	t_f y0 = y - d*0.5;
	t_f z0 = z - h*0.5;
	int n;
	for(int i=0; i<divz+1; i++){
		for(int j=0; j<divy+1; j++){
			for(int k=0; k<divx+1; k++){
				n = (divy+1)*(divx+1)*i+(divx+1)*j+k;
				InitPos(n,0) = ddx*k + x0;
				InitPos(n,1) = ddy*j + y0;
				InitPos(n,2) = ddz*i + z0;
			}
		}
	}

	// Hexaの作成(Tetra作成の前準備)
	int HexaNum = divx*divy*divz;
	t_MatrixX_f Hexa(HexaNum,8);
	unsigned long hexaxyz[HexaNum];
	int hCount = 0;
	for(int i=0; i<divz; i++){
		for(int j=0; j<divy; j++){
			for(int k=0; k<divx; k++){
				for(int l=0; l<2; l++){
					Hexa(hCount, 4*l) = (divx+1)*(divy+1)*(i+l)+(divx+1)*j+k;
					Hexa(hCount, 4*l+1) = Hexa(hCount, 4*l)+1;
					Hexa(hCount, 4*l+2) = Hexa(hCount, 4*l)+divx+2;
					Hexa(hCount, 4*l+3) = Hexa(hCount, 4*l)+divx+1;
				}
				hexaxyz[hCount] = i+j+k;
				++hCount;
			}
		}
	}

	// Tetraの作成
	TetNum = 5*HexaNum;
	Tetra.resize(TetNum,4);
	int hexaToTet[2][5][4] = {
			{{4,5,6,1,},{4,6,7,3,},{4,6,1,3,},{4,1,3,0,},{6,2,1,3,},},
			{{0,1,2,5,},{0,2,3,7,},{0,2,5,7,},{0,5,7,4,},{2,6,5,7,},}
	};

	for(int i=0; i<HexaNum; i++){
		for(int j=0; j<5; j++){
			for(int k=0; k<4; k++){
				Tetra(5*i+j,k) = Hexa(i,hexaToTet[(hexaxyz[i])%2][j][k]);
			}
		}
	}

	Pos.resize(PosNum,3);
	Pos = InitPos;
	cout << "end MakeCuboidModelB" << endl;

}

int FEM::CollisionDetection(const t_Vector3_f& toolPos, t_Vector3_f& toolForce) {
	pthread_mutex_lock(&mutex);
	cout << "-CollisionDetection()" << endl;
	t_Vector3_f distVec;
	t_f dist;
	int CollSurNum=0;
	CalcSurfaceCenter();
	for (int i = 0; i < SurNum; i++) {
		distVec = toolPos - SurCenter.row(i).transpose();
		dist = distVec.norm();
		if (dist < SurRad(i)) {
			int remTet = SurToTet(i);
			if (RemTetFlag(remTet) == AsIs) {
				RemTetQue.push(remTet);
				toolForce = distVec/distVec.norm()/2.0;
				++CollSurNum;
			}
		}
	}
	if(CollSurNum==0)
		toolForce = t_Vector3_f::Zero();
	cout << " end of CollisionDetection()" << endl;
	pthread_mutex_unlock(&mutex);
	return EXIT_SUCCESS;
}



bool FEM::Compare3i(const Vector3i& a, const Vector3i& b) {
	if (a(0) - b(0) + a(1) - b(1) + a(2) - b(2) == 0)
		return true;
	if (a(0) - b(1) + a(1) - b(2) + a(2) - b(0) == 0)
		return true;
	if (a(0) - b(2) + a(1) - b(0) + a(2) - b(1) == 0)
		return true;
	if (a(0) - b(0) + a(1) - b(2) + a(2) - b(1) == 0)
		return true;
	if (a(0) - b(2) + a(1) - b(1) + a(2) - b(0) == 0)
		return true;
	if (a(0) - b(1) + a(1) - b(0) + a(2) - b(2) == 0)
		return true;
	return false;
}

int FEM::Node3ToTet(int i, int j, int k) {
	vector<int>::iterator iti = NodeToTet[i].begin();
	while (iti != NodeToTet[i].end()) {
		vector<int>::iterator itj = NodeToTet[j].begin();
		while (itj != NodeToTet[j].end()) {
			if (*iti == *itj) {
				vector<int>::iterator itk = NodeToTet[k].begin();
				while (itk != NodeToTet[k].end()) {
					if (*iti == *itk && RemTetFlag(*iti) == AsIs) return *iti;
					++itk;
				}
			}
			++itj;
		}
		++iti;
	}
	return -1;
}


void FEM::ReadConfig(const char* confFilePath){
	ifstream conf(confFilePath);
	if(!conf){
		cout << confFilePath << ": cannot open." << endl;
		abort();
	}
	string line,tag,value;
	stringstream ss;

	while(getline(conf,line)){
		if(strstr(line.c_str(),"#") == NULL){
			ss.clear();
			ss.str("");
			ss << line;
			ss >> tag >> value;
			if(tag=="MeshFilePath")	MeshFilePath = value;
//			if(tag=="Young")	material.young = atof(value.c_str());
//			if(tag=="Poisson")	material.poisson = atof(value.c_str());
			if(tag=="Zcontact")	zcontact = atof(value.c_str());
			if(tag=="Zfixed")	 zfixed = atof(value.c_str());
			if(tag=="FixedNodeList" && FixedNodeList.rows()<=0){
				int num;
				num = atoi(value.c_str());
				FixedNodeList.resize(num);
				for(int i=0; i<num; i++){
					ss >> value;
					FixedNodeList(i) = atoi(value.c_str());
				}
				cout << "FixedNodeList" << endl;
				cout << FixedNodeList.transpose() << endl;
			}
			if(tag=="ContactNodeList" && ContactNodeList.rows()<=0){
				int num;
				num = atoi(value.c_str());
				ContactNodeList.resize(num);
				for(int i=0; i<num; i++){
					ss >> value;
					ContactNodeList(i) = atoi(value.c_str());
				}
				cout << "ContactNodeList" << endl;
				cout << ContactNodeList.transpose() << endl;
			}
		}
	}
	conf.close();
}

void FEM::updateDrawData(){
	pthread_mutex_lock(&mutex);
	drawData.vertex = Pos;
	drawData.face = Surface;
	drawData.surToTet = SurToTet;
	drawData.sigma = Sigma;
	pthread_mutex_unlock(&mutex);
}

void FEM::CalcPos(const t_Vector3_f& Translation, const t_Quaternion_f Rotation){
	t_Quaternion_f InitPosQ, PosQ;
	Trans =  TransWorld + Translation;
	Rot = RotWorld * Rotation ;
	for(int i=0; i<PosNum; i++){
		InitPosQ = t_Quaternion_f(0, InitPos(i,0), InitPos(i,1), InitPos(i,2));
		PosQ = Rot * InitPosQ * Rot.inverse();
		Pos.row(i) = PosQ.vec().transpose() + Trans.transpose();
	}
}
