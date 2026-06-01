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
#include "Log.h"
#include "GetTimeofDay.h"
#include "StiffnessWarpingFEM.h"
#include <Eigen/Geometry>
#include "CGSolver.h"
#include "define.h"

using namespace std;
using namespace Eigen;
using Eigen::MatrixXd;
using Eigen::MatrixXf;
using Eigen::Matrix4d;

StiffnessWarpingFEM::StiffnessWarpingFEM(const char* confFilePath):FEM(confFilePath) {
	Re = new Matrix<t_f,12,12>[TetNum];
	for(int i=0; i<TetNum; i++)
		Re[i] = Matrix<t_f,12,12,RowMajor>::Identity();

}

StiffnessWarpingFEM::StiffnessWarpingFEM(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz, const char* dummy)
	:FEM(w,d,h,x,y,z,divx,divy,divz,dummy){
	Re = new Matrix<t_f,12,12>[TetNum];
	for(int i=0; i<TetNum; i++)
		Re[i] = Matrix<t_f,12,12,RowMajor>::Identity();

}


StiffnessWarpingFEM::~StiffnessWarpingFEM() {
	delete[] Re;
}


void StiffnessWarpingFEM::UpdateRotAndK(bool movingAverage){

	// 回転行列の作成
#pragma omp parallel
{
	t_Vector3_f com, initCom, p[4], q[4], eigenvalue;
	t_Matrix3_f Apq, A, P,D,S,Sinv,R;
	AngleAxis<t_f> a;
	t_Matrix3_f Rprev;
	a.fromRotationMatrix(R);

	t_Quaternion_f *Qprev, *Qnow, Qt;


#pragma omp for
	for(int i=0; i<TetNum; i++){
		com = t_Vector3_f::Zero();
		for(int j=0; j<4; j++)
			com += Pos.row((int)Tetra(i,j));
		com /= 4.0;
		for(int j=0; j<4; j++)
			p[j] = Pos.row((int)Tetra(i,j)).transpose() - com;
		initCom = t_Vector3_f::Zero();
		for(int j=0; j<4; j++)
			initCom += InitPos.row((int)Tetra(i,j));
		initCom /= 4.0;
		for(int j=0; j<4; j++)
			q[j] = InitPos.row((int)Tetra(i,j)).transpose() - initCom;
		Apq = t_Matrix3_f::Zero();
		for(int j=0; j<4; j++)
			Apq += p[j]*q[j].transpose();
		A = Apq.transpose() * Apq;
		SelfAdjointEigenSolver<t_Matrix3_f> eigensolver(A);
		if (eigensolver.info() != Success) {
			R = A;
		}else{
			eigenvalue = eigensolver.eigenvalues();
			P = eigensolver.eigenvectors();
			D = t_Matrix3_f::Zero();
			D(0,0) = sqrt((t_f)eigenvalue(0));
			D(1,1) = sqrt((t_f)eigenvalue(1));
			D(2,2) = sqrt((t_f)eigenvalue(2));
			S = P*D*P.transpose();
			Sinv = S.inverse();
			R = Apq*Sinv;
		}


		// slerpによる移動平均
		if(movingAverage){
			Rprev = Re[i].block(0,0,3,3);
			a.fromRotationMatrix(Rprev);
			a.fromRotationMatrix(R);

			Qprev = new t_Quaternion_f(a);
			Qnow = new t_Quaternion_f(a);


			Qt = Qprev->slerp(0.5, *Qnow);
			R = Qt.toRotationMatrix();
		}

		// Stiffness Warpingの効果を消して
		// 線形弾性体の解が欲しい場合
		// （例えば、解を比較したいとき）
		// 以下のコメントアウトを外す
		//R = t_Matrix3_f::Identity();

		Re[i].block(0,0,3,3) = R;
		Re[i].block(3,3,3,3) = R;
		Re[i].block(6,6,3,3) = R;
		Re[i].block(9,9,3,3) = R;

	}
}

	// 全体剛性マトリクスの作成
	K.resize(PosNum * 3, PosNum * 3);

	unsigned int FreeNodes = SurfaceNodes + InternalNodes;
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

	SparseMatrix<t_f> *KTMP;
	KTMP = new SparseMatrix<t_f> [threads];
	for (int i = 0; i < threads; i++) {
		KTMP[i].resize(PosNum * 3, PosNum * 3);
	}

#pragma omp parallel
{
	vector<T> tList_K;
	tList_K.reserve(4*4*3*3*TetNum/threads);
	t_Matrix12_f KeTmp;
#ifdef _OPENMP
	int id=omp_get_thread_num();
#else
	int id = 0;
#endif
#pragma omp for
	for(int element=0; element<TetNum; element++) {
		// 破壊された要素の剛性マトリクスはマージしない
		if(RemTetFlag(element) == Removed) continue;
		KeTmp = Re[element]*Ke[element]*Re[element].transpose();
		for(int i=0; i<4; i++)
			for(int j=0; j<4; j++)
				for(int l=0; l<3; l++)
					for(int m=0; m<3; m++)
						tList_K.push_back(
								T(Tetra(element,i)*3+l,
										Tetra(element,j)*3+m,
										KeTmp(i*3+l, j*3+m))
										);
	}
	KTMP[id].setFromTriplets(tList_K.begin(), tList_K.end());
}

	for (int i = 0; i < threads; i++)
		K += KTMP[i];

	delete[] KTMP;


	// 外力オフセットの作成
	f0 = t_VectorX_f::Zero(3*PosNum);
	t_VectorX_f *f0TMP;
	f0TMP = new t_VectorX_f[threads];
	for(int i=0; i<threads; i++)
		f0TMP[i] = t_VectorX_f::Zero(3*PosNum);

#pragma omp parallel
{
#ifdef _OPENMP
	int id=omp_get_thread_num();
#else
	int id = 0;
#endif
	Matrix<t_f,12,1> f0tmp;
	Matrix<t_f,12,1> x0;
#pragma omp for
	for(int i=0; i<TetNum; i++){
		// 破壊された要素に対しては計算を行わない
		if(RemTetFlag(i) == Removed) continue;
		for(int j=0; j<4; j++)
			x0.block(3*j,0,3,1) = InitPos.row((int)Tetra(i,j)).transpose();
		f0tmp = -Re[i]*Ke[i]*x0;
		for(int j=0; j<4; j++)
			f0TMP[id].block(3*(int)Tetra(i,j),0,3,1) += f0tmp.block(3*j,0,3,1);
	}
}
	for (int i=0; i<threads; i++)
		f0 += f0TMP[i];

	delete [] f0TMP;

}

void StiffnessWarpingFEM::UcontactDisplacement(const t_Vector3_f& disp) {

	//表面、内部、固定ノードの順にソートする
	Status = VectorXi::Zero(PosNum); //表面:1, 内部:0, 固定:2
	USort = VectorXi::Zero(PosNum);
	InvUSort = VectorXi::Zero(PosNum);

	//まずはすべてを内部ノードに設定して、上書きしていく
	for (int i = 0; i < PosNum; i++)
		Status(i) = InternalFlag;

	//表面ノードの設定
	for (int i = 0; i < SurNum; i++) {
		for (int j = 0; j < 3; j++)
			Status(Surface(i, j)) = SurfaceFlag;
	}
	SurfaceNodes = Status.sum() / SurfaceFlag;

	// 浮遊ノードの設定
	// StatusをFixedFlagにしてしまう
	// 固定点として境界条件を設定される
	for(int i=0; i<FloatNodeList.size(); i++){
		Status(FloatNodeList[i]) = FixedFlag;
	}

	//強制変位点の探索
	DupNodes = 0;
	ContactNodes = 0;

	t_VectorX_f f = t_VectorX_f::Zero(3*PosNum);
	t_Vector3_f xtmp,xnew;
	AngleAxis<t_f> *a;
	t_Matrix3_f RX, RY, RZ;
	for (int i = 0; i < PosNum; i++) {
		// 強制変位点
		if (InitPos(i, 2) >= 0.106) {
			// 並進変位を与える場合の処理
			u(i * 3 + 0) = disp(0);
			u(i * 3 + 1) = disp(1);
			u(i * 3 + 2) = disp(2);

			// 回転変位を与える場合の処理
//			t_f phy = disp(0);
//			t_f th = disp(1);
//			t_f xsi = disp(2);
//			xtmp(0) = InitPos(i,0);
//			xtmp(1) = InitPos(i,1);
//			xtmp(2) = InitPos(i,2);
//			a = new AngleAxis<t_f>(th,t_Vector3_f(0,1,0));
//			RY = a->toRotationMatrix();
//			a = new AngleAxis<t_f>(phy,t_Vector3_f(1,0,0));
//			RX = a->toRotationMatrix();
//			a = new AngleAxis<t_f>(xsi,t_Vector3_f(0,1,0));
//			RZ = a->toRotationMatrix();
//			xnew = RZ*RX*RY*xtmp;
//			u(i * 3 + 0) = xnew(0) - xtmp(0);
//			u(i * 3 + 1) = xnew(1) - xtmp(1);
//			u(i * 3 + 2) = xnew(2) - xtmp(2);
		}
		// 固定点
		else if(InitPos(i,2) > 0.0199){
			u(i * 3 + 0) = 0;
			u(i * 3 + 1) = 0;
			u(i * 3 + 2) = 0;
		}
		// 浮遊ノード
		else if(Status(i) == FixedFlag){
			u(i * 3 + 0) = 0;
			u(i * 3 + 1) = 0;
			u(i * 3 + 2) = 0;
		}
		else{
			// 強制変位点でなければ次のループへ
			// 重力を考慮する場合、次のコメントアウトを外す
			f(i*3+2) = -9.8 * mass(i);
			continue;
		}
		// 強制変位点ならばフラグを書き換える
		if (Status(i) == SurfaceFlag)
			++DupNodes;
		Status(i) = ContactFlag;
		++ContactNodes;
	}


	SurfaceNodes = SurfaceNodes - DupNodes;
	InternalNodes = PosNum - ContactNodes - SurfaceNodes;

	int con = 0, in = 0, sur = 0;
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
		}
	}

	// 剛性マトリクスの並べ替え
	DivideKMatrix();

	// u_contactの作成
	u_contact.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++)
		u_contact.block(3*i,0,3,1) = u.block(3*(int)InvUSort(i),0,3,1);

	// u_freeの作成
	u_free = t_VectorX_f::Zero((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		u_free.block(3*i,0,3,1) = u.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	// x_contactの作成
	x_contact.resize(ContactNodes*3);
	x_contact_buf.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++){
		x_contact.block(3*i,0,3,1) = InitPos.row((int)InvUSort(i)).transpose() + u_contact.block(3*i,0,3,1);
		x_contact_buf.block(3*i,0,3,1) = Pos.row((int)InvUSort(i)).transpose();
	}

	// x_freeの作成
	x_free.resize((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		x_free.block(3*i,0,3,1) = InitPos.row((int)InvUSort(ContactNodes+i)).transpose() + u_free.block(3*i,0,3,1);

	// f_freeの作成
	f_free.resize((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		f_free.block(3*i,0,3,1) = f.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	// v_freeの作成
	v_free = t_VectorX_f::Zero((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		v_free.block(3*i,0,3,1) = v.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	// f0_contactの作成
	f0_contact.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++)
		f0_contact.block(3*i,0,3,1) = f0.block(3*(int)InvUSort(i),0,3,1);

	// f0_freeの作成
	f0_free.resize((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		f0_free.block(3*i,0,3,1) = f0.block(3*(int)InvUSort(ContactNodes+i),0,3,1);
}


void StiffnessWarpingFEM::UcontactDisplacement(bool mouseState, const t_Vector3_f& mousePos){


	//表面、内部、固定ノードの順にソートする
	Status = VectorXi::Zero(PosNum); //表面:1, 内部:0, 固定:2
	USort = VectorXi::Zero(PosNum);
	InvUSort = VectorXi::Zero(PosNum);

	//まずはすべてを内部ノードに設定して、上書きしていく
	for (int i = 0; i < PosNum; i++)
		Status(i) = InternalFlag;

	//表面ノードの設定
	for (int i = 0; i < SurNum; i++) {
		for (int j = 0; j < 3; j++)
			Status(Surface(i, j)) = SurfaceFlag;
	}
	SurfaceNodes = Status.sum() / SurfaceFlag;

	// 浮遊ノードの設定
	// StatusをFixedFlagにしてしまう
	// 固定点として境界　　条件を設定される
	for(int i=0; i<FloatNodeList.size(); i++){
		Status(FloatNodeList[i]) = FixedFlag;
	}

	//強制変位点の探索
	DupNodes = 0;
	ContactNodes = 0;

	t_VectorX_f f = t_VectorX_f::Zero(3*PosNum);
	t_Vector3_f xtmp,xnew;
	AngleAxis<t_f> *a;
	t_Matrix3_f RX, RY, RZ;
	for (int i = 0; i < PosNum; i++) {
		// 固定点
//		if(InitPos(i,2) > 0.0199){
		if(InitPos(i,2) < -0.011){
			u(i * 3 + 0) = 0;
			u(i * 3 + 1) = 0;
			u(i * 3 + 2) = 0;
		}
		// 浮遊ノード
		else if(Status(i) == FixedFlag){
			u(i * 3 + 0) = 0;
			u(i * 3 + 1) = 0;
			u(i * 3 + 2) = 0;
		}
		else{
			// 強制変位点でなければ次のループへ
			// 重力を考慮する場合、次のコメントアウトを外す
//			f(i*3+2) = -9.8 * mass(i);
			continue;
		}
		// 強制変位点ならばフラグを書き換える
		if (Status(i) == SurfaceFlag)
			++DupNodes;
		Status(i) = ContactFlag;
		++ContactNodes;

	}


	// Collision Detectorからの接触条件を取り込む
//	for(int i=0;i<RegisteredCollisionPair;++i){
//		for(int j=0;j<Collision[i].num_collision;++j){
//			int node;
//			t_Vector3_f tmp;
//			node=Collision[i].ContactNodes(j);
//			if(Status(node)==SurfaceFlag) ++DupNodes;
//			Status(node)=ContactFlag;
//			tmp=Collision[i].ContactPos.row(j)-InitPos.row(node);
//			//u.block(node*3,0,3,1) << tmp.block(0,0,3,1);
//			u(node*3+0)=tmp(0);
//			u(node*3+1)=tmp(1);
//			u(node*3+2)=tmp(2);
//			cout << endl;
//			cout <<"POSs="<<Collision[i].ContactPos.row(j) << ", " << InitPos.row(node) << endl;
//			cout << "u=" << u.block(3*node,0,3,1) << endl;
//			cout << "tmp=" << tmp.transpose() << endl;
//			cout << "node=" << node << endl;
//			++ContactNodes;
//		}
//	}

//	cout << "NNNNUM COLLISION" << Collision[0].num_collision << endl;
//	if(Collision[0].num_collision>0){
//		for(volatile int i=0;i<Collision[0].num_collision;++i){
//			int node;
//			t_Vector3_f tmp;
//			node=Collision[0].ContactNodes(i);
//
//			cout << "node=" << node << endl;
//			if(Status(node)==SurfaceFlag) ++DupNodes;
//			Status(node)=ContactFlag;
//			tmp=Collision[0].ContactPos.row(i)-InitPos.row(node);
//			u.block(node*3,0,3,1) << tmp.block(0,0,3,1);
//							//u(node*3+0)=0.;
//							//u(node*3+1)=0.;
//			//				u(node*3+2)=-0.005;
//			cout << endl;
//			cout <<"POSs="<<Collision[0].ContactPos.row(i) << ", " << InitPos.row(node) << endl;
//			cout << "u=" << u.block(3*node,0,3,1) << endl;
//			cout << "tmp=" << tmp.transpose() << endl;
//
//			++ContactNodes;
//		}
//	}

//	int fnode=6185;
//	if(Status(fnode)==SurfaceFlag) ++DupNodes;
//	Status(fnode)=ContactFlag;
//	u(fnode*3+0)=0;
//	u(fnode*3+1)=0.;
//	u(fnode*3+2)=0.01;
//	++ContactNodes;


	// クリックによる境界条件
	if(mouseState){
		for(int i=0; i<holdNode.rows(); i++){
			int hn = holdNode(i);
			if(Status(hn) != FixedFlag && Status(hn) != ContactFlag){
				u.block(3*hn,0,3,1) = uClick.block(3*i,0,3,1)+mousePos-posClick;
				// 強制変位点ならばフラグを書き換える
				if (Status(hn) == SurfaceFlag)
					++DupNodes;
				Status(hn) = ContactFlag;
				++ContactNodes;
			}
		}
	}




	SurfaceNodes = SurfaceNodes - DupNodes;
	InternalNodes = PosNum - ContactNodes - SurfaceNodes;

	int con = 0, in = 0, sur = 0;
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
		}
	}

	// 剛性マトリクスの並べ替え
	DivideKMatrix();


	// u_contactの作成
	u_contact.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++)
		u_contact.block(3*i,0,3,1) = u.block(3*(int)InvUSort(i),0,3,1);

	// u_freeの作成
	u_free = t_VectorX_f::Zero((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		u_free.block(3*i,0,3,1) = u.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	// x_contactの作成
	x_contact.resize(ContactNodes*3);
	x_contact_buf.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++){
		x_contact.block(3*i,0,3,1) = InitPos.row((int)InvUSort(i)).transpose() + u_contact.block(3*i,0,3,1);
		x_contact_buf.block(3*i,0,3,1) = Pos.row((int)InvUSort(i)).transpose();
	}

	// x_freeの作成
	x_free.resize((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		x_free.block(3*i,0,3,1) = InitPos.row((int)InvUSort(ContactNodes+i)).transpose() + u_free.block(3*i,0,3,1);

	// f_freeの作成
	f_free.resize((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		f_free.block(3*i,0,3,1) = f.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	// v_freeの作成
	v_free = t_VectorX_f::Zero((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		v_free.block(3*i,0,3,1) = v.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	// f0_contactの作成
	f0_contact.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++)
		f0_contact.block(3*i,0,3,1) = f0.block(3*(int)InvUSort(i),0,3,1);

	// f0_freeの作成
	f0_free.resize((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		f0_free.block(3*i,0,3,1) = f0.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

}


int	StiffnessWarpingFEM::UfreeDisplacement(){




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

	x_free.resize((SurfaceNodes + InternalNodes)*3);
	t_VectorX_f x_tmp((SurfaceNodes + InternalNodes)*3);
	x_tmp = f_free - f0_free - Kfc * x_contact;
	x_free = solver.solve(x_tmp);
	if (solver.info() != Success) {
		cout << "solving failed" << endl;
		return EXIT_FAILURE;
	}

	pthread_mutex_lock(&mutex);
	//ノードの現在位置の更新
	for (int i = 0; i < PosNum; i++) {
		if (USort(i) < ContactNodes){
			u.block(3*i,0,3,1) = u_contact.block(3*(int)USort(i),0,3,1);
			Pos.row(i) = x_contact.block(3*(int)USort(i),0,3,1).transpose();
		}
		else if (USort(i) < (ContactNodes + SurfaceNodes + InternalNodes)){
			u.block(3*i,0,3,1) = u_free.block(3*(int)(USort(i)-ContactNodes),0,3,1);
			Pos.row(i) = x_free.block(3*(int)(USort(i)-ContactNodes),0,3,1).transpose();
		}
	}
	pthread_mutex_unlock(&mutex);
	return EXIT_SUCCESS;
}

int	StiffnessWarpingFEM::UfreeDispDynamic(t_f dt){

	// 連立方程式の係数行列
	vector<T> tList_A;
	SparseMatrix<t_f> A((PosNum-ContactNodes)*3,(PosNum-ContactNodes)*3);
	tList_A.reserve((PosNum-ContactNodes)*3);
	tList_A.clear();
	for(int i=0; i<PosNum-ContactNodes; i++)
		for(int j=0; j<3; j++)
			tList_A.push_back(T(3*i+j,3*i+j,(1+alpha*dt)*mass(InvUSort(ContactNodes+i))));
	A.setFromTriplets(tList_A.begin(),tList_A.end());
	A += dt*(beta+dt)*Kff;

	// 連立方程式の右辺ベクトル
	t_VectorX_f y((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++){
		for(int j=0; j<3; j++){
			y(3*i+j) = mass((int)InvUSort(ContactNodes+i))*v_free(3*i+j);
		}
	}
	t_VectorX_f v_contact(ContactNodes*3);
	v_contact = (x_contact - x_contact_buf)/dt;
	y = y + dt*(-Kff*x_free - Kfc*x_contact - f0_free + f_free) - dt*(beta+dt)*Kfc*v_contact;


#ifdef GPGPU
	t_f *v_free_ptr = new t_f[(PosNum-ContactNodes)*3];
	for(int i=0;i<(PosNum-ContactNodes)*3;i++) v_free_ptr[i]=v_free(i);
	gpu.Solve(A.valuePtr(),A.outerIndexPtr(),A.innerIndexPtr(),A.rows(),A.nonZeros(),
			y.data(),v_free_ptr);
	v_free.resize((PosNum-ContactNodes)*3);
	for(int j=0; j<(PosNum-ContactNodes)*3; j++) v_free(j) = v_free_ptr[j];
	delete[] v_free_ptr;
#else // not GPGPU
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

	solver.compute(A);
	if (solver.info() != Success) {
		cout << "decomposition failed" << endl;
		return EXIT_FAILURE;
	}

	// 連立方程式の求解
	v_free = solver.solve(y);
	if (solver.info() != Success) {
		cout << "solving failed" << endl;
		return EXIT_FAILURE;
	}


#endif // GPGPU, else

	// x_freeの更新
	x_free += v_free*dt;
	u_free += v_free*dt;

	pthread_mutex_lock(&mutex);
	//ノードの現在位置の更新
	for (int i = 0; i < PosNum; i++) {
		if (USort(i) < ContactNodes){
			u.block(3*i,0,3,1) = u_contact.block(3*(int)USort(i),0,3,1);
			v.block(3*i,0,3,1) = t_Vector3_f::Zero();
			Pos.row(i) = x_contact.block(3*(int)USort(i),0,3,1).transpose();
		}
		else if (USort(i) < (ContactNodes + SurfaceNodes + InternalNodes)){
			u.block(3*i,0,3,1) = u_free.block(3*(int)(USort(i)-ContactNodes),0,3,1);
			v.block(3*i,0,3,1) = v_free.block(3*(int)(USort(i)-ContactNodes),0,3,1);
			Pos.row(i)         = x_free.block(3*(int)(USort(i)-ContactNodes),0,3,1).transpose();
		}
	}
	pthread_mutex_unlock(&mutex);
	return EXIT_SUCCESS;
}

void StiffnessWarpingFEM::ContactForce(t_Vector3_f& force){
	f_contact.resize(ContactNodes * 3);
	f_contact = Kcc * x_contact + Kcf * x_free + f0_contact;
	t_Vector3_f toolForceTmp;
	toolForceTmp << 0,0,0;
	for(int i=0; i<ContactNodes; i++){
		if(InitPos(InvUSort(i),1)>0.14999){ ///todo 0.14999ってなに > させ？
			for(int j=0; j<3; j++)
				toolForceTmp(j) += - f_contact(3*i+j);
		}
	}
	force = toolForceTmp;
}


void StiffnessWarpingFEM::CalcPrincipalStress(){

#ifdef _OPENMP
	int threads=omp_get_max_threads();
#else
	int threads = 1;
#endif

	t_VectorX_f SigmaTMP[threads];
	for (int i = 0; i < threads; i++) {
		SigmaTMP[i].resize(TetNum, 1);
		SigmaTMP[i] = t_VectorX_f::Zero(TetNum);
	}

#pragma omp parallel
{
	Matrix<t_f, 6, 1> stress;
	Matrix<t_f, 12, 1> x, x0;
	int id;
#ifdef _OPENMP
	id=omp_get_thread_num();
#else
	id = 0;
#endif
	t_Matrix3_f S;
	t_Vector3_f pstress;

#pragma omp for
	for (int i = 0; i < TetNum; i++) {
		for (int j=0; j<4; j++)
			x.block(3*j,0,3,1) = Pos.row((int)Tetra(i,j)).transpose();
		for (int j=0; j<4; j++)
			x0.block(3*j,0,3,1) = InitPos.row((int)Tetra(i,j)).transpose();
		stress = DeBe[i] * (Re[i].transpose()*x - x0);
		// 固有値を用いる解法
		S <<
				stress(0), stress(3), stress(5),
				stress(3), stress(1), stress(4),
				stress(5), stress(4), stress(2);
		SelfAdjointEigenSolver<t_Matrix3_f> eigensolver(S);
		pstress = eigensolver.eigenvalues();
		SigmaTMP[id](i) = pstress.maxCoeff();
	}
}

	t_VectorX_f SigmaBuf = t_VectorX_f::Zero(TetNum);
	for (int i = 0; i < threads; i++)
		SigmaBuf += SigmaTMP[i];

	Sigma = SigmaBuf;
}


int StiffnessWarpingFEM::RemoveElement() {
	pthread_mutex_lock(&mutex);

	//	主応力を破壊指標とする
	if(Sigma.rows()>0){
		t_f priStMax;
		for(int i=0; i<TetNum; i++){
			priStMax = 0.5*material[(int)materialID(i)].young;
			if(priStMax<Sigma(i) && RemTetFlag(i)==AsIs){
				RemTetQue.push(i);
			}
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

	pthread_mutex_unlock(&mutex);
	return 1;
}


void StiffnessWarpingFEM::selectHoldNodes(const t_Vector3_f& mousePos, t_f gripRad){
	// posClickの更新
	posClick = mousePos;
	// holdNodeの探索
	t_Vector3_f rel;
	vector<int> holdNodeVec;
	for(int i=0; i<PosNum; i++){
		rel = Pos.row(i).transpose() - posClick;
		if(rel.norm()<=gripRad){
			holdNodeVec.push_back(i);
		}
	}
	// holdNodeの作成
	vector<int>::iterator it = holdNodeVec.begin();
	holdNode = VectorXi::Zero(holdNodeVec.size());
	int count = 0;
	while(it!=holdNodeVec.end()){
		holdNode(count) = *it;
		++it;
		++count;
	}
	// uClickの作成
	uClick = t_VectorX_f::Zero(holdNode.rows()*3);
	for(int i=0; i<holdNode.rows(); i++)
		uClick.block(3*i,0,3,1) = u.block(3*(int)holdNode(i),0,3,1);
}

