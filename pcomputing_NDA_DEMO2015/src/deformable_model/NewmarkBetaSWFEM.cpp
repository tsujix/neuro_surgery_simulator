/*
 * NewmarkBetaStiffnessWarpingFEM.cpp
 *
 *  Created on: 2013/09/26
 *      Author: sase
 */


#include "NewmarkBetaSWFEM.h"

NewmarkBetaSWFEM::NewmarkBetaSWFEM(const char* confFilePath):StiffnessWarpingFEM(confFilePath){
	nBeta = 0.25;
	nGamma = 0.5;
	a = t_VectorX_f::Zero(3*PosNum);
}
NewmarkBetaSWFEM::NewmarkBetaSWFEM(t_f w, t_f d, t_f h, t_f x, t_f y, t_f z, int divx, int divy, int divz, const char* dummy)
:StiffnessWarpingFEM(w,d,h,x,y,z,divx,divy,divz,dummy){
	nBeta = 0.25;
	nGamma = 0.5;
	a = t_VectorX_f::Zero(3*PosNum);
}
NewmarkBetaSWFEM::~NewmarkBetaSWFEM(){

}
void NewmarkBetaSWFEM::UcontactDisplacement(const Vector3d& disp) {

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
	// 固定点として協会条件を設定される
	for(int i=0; i<FloatNodeList.size(); i++){
		Status(FloatNodeList[i]) = FixedFlag;
	}

	//強制変位点の探索
	DupNodes = 0;
	ContactNodes = 0;

	t_VectorX_f f = t_VectorX_f::Zero(3*PosNum);
	for (int i = 0; i < PosNum; i++) {
		// 強制変位点
		if (InitPos(i, 1) >= 0.1499) {
			u(i * 3 + 0) = disp(0);
			u(i * 3 + 1) = disp(1);
			u(i * 3 + 2) = disp(2);
		}
		// 固定点
		else if(InitPos(i,1) <= -0.1499){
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


	// v_free_bufの作成
	v_free_buf = v_free;

	// v_contact_bufの作成
	v_contact_buf.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++)
		v_contact_buf.block(3*i,0,3,1) = v.block(3*(int)InvUSort(i),0,3,1);

	// a_free_bufの作成
	a_free_buf.resize((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		a_free_buf.block(3*i,0,3,1) = a.block(3*(int)InvUSort(ContactNodes+i),0,3,1);

	// a_contact_bufの作成
	a_contact_buf.resize(ContactNodes*3);
	for(int i=0; i<ContactNodes; i++)
		a_contact_buf.block(3*i,0,3,1) = a.block(3*(int)InvUSort(i),0,3,1);

	// x_free_bufの作成
	x_free_buf = x_free;

}

/**
 * @brief 動的FEMを解く
 */
int	NewmarkBetaSWFEM::UfreeDispDynamic(t_f dt){
	vector<T> tList_A;
	SparseMatrix<t_f> A((PosNum-ContactNodes)*3,(PosNum-ContactNodes)*3);
	tList_A.reserve((PosNum-ContactNodes)*3);
	tList_A.clear();
	for(int i=0; i<PosNum-ContactNodes; i++)
		for(int j=0; j<3; j++)
			tList_A.push_back(T(3*i+j,3*i+j,(1+nGamma*alpha*dt)*mass(InvUSort(ContactNodes+i))));
	A.setFromTriplets(tList_A.begin(),tList_A.end());
	A += dt*(nGamma*beta+nBeta*dt)*Kff;

	// Paradiso ソルバを用いる場合
#ifdef INTEL_PARADISO
//	PardisoLLT<SparseMatrix<t_f> > solver;
	PardisoLU<SparseMatrix<t_f> > solver;
#else
	SimplicialLLT<SparseMatrix<t_f> > solver;
#endif

	solver.compute(A);
	if (solver.info() != Success) {
		cout << "decomposition failed" << endl;
		return EXIT_FAILURE;
	}

	t_VectorX_f a_contact = 1.0/(nBeta*dt*dt)*(x_contact-x_contact_buf-dt*v_contact_buf-0.5*(1-2*nBeta)*dt*dt*a_contact_buf);

	// M1fdの作成
	SparseMatrix<t_f> M1fd(3*(PosNum-ContactNodes),3*ContactNodes);
	M1fd = dt*(0.5*(1-2*nBeta)*dt+(1-nGamma)*beta)*Kfc;

	// M2ffの作成
	SparseMatrix<t_f> M2ff(3*(PosNum-ContactNodes),3*(PosNum-ContactNodes));
	vector<T> tList_M2ff;
	tList_M2ff.reserve((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		for(int j=0; j<3; j++)
			tList_M2ff.push_back(T(3*i+j,3*i+j,alpha*(1-nGamma)*dt*mass(InvUSort(ContactNodes+i))));
	M2ff.setFromTriplets(tList_M2ff.begin(), tList_M2ff.end());
	M2ff += dt*(0.5*(1-2*nBeta)*dt+(1-nGamma)*beta)*Kff;

	// M2fdの作成
	SparseMatrix<t_f> M2fd(3*(PosNum-ContactNodes),3*ContactNodes);
	M2fd = dt*(0.5*(1-2*nBeta)*dt+(1-nGamma)*beta)*Kfc;

	// M3ffの作成
	SparseMatrix<t_f> M3ff(3*(PosNum-ContactNodes),3*(PosNum-ContactNodes));
	vector<T> tList_M3ff;
	tList_M3ff.reserve((PosNum-ContactNodes)*3);
	for(int i=0; i<PosNum-ContactNodes; i++)
		for(int j=0; j<3; j++)
			tList_M3ff.push_back(T(3*i+j,3*i+j,alpha*mass(InvUSort(ContactNodes+i))));
	M3ff.setFromTriplets(tList_M3ff.begin(), tList_M3ff.end());
	M3ff += (beta+dt)*Kff;

	// M3fdの作成
	SparseMatrix<t_f> M3fd(3*(PosNum-ContactNodes),3*ContactNodes);
	M3fd = dt*(nGamma*beta+nBeta*dt)*Kfc;

	// 連立一次方程式の既知ベクトルの作成
	t_VectorX_f y((PosNum-ContactNodes)*3);
	y = - M1fd*a_contact - M2ff*a_free_buf - M2fd*a_contact_buf - M3ff*v_free_buf - M3fd*v_contact_buf - Kff*x_free_buf - Kfc*x_contact_buf - f0_free + f_free;

	// 連立一次方程式の求解
	t_VectorX_f a_free = solver.solve(y);
	if (solver.info() != Success) {
		cout << "solving failed" << endl;
		return EXIT_FAILURE;
	}

	t_VectorX_f v_free = v_free_buf + dt*(1-nGamma)*a_free_buf + nGamma*dt*a_free;
	t_VectorX_f v_contact = v_contact_buf + dt*(1-nGamma)*a_contact_buf + nGamma*dt*a_contact;
	x_free = x_free_buf + dt*v_free_buf + 0.5*(1-2*nBeta)*dt*dt*a_free_buf + nBeta*dt*dt*a_free;
	u_free += + dt*v_free_buf + 0.5*(1-2*nBeta)*dt*dt*a_free_buf + nBeta*dt*dt*a_free;

	pthread_mutex_lock(&mutex);
	//ノードの現在位置の更新
	for (int i = 0; i < PosNum; i++) {
		if (USort(i) < ContactNodes){
			u.block(3*i,0,3,1) = u_contact.block(3*(int)USort(i),0,3,1);
			v.block(3*i,0,3,1) = v_contact.block(3*(int)USort(i),0,3,1);
			a.block(3*i,0,3,1) = a_contact.block(3*(int)USort(i),0,3,1);
			Pos.row(i) = x_contact.block(3*(int)USort(i),0,3,1).transpose();
		}
		else if (USort(i) < (ContactNodes + SurfaceNodes + InternalNodes)){
			u.block(3*i,0,3,1) = u_free.block(3*(int)(USort(i)-ContactNodes),0,3,1);
			v.block(3*i,0,3,1) = v_free.block(3*(int)(USort(i)-ContactNodes),0,3,1);
			a.block(3*i,0,3,1) = a_free.block(3*(int)(USort(i)-ContactNodes),0,3,1);
			Pos.row(i)         = x_free.block(3*(int)(USort(i)-ContactNodes),0,3,1).transpose();
		}
	}
	pthread_mutex_unlock(&mutex);


	return EXIT_SUCCESS;
}

