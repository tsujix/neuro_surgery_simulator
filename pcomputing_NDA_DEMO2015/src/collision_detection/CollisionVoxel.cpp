/*
 * CollisionVoxel.cpp
 *
 *  Created on: Jan 13, 2014
 *      Author: tsujita
 */

#include "CollisionVoxel.h"
#include "Log.h"
#include <unsupported/Eigen/MatrixFunctions>
#include "DeformableModel.h"
#include "define.h"

#define getRow(a,b,c,NUM_VOX)(a*(2*NUM_VOX)*(2*NUM_VOX)+b*(2*NUM_VOX)+c)



namespace std {

CollisionVoxel::CollisionVoxel(Skull *skull, Spatula *spatula, int D_NUM) {

	data_num=D_NUM;

	ToolSurface = &spatula->Surface;
	ToolSurPos = &spatula->Pos;
	ToolSurNum = spatula->SurNum;
	ToolSurPosNum = spatula->PosNum;
	ToolMutex = &spatula->mutex;

	ToolInFlag = &spatula->InFlag;
	ToolInPoint = &spatula->InPoint;
	ToolRigidContactForce = &spatula->RigidContactForce;
	SubSurface = &skull->Surface;
	SubSurPos = &skull->Pos;
	SubSurPosNum = skull->PosNum;
	SubSurNum =skull->SurNum;

	disp=&spatula->disp;


	int num_voxel3 = (2 * Num_Voxel_RID2RID) * (2 * Num_Voxel_RID2RID) * (2 * Num_Voxel_RID2RID);
	Voxel = t_MatrixX_i::Zero(num_voxel3, MaxContain_RID2RID);
	Voxel_num = VectorXi::Zero(num_voxel3);


	ToolTrans = &spatula->Trans;
	ToolRot = &spatula->Rot;

	Trans = t_Vector3_f::Zero(3);
	Rot = t_Quaternion_f(1, 0, 0, 0);
	Trans_prev = t_Vector3_f::Zero(3);
	Rot_prev = t_Quaternion_f(1, 0, 0, 0);

	NowToolSurPos =	t_MatrixX3_f::Zero(ToolSurPosNum,3);
	PrevToolSurPos = t_MatrixX3_f::Zero(ToolSurPosNum,3);

	Trans = ToolTrans->col(0);
	Trans_prev = ToolTrans->col(0);
	Rot = ToolRot->toRotationMatrix();
	Rot_prev = ToolRot->toRotationMatrix();

	Collision=skull->Collision;
	SubStatus = &skull->Status;
	u = &skull->u;

	//skullの法線の計算
	normal.resize(SubSurNum, 3);
	t_Vector3_f Vec1, Vec2, nVec;
	Vector3i n;
	for (int i = 0; i < SubSurNum; ++i) {
		n = SubSurface->row(i);

		Vec1 = SubSurPos->row((int) n(1)) - SubSurPos->row((int) n(0));
		Vec2 = SubSurPos->row((int) n(2)) - SubSurPos->row((int) n(0));

		//normal.row(i) = Vec1.cross(Vec2);
		nVec = Vec1.cross(Vec2);
		normal.row(i)=nVec/nVec.norm();
	}

	*ToolInFlag=false;
	*ToolInPoint=t_Vector3_f::Zero(3);
	ToolInFlags = -VectorXi::Ones(ToolSurPosNum);
	ToolInPoints = t_MatrixX3_f::Zero(ToolSurPosNum,3);

	Grid = t_MatrixX_i::Zero(ToolSurPosNum,3*3*3*3);



	DivVoxelSur(Num_Voxel_RID2RID,VoxelSize_RID2RID);
	loop = 0;

	total_collision=0;

}


CollisionVoxel::CollisionVoxel(FEM *BRAIN, Spatula *spatula, int D_NUM) {

	data_num=D_NUM;
	ToolSurface = spatula->DetectionSurface;
	ToolSurPos = spatula->DetectionPos;
	ToolSurNum = spatula->DetectionSurNum;
	ToolSurPosNum = spatula->DetectionPosNum;

	int num_voxel3 = (2 * Num_Voxel_FEM2RID) * (2 * Num_Voxel_FEM2RID) * (2 * Num_Voxel_FEM2RID);
	Voxel = t_MatrixX_i::Zero(num_voxel3, MaxContain_FEM2RID);
	Voxel_num = VectorXi::Zero(num_voxel3);
	ToolTrans = &spatula->Trans;
	ToolRot = &spatula->Rot;

	Trans = t_Vector3_f::Zero(3);
	Rot = t_Quaternion_f(1, 0, 0, 0);
	Trans_prev = t_Vector3_f::Zero(3);
	Rot_prev = t_Quaternion_f(1, 0, 0, 0);

	Trans = ToolTrans->col(0);
	Trans_prev = ToolTrans->col(0);
	Rot = ToolRot->toRotationMatrix();
	Rot_prev = ToolRot->toRotationMatrix();


	SubStatus = &BRAIN->Status;
	u = &BRAIN->u;

	ContactNodes=&BRAIN->ContactNodes;
	SurfaceNodes=&BRAIN->SurfaceNodes;
	PosNum=&BRAIN->PosNum;
	Pos=&BRAIN->Pos;
	InitPos=&BRAIN->InitPos;
	InvUSort=&BRAIN->InvUSort;
	USort=&BRAIN->USort;
	Collision=BRAIN->Collision;
	f_contact=&BRAIN->f_contact;

	cout << "*PosNum" << *PosNum << endl;
	cout << "*SurfaceNodes" << BRAIN->Surface.rows() << endl;
	ConnectedNodes = t_MatrixX_i::Zero(*PosNum,30);
	ConnectedNodesNum = t_MatrixX_i::Zero(*PosNum,1);
	Vector3i vertex;

	//各表面ノードの接続状況を列挙する
	for(int i=0;i<BRAIN->Surface.rows();i++){
		vertex=BRAIN->Surface.row(i);
		ConnectedNodes(vertex(0),ConnectedNodesNum(vertex(0)))=vertex(1);
		ConnectedNodes(vertex(0),ConnectedNodesNum(vertex(0))+1)=vertex(2);
		ConnectedNodesNum(vertex(0))+=2;

		ConnectedNodes(vertex(1),ConnectedNodesNum(vertex(1)))=vertex(2);
		ConnectedNodes(vertex(1),ConnectedNodesNum(vertex(1))+1)=vertex(0);
		ConnectedNodesNum(vertex(1))+=2;

		ConnectedNodes(vertex(2),ConnectedNodesNum(vertex(2)))=vertex(0);
		ConnectedNodes(vertex(2),ConnectedNodesNum(vertex(2))+1)=vertex(1);
		ConnectedNodesNum(vertex(2))+=2;
	}
	CollisionStatus = VectorXi::Ones(*PosNum);
	CollisionStatus = -CollisionStatus;
	CollisionStatus_prev = CollisionStatus;

	loop = 0;
	total_collision=0;
}



CollisionVoxel::~CollisionVoxel() {
	// TODO Auto-generated destructor stub
}

void CollisionVoxel::CalcNormal() {

	//法線の計算
	normal.resize(ToolSurNum, 3);
	t_Vector3_f Vec1, Vec2, nVec;
	Vector3i n;
	for (int i = 0; i < ToolSurNum; ++i) {
		n = ToolSurface->row(i);

		Vec1 = ToolSurPos->row((int) n(1)) - ToolSurPos->row((int) n(0));
		Vec2 = ToolSurPos->row((int) n(2)) - ToolSurPos->row((int) n(0));

		//normal.row(i) = Vec1.cross(Vec2);
		nVec = Vec1.cross(Vec2);
		normal.row(i)=nVec/nVec.norm();
	}

}

void CollisionVoxel::DivVoxelSur(int Num_Voxel, t_f VoxelSize) {

	Vector3i Grid;
	int row;
	t_f offset = VoxelSize * Num_Voxel;

	int num_voxel3 = (2 * Num_Voxel) * (2 * Num_Voxel) * (2 * Num_Voxel);

	for (int i = 0; i < num_voxel3; ++i) Voxel_num(i) = 0;

	//for (int i = 0; i < ToolSurNum; ++i) {
		//n = ToolSurface->row(i);
		//V0 = ToolSurPos->row((int) n(0));

	for (volatile int i = 0; i < SubSurNum; ++i) {

		t_Vector3_f Pos;
		Vector3i n;
		n = SubSurface->row(i);
		Pos = SubSurPos->row((int)n(0));
		for (int j = 0; j < 3; ++j)
			Grid(j) = (int) ((Pos(j) + offset) / VoxelSize);

		if (Grid(0) >= 0&& Grid(0)<2*Num_Voxel &&
				Grid(1)>=0 && Grid(1)<2*Num_Voxel &&
				Grid(2)>=0 && Grid(2)<2*Num_Voxel) {

			row = getRow(Grid(0), Grid(1), Grid(2),Num_Voxel);
			Voxel(row, Voxel_num(row)) = i;
			Voxel_num(row) = Voxel_num(row) + 1;
		} else {
			cout << "Warning: A surface is not included in a voxel." << endl;
		}
	}
}

void CollisionVoxel::DivVoxel() {

	Vector3i Grid;
	int row;
	t_f offset = VoxelSize_FEM2RID * Num_Voxel_FEM2RID;

	int num_voxel3 = (2 * Num_Voxel_FEM2RID) * (2 * Num_Voxel_FEM2RID) * (2 * Num_Voxel_FEM2RID);

	for (int i = 0; i < num_voxel3; ++i) Voxel_num(i) = 0;

	for (volatile int i = 0; i < SubSurPosNum; ++i) {

		t_Vector3_f Pos;
		Pos = SubSurPos->row(i);
		for (int j = 0; j < 3; ++j)
			Grid(j) = (int) ((Pos(j) + offset) / VoxelSize_FEM2RID);

		if (Grid(0) >= 0&& Grid(0)<2*Num_Voxel_FEM2RID &&
				Grid(1)>=0 && Grid(1)<2*Num_Voxel_FEM2RID &&
				Grid(2)>=0 && Grid(2)<2*Num_Voxel_FEM2RID) {

			row = getRow(Grid(0), Grid(1), Grid(2),Num_Voxel_FEM2RID);
			Voxel(row, Voxel_num(row)) = i;
			Voxel_num(row) = Voxel_num(row) + 1;
		} else {
			cout << "Warning: A point is not included in a voxel." << endl;
		}
	}


}

void CollisionVoxel::RigidToSkull4(){

	if(loop<1){
		Trans_prev = Trans;
		pthread_mutex_lock(ToolMutex);
		for(int i=0;i<ToolSurPosNum;i++)PrevToolSurPos.row(i)=ToolSurPos->row(i);
		pthread_mutex_unlock(ToolMutex);
		++loop;
		return;
	}

	///術具の各nodeが所属しているボクセル+周辺26個のボクセルを探す
	Vector3i CenterGrid,n;
	t_f offset = VoxelSize_RID2RID * Num_Voxel_RID2RID;


	pthread_mutex_lock(ToolMutex);
	for(int i=0;i<ToolSurPosNum;i++)
		NowToolSurPos.row(i)=ToolSurPos->row(i);
	pthread_mutex_unlock(ToolMutex);

	//t_MatrixX_i Grid = t_MatrixX_i::Zero(ToolSurPosNum,3*3*3*3); ///<Gridの列方向に術具のSurface Node number，行方向に探索すべきボクセルの番号(X,Y,Z)が３つおきに入っている．
	Grid.Zero(ToolSurPosNum,3*3*3*3);
	t_Vector3_f p;
	for(int i=0;i<ToolSurPosNum;i++){
		p=NowToolSurPos.row(i);
		for(int j=0;j<3;++j)
			CenterGrid(j) = (int)((p(j) + offset) / VoxelSize_RID2RID);

		int m=0;
		for (int j = -1; j < 2; ++j){
			for (int k = -1; k < 2; ++k){
				for (int l = -1; l < 2; ++l) {
					Grid(i,m)   = CenterGrid(0) + j;
					Grid(i,m+1) = CenterGrid(1) + k;
					Grid(i,m+2) = CenterGrid(2) + l;
					m+=3;
				}
			}
		}

	}


	for(int i=0;i<ToolSurPosNum;i++){
		t_Vector3_f O,D,nD;
		t_Vector3_f V0, V1, V2;
		t_f norm_D,T,U,V;
		t_Vector3_f normal_tmp = t_Vector3_f::Zero(3);
		Vector3i trig;
		int row;
		int TargetSurface;
		t_f direction;

		O=PrevToolSurPos.row(i);
		D=NowToolSurPos.row(i);
		D=D-O;
		norm_D=D.norm();
		nD=D/norm_D;

		for(int j=0;j<3*3*3;j++){
			if (Grid(i,j*3+0) >= 0&& Grid(i,j*3+0)<2*Num_Voxel_RID2RID &&
					Grid(i,j*3+1)>=0 && Grid(i,j*3+1)<2*Num_Voxel_RID2RID &&
					Grid(i,j*3+2)>=0 && Grid(i,j*3+2)<2*Num_Voxel_RID2RID) {
				row = getRow(Grid(i,3*j),Grid(i,3*j+1),Grid(i,3*j+2),Num_Voxel_RID2RID);

				for(int k=0;k<Voxel_num(row);k++){

					TargetSurface=Voxel(row,k);
					trig=SubSurface->row(TargetSurface);
					V0=SubSurPos->row(trig(0));
					V1=SubSurPos->row(trig(1));
					V2=SubSurPos->row(trig(2));
					RayTriangle(O,nD,V0,V1,V2,&T,&U,&V);
					if (U >= 0. && U <= 1. &&  V >= 0. && V <=1. && U + V <= 1. && T >= 0.*norm_D
							&& T <= 1.*norm_D ){

						normal_tmp=normal.row(TargetSurface);
						direction=nD.dot(normal_tmp);

						if(ToolInFlags(i)<0 ){
							ToolInPoints.row(i)=O+T*nD;
							ToolInFlags(i)=TargetSurface;

						}else{
							ToolInFlags(i)=-1;

						}
					}
				}
			}
		}
	}

	//check illigal
	for(int i=0;i<ToolSurPosNum;i++){
		if(ToolInFlags(i)>=0){
			t_Vector3_f O,D,nD;
			t_Vector3_f V0, V1, V2;
			t_f norm_D,T,U,V;
			t_Vector3_f normal_tmp = t_Vector3_f::Zero(3);
			Vector3i trig;
			int row;
			int TargetSurface;
			t_f direction;

			O=ToolInPoints.row(i);
			D=NowToolSurPos.row(i);
			D=D-O;
			norm_D=D.norm();
			nD=D/norm_D;
			t_Vector3_f Po[2];
			Po[0]=NowToolSurPos.row(i);
			Po[1]=ToolInPoints.row(i);
			for(int ii=0;ii<2;ii++){
				for(int jj=0;jj<3;jj++){
					CenterGrid(jj) = (int)((Po[ii](jj) + offset) / VoxelSize_RID2RID);
				}
				int m=0;
				for (int j = -1; j < 2; ++j){
					for (int k = -1; k < 2; ++k){
						for (int l = -1; l < 2; ++l) {
							Grid(i,m)   = CenterGrid(0) + j;
							Grid(i,m+1) = CenterGrid(1) + k;
							Grid(i,m+2) = CenterGrid(2) + l;
							m+=3;
						}
					}
				}
				for(int j=0;j<3*3*3;j++){
					if (Grid(i,j*3+0) >= 0&& Grid(i,j*3+0)<2*Num_Voxel_RID2RID &&
							Grid(i,j*3+1)>=0 && Grid(i,j*3+1)<2*Num_Voxel_RID2RID &&
							Grid(i,j*3+2)>=0 && Grid(i,j*3+2)<2*Num_Voxel_RID2RID) {
						row = getRow(Grid(i,3*j),Grid(i,3*j+1),Grid(i,3*j+2),Num_Voxel_RID2RID);

						for(int k=0;k<Voxel_num(row);k++){

							TargetSurface=Voxel(row,k);
							trig=SubSurface->row(TargetSurface);
							V0=SubSurPos->row(trig(0));
							V1=SubSurPos->row(trig(1));
							V2=SubSurPos->row(trig(2));
							RayTriangle(O,nD,V0,V1,V2,&T,&U,&V);
							if (U >= 0. && U <= 1. &&  V >= 0. && V <=1. && U + V <= 1. && T >= 0.*norm_D
									&& T <= 1.*norm_D ){
								ToolInFlags(i)=-1;
								break;
							}
						}
					}
				}
			}
		}
	}


	//Calculating Reaction Force
	int Spring=800.;
	int Dumper=0.0;

	t_Vector3_f force,total_force;
	t_f force_n;
	t_Vector3_f displacement;
	*ToolRigidContactForce << 0.,0.,0.;
	total_force << 0.,0.,0.;


	for(int i=0;i<ToolSurPosNum;i++){
		//disp->row(i) << 0.,0.,0.,0.,0.,0.;
		if(ToolInFlags(i)>=0){
			displacement=NowToolSurPos.row(i)-ToolInPoints.row(i);
			force=-Spring*(NowToolSurPos.row(i)-ToolInPoints.row(i))-Dumper*(NowToolSurPos.row(i)-PrevToolSurPos.row(i))/(SkullToolCDPeriod*U2SEC);
			force_n=force.dot(normal.row(ToolInFlags(i)));

			if(force_n<0){
				ToolInFlags(i)=-1;

			}else{

				total_force+=force_n*normal.row(ToolInFlags(i));

				for(int j=0;j<3;j++){
					t_Vector3_f p1,p2;
					t_VectorX_f p3=t_VectorX_f::Zero(6);
					p1=NowToolSurPos.row(i);
					p2=ToolInPoints.row(i);
					for(int k=0;k<3;++k){
						p3(k)=p1(k);
						p3(k+3)=p2(k);
					}

				}

			}
		}
		PrevToolSurPos.row(i)=NowToolSurPos.row(i);
	}
	*ToolRigidContactForce=total_force;


	++loop;

}



void CollisionVoxel::RayTriangle(
		t_Vector3_f O, t_Vector3_f D,
		t_Vector3_f V0, t_Vector3_f V1, t_Vector3_f V2,
		t_f *T, t_f *U, t_f *V){

	t_Vector3_f E1,E2,S,P,Q;
	t_f coef;
	E1 = V1 - V0;
	E2 = V2 - V0;
	S = O - V0;
	P = D.cross(E2);
	Q = S.cross(E1);
	coef = 1 / (P.dot(E1));
	*T = coef * (Q.dot(E2));
	*U = coef * (P.dot(S));
	*V = coef * (Q.dot(D));
}

void CollisionVoxel::Expanding(int i, int node,int *num_collision){
	///周辺のノードを動かす

	for(int l=0;l<ConnectedNodesNum(node);++l){
		int surround_node=ConnectedNodes(node,l);
		if(Collision[data_num].Status(surround_node)!=ContactFlag){
			cout << "Surround=" << surround_node << endl;
			Collision[data_num].Status(surround_node)=ContactFlag;
			Collision[data_num].Pos.block(surround_node,0,1,3) << Collision[data_num].U.block(node,0,1,3)+InitPos->row(surround_node);
			Collision[data_num].U.block(surround_node,0,1,3) << Collision[data_num].U.block(node,0,1,3);
			CollisionStatus(surround_node)=i;
			*num_collision=+1;
		}
	}
}


void CollisionVoxel::RigidToSoft() {

	double time[100];
	time[0]=GetTimeofDay_sec();

	Trans = ToolTrans->col(0);
	Rot = ToolRot->toRotationMatrix();

	if(loop<1){
		PrevPos.resize(*PosNum,3);
		PrevPos = *Pos;
		Trans_prev = Trans;
		Rot_prev = Rot;
		PrevToolSurPos=*ToolSurPos;
		CalcNormal();
		normal_prev=normal;
		CollisionStatus_prev = VectorXi::Zero(*PosNum);
		++loop;
		return;
	}

	int SurPosNum = (*ContactNodes+*SurfaceNodes);

	VectorXi IUS,US;
	IUS=*InvUSort;
	US=*USort;

	t_MatrixX3_f SurPos = t_MatrixX3_f::Zero(SurPosNum,3);
	t_MatrixX3_f PrevSurPos = t_MatrixX3_f::Zero(SurPosNum,3);

	///脳の表面ノードの現在位置・過去位置を用意
	for(int i=0;i<SurPosNum;++i){
		SurPos.row(i) = Pos->row((int)IUS(i));
		PrevSurPos.row(i) =PrevPos.row((int)IUS(i));
	}

	///術具の現在の表面ノードの法線を求める
	CalcNormal();

	///術具の各三角形が所属しているボクセル+周辺26個のボクセルを探す
	Vector3i CenterGrid,n;
	t_Vector3_f V0;
	t_f offset = VoxelSize_FEM2RID * Num_Voxel_FEM2RID;

	t_MatrixX_i Grid = t_MatrixX_i::Zero(ToolSurNum,3*3*3*3); ///<Gridの列方向に術具の表面メッシュ番号，行方向に探索すべきボクセルの番号(X,Y,Z)が３つおきに入っている．
	for (int i = 0; i < ToolSurNum; ++i) {
		n = ToolSurface->row(i);
		V0 = ToolSurPos->row((int) n(0));
		for(int j=0;j<3;++j)
			CenterGrid(j) = (int)((V0(j) + offset) / VoxelSize_FEM2RID);
		int m=0;
		for (int j = -1; j < 2; ++j){
			for (int k = -1; k < 2; ++k){
				for (int l = -1; l < 2; ++l) {
					Grid(i,m)   = CenterGrid(0) + j;
					Grid(i,m+1) = CenterGrid(1) + k;
					Grid(i,m+2) = CenterGrid(2) + l;
					m+=3;
				}
			}
		}
	}

	///脳の各ノードを各ボクセルに振り分ける
	SubSurPosNum = SurPosNum;
	SubSurPos=&SurPos;
	DivVoxel();

	///術具のi-1→iの間の移動量
	t_Vector3_f diffTrans=Trans-Trans_prev;
	t_Matrix3_f diffRot = Rot * Rot_prev.transpose();
	//接触状態のリセット
	CollisionStatus_prev = CollisionStatus;
	CollisionStatus = VectorXi::Ones(*PosNum);
	CollisionStatus = -CollisionStatus; //すべてマイナス１にセット
	Collision[data_num].Status = VectorXi::Zero(*PosNum);
	Collision[data_num].num_collision=0;

	//////////////接触判定アルゴリズムはじめ////////////////
	int num_collision=0;
#ifdef _OPENMP
#ifdef USE_HT
	int def_num=omp_get_max_threads();
	int HT_num;
	HT_num=def_num;
	omp_set_num_threads(HT_num);
#endif
#endif

	time[1]=GetTimeofDay_sec();
	//術具の表面メッシュを順に探索

#pragma omp parallel for reduction (+:num_collision) schedule(dynamic,1)
	for (int i = 0; i < ToolSurNum; ++i) {
		int row,node;
		t_f norm_D;
		t_f T, U, V;
		t_Vector3_f V1, V2;
		t_Vector3_f POS,PrvPOS;
		t_Vector3_f O, D, nD;
		t_Vector3_f intersection,forced_pos;
		t_Vector3_f nVec;
		t_Vector3_f L;

		n = ToolSurface->row(i);

		//術具の表面メッシュが所属するVoxelとその周辺を探索
		for(int j=0;j<3*3*3;++j){

			if (Grid(i,j*3+0) >= 0&& Grid(i,j*3+0)<2*Num_Voxel_FEM2RID &&
					Grid(i,j*3+1)>=0 && Grid(i,j*3+1)<2*Num_Voxel_FEM2RID &&
					Grid(i,j*3+2)>=0 && Grid(i,j*3+2)<2*Num_Voxel_FEM2RID) {

				row = getRow(Grid(i,j*3+0), Grid(i,j*3+1), Grid(i,j*3+2),Num_Voxel_FEM2RID);

				//探索するVoxelに含まれる脳のノードとの接触を調べていく
				for (int k = 0; k < Voxel_num(row); ++k) {

					V0 = PrevToolSurPos.row((int) n(0));
					V1 = PrevToolSurPos.row((int) n(1));
					V2 = PrevToolSurPos.row((int) n(2));
					POS = SubSurPos->row((int) Voxel(row,k));
					PrvPOS=PrevSurPos.row((int)Voxel(row,k));
					node=IUS((int)Voxel(row,k));
					///前回接触ノードでなかったものをキャッチする
					if(CollisionStatus_prev(node)<0){
						///判定１：i-1の術具表面(固定)と脳表面ノードの移動(i-2からi-1への移動)に伴う接触の判定
						O=PrvPOS;
						D=(POS-PrvPOS);
						norm_D=D.norm();
						if(norm_D>0){
							nVec=normal_prev.row(i);
							nD=D/norm_D;

							if(nVec.dot(nD)<0.){
								RayTriangle(O,nD,V0,V1,V2,&T,&U,&V);
								if (U >= 0. && U <= 1. &&  V >= 0. && V <=1. && U + V <= 1. && T >= 0.*norm_D && T <= 1.0*norm_D){
									///強制変位の計算：判定１で接触が検知された場合は，その交点を計算して，
									///               さらに術具表面の移動(i-1からiへの移動)を加算した点を強制変位点とする
									intersection=O+T*nD;
									forced_pos=intersection+diffTrans+(diffRot*L-L);
									CollisionStatus(node)=i;//接触した相手（術具）のサーフェース番号を記憶
									Collision[data_num].Status(node)=ContactFlag;
									Collision[data_num].Pos.block(node,0,1,3) << forced_pos.transpose();
									Collision[data_num].U.block(node,0,1,3) << forced_pos.transpose()- InitPos->row(node);
									++num_collision;
									//Expanding(i, node,&num_collision);
								}else{
									///周辺の点の捜索
									for(int l=0;l<ConnectedNodesNum(node)/2;++l){
										int node1=ConnectedNodes(node,l*2);
										int node2=ConnectedNodes(node,l*2+1);
										t_Vector3_f P1, P2;
										P1=PrevPos.row(node1);
										P2=PrevPos.row(node2);
										t_f alpha,beta;
										for(int ii=0;ii<div_alpha;++ii){
											alpha=0.5/div_alpha*(div_alpha-ii);
											for(int jj=0;jj<div_beta;++jj){
												beta=0.5/div_beta*(div_beta-jj);
												if((alpha+beta)<=2./3){
													t_Vector3_f dO;
													dO=(1-alpha-beta)*PrvPOS+alpha*P1+beta*P2;
													RayTriangle(dO,nD,V0,V1,V2,&T,&U,&V);
													if (U >= 0. && U <= 1. &&  V >= 0. && V <=1. && U + V <= 1. && T >= 0.*norm_D && T <= 1.0*norm_D){
														intersection=O+T*nD;///T*nDがdOと三角形の交点との距離で，その距離を基準となる点PrvPOSに足してやる
														forced_pos=intersection+diffTrans+(diffRot*L-L);
														CollisionStatus(node)=i;//接触した相手（術具）のサーフェース番号を記憶
														Collision[data_num].Status(node)=ContactFlag;
														Collision[data_num].Pos.block(node,0,1,3) << forced_pos.transpose();
														Collision[data_num].U.block(node,0,1,3) << forced_pos.transpose()- InitPos->row(node);
														++num_collision;
														break;
													}
												}
											}
											if(CollisionStatus(node)==i) break;
										}
										if(CollisionStatus(node)==i) break;
									}
								}
							}
						}
						///判定２：術具表面の移動(i-1からiへの移動)に伴う脳表面ノード(i-1の位置)への接触の判定
						if(CollisionStatus(node)<0){
							V0 = ToolSurPos->row((int) n(0));
							V1 = ToolSurPos->row((int) n(1));
							V2 = ToolSurPos->row((int) n(2));
							O=POS;
							L=POS-Trans;
							D=diffTrans+(diffRot*L-L);
							norm_D=D.norm();

							if(norm_D>0){
								nVec=normal.row(i);
								nD=D/norm_D;
								if(nVec.dot(nD)>0.){
									RayTriangle(O,nD,V0,V1,V2,&T,&U,&V);
									if (U >= 0. && U <= 1. &&  V >= 0. && V <=1. && U + V <= 1. && T >= 0.*norm_D && T <= 1.*norm_D){
										///強制変位の計算：判定２で接触が計算された場合は，その交点を強制変位とする
										intersection=O+T*nD;
										forced_pos=intersection;
										CollisionStatus(node)=i;//接触した相手（術具）のサーフェース番号を記憶
										Collision[data_num].Status(node)=ContactFlag;
										Collision[data_num].Pos.block(node,0,1,3) << forced_pos.transpose();
										Collision[data_num].U.block(node,0,1,3) << forced_pos.transpose()- InitPos->row(node);
										++num_collision;
										//Expanding(i, node,&num_collision);
									}else{
										///周辺の点の捜索
										for(int l=0;l<ConnectedNodesNum(node)/2 ;++l){
											int node1=ConnectedNodes(node,l*2);
											int node2=ConnectedNodes(node,l*2+1);
											t_Vector3_f P1, P2;
											P1=Pos->row(node1);
											P2=Pos->row(node2);
											t_f alpha,beta;
											for(int ii=0;ii<div_alpha ;++ii){
												alpha=0.5/div_alpha*(div_alpha-ii);
												for(int jj=0;jj<div_beta ;++jj){
													beta=0.5/div_beta*(div_beta-jj);
													if((alpha+beta)<=2./3){
														t_Vector3_f dO;
														dO=(1-alpha-beta)*POS+alpha*P1+beta*P2;

														RayTriangle(dO,nD,V0,V1,V2,&T,&U,&V);
														if (U >= 0. && U <= 1. &&  V >= 0. && V <=1. && U + V <= 1. && T >= 0.*norm_D && T <= 1.0*norm_D){
															///強制変位の計算：判定１で接触が検知された場合は，その交点を計算して，
															///               さらに術具表面の移動(i-1からiへの移動)を加算した点を強制変位点とする
															intersection=O+T*nD;///T*nDがdOと三角形の交点との距離で，その距離を基準となる点PrvPOSに足してやる
															forced_pos=intersection+diffTrans+(diffRot*L-L);
															CollisionStatus(node)=i;//接触した相手（術具）のサーフェース番号を記憶
															Collision[data_num].Status(node)=ContactFlag;
															Collision[data_num].Pos.block(node,0,1,3) << forced_pos.transpose();
															Collision[data_num].U.block(node,0,1,3) << forced_pos.transpose()- InitPos->row(node);
															++num_collision;
															break;
														}
													}
												}
												if(CollisionStatus(node)==i) break;
											}
											if(CollisionStatus(node)==i) break;

										}
									}
								}
							}
						}
					}

				}
			}
		}
	}
	time[2]=GetTimeofDay_sec();

	//前回接触ノードであった物の強制変位点の計算
//#pragma omp parallel for reduction (+:num_collision)
	for(int i=0;i<SurPosNum;++i){
		t_VectorX_f FC = *f_contact;
		int node=IUS(i);
		t_Vector3_f nVec;
		if(CollisionStatus_prev(node)>=0){
			t_Vector3_f force,nforce;
			force=FC.segment((int)US(node)*3,3);
			nVec=normal.row((int)CollisionStatus_prev(node));
			nforce=force/force.norm();
			if(nVec.dot(nforce)>=cos(90./180.*M_PI) || force.norm()==0){
				t_Vector3_f displacement,L,POS;
				CollisionStatus(node)=CollisionStatus_prev(node);//接触した相手（術具）のサーフェース番号を記憶
				Collision[data_num].Status(node)=ContactFlag;
				for(int j=0;j<3;++j) POS(j) =Collision[data_num].Pos(node,j);
				L=POS-Trans;
				displacement=diffTrans+(diffRot*L-L);
				Collision[data_num].Pos.block(node,0,1,3) << Collision[data_num].Pos.block(node,0,1,3)+displacement.transpose();
				Collision[data_num].U.block(node,0,1,3) << Collision[data_num].U.block(node,0,1,3)+displacement.transpose();
				++num_collision;
			}else{

				//戻り時の処理

//				cout << "Status Change" << endl;
//				t_Vector3_f O,D;
//				O=SubSurPos->row(i);
//				D=InitPos->row(node).transpose()-O;
//				cout << "O= " << O.transpose() << endl;
//				cout << "D= " << D.transpose() << endl;
//				cout << "InitPos= " << InitPos->row(node) << endl;
//				t_f norm_D;
//				norm_D=D.norm();
//				D = D / norm_D;
//
//				for (int j = 0; j < ToolSurNum; ++j) {
//
//					t_Vector3_f V0, V1, V2;
//					t_Vector3_f E1, E2;
//					Vector3i n;
//					n = ToolSurface->row(j);
//					V0 = ToolSurPos->row((int) n(0));
//					V1 = ToolSurPos->row((int) n(1));
//					V2 = ToolSurPos->row((int) n(2));
//					E1 = V1 - V0;
//					E2 = V2 - V0;
//					if(normal.row(j).dot(D)< 0. ){ //メッシュの裏面からの衝突は含まない
//						t_f T,U,V;
//						RayTriangle(O,D,V0,V1,V2,&T,&U,&V);
//						if (U >= 0. && U <= 1. &&  V >= 0. && V <=1. && U + V <= 1. && T >= -2.* norm_D && T  <= 2*norm_D){
//							t_Vector3_f intersection;
//							intersection = O+T*D;
//							t_VectorX_f ContactU = intersection- InitPos->row(node).transpose();
//							Collision[data_num].Status(node)=ContactFlag;
//							Collision[data_num].Pos.block(node,0,1,3) << intersection.transpose();
//							Collision[data_num].U.block(node,0,1,3) << ContactU.transpose();
//							++num_collision;
//							cout << "!!!!!!!!!!!!!!!!!!!!!!1Mod!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << endl;
//							break;
//						}
//					}
//				}


			}
		}
	}

	time[3]=GetTimeofDay_sec();

//	cout << "time0= " << (time[1]-time[0])*1000
//			<< ", time1= " << (time[2]-time[1])*1000
//			<< ", time2= " << (time[3]-time[2])*1000;




#ifdef _OPENMP
#ifdef USE_HT
	omp_set_num_threads(def_num);
#endif
#endif
	//////////////接触判定アルゴリズムおわり////////////////
	Collision[data_num].num_collision=num_collision; ///<重複ありの接触点数
	total_collision += num_collision;

	PrevToolSurPos=*ToolSurPos;
	normal_prev=normal;
	PrevPos = *Pos;
	Trans_prev = Trans;
	Rot_prev = Rot;

	++loop;
}


} /* namespace std */
