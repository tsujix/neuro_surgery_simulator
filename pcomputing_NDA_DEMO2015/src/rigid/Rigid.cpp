/*
 * Rigid.cpp
 *
 *  Created on: 2012/10/15
 *      Author: sase
 */

#include "Rigid.h"

using namespace std;
using namespace Eigen;

Rigid::Rigid(const char* filepath, const t_Vector3_f& TransW, const t_Quaternion_f& RotW)
:Trans(t_Vector3_f::Zero()),Rot(t_Quaternion_f(1,0,0,0)),Force(t_Vector3_f::Zero()), TransWorld(TransW), RotWorld(RotW){

	pthread_mutex_init(&mutex, NULL);

	ifstream ifs;
	ifs.open(filepath);
	if(!ifs){
		cout << filepath << ": cannot open." << endl;
		abort();
	}

	string tmp;
	stringstream ss;
	int sute;

	// "Coorinate"まで読み捨てる
	while(getline(ifs,tmp))
		if(strstr(tmp.c_str(),"Coordinate") != NULL)break;

	// "end coordinates"までInitPos,Posに格納する
	PosNum = 0;
	vector< t_Vector3_f > PosVec;
	PosVec.reserve(10000);
	t_Vector3_f PosTmp;
	while(getline(ifs,tmp)){
		if(strstr(tmp.c_str(),"end coordinates") != NULL || strstr(tmp.c_str(),"End Coordinates") != NULL ) break;
		ss.clear();
		ss.str("");
		ss << tmp;
		ss >> sute >> PosTmp[0] >> PosTmp[1] >> PosTmp[2];
		PosVec.push_back(PosTmp);
		++PosNum;
	}

	InitPos.resize(PosNum,3);
	for(int i=0; i<PosNum; i++)
		InitPos.row(i) = PosVec[i].transpose() / 1000;



	// "Elements"まで読み捨てる
	while(getline(ifs,tmp))
		if(strstr(tmp.c_str(),"Elements") != NULL)break;

	// "end elements"までSurfaceに格納する
	SurNum = 0;
	vector< Vector3i > SurVec;
	SurVec.reserve(10000);
	Vector3i SurTmp;
	while(getline(ifs,tmp)){
		if(strstr(tmp.c_str(),"end elements") != NULL || strstr(tmp.c_str(),"End Elements") != NULL ) break;
		ss.clear();
		ss.str("");
		ss << tmp;
		ss >> sute >> SurTmp[0] >> SurTmp[1] >> SurTmp[2];
		SurVec.push_back(SurTmp);
		++SurNum;
	}

	Surface.resize(SurNum,3);
	Vector3i ones;
	ones << 1,1,1;
	for(int i=0; i<SurNum; i++)
		Surface.row(i) = SurVec[i].transpose()-ones.transpose();

	ifs.close();

	Pos.resize(PosNum,3);
	CalcPos(t_Vector3_f(0,0,0),t_Quaternion_f(1,0,0,0));

	button = false;
	tipRad = 0.005;


	//接触判定登録用
	for(int i=0;i<MaxCollisionPairs;++i){
		Collision[i].num_collision=0;
		Collision[i].Status = VectorXi::Zero(PosNum);
		Collision[i].Pos = t_MatrixX3_f::Zero(PosNum,3);
		Collision[i].U = t_MatrixX3_f::Zero(PosNum,3);
	}
	RegisteredCollisionPair=0;

	RigidContactForce.Zero(3);

}

Rigid::~Rigid(){;}

void Rigid::CalcPos(const t_Vector3_f& Translation, const t_Quaternion_f Rotation){
	t_Quaternion_f InitPosQ, PosQ;
	Trans =  TransWorld + Translation;
	Rot = Rotation * RotWorld ;

	for(int i=0; i<PosNum; i++){
		InitPosQ = t_Quaternion_f(0, InitPos(i,0), InitPos(i,1), InitPos(i,2));
		PosQ = Rot * InitPosQ * Rot.inverse();
		Pos.row(i) = PosQ.vec().transpose() + Trans.transpose();
	}

}

