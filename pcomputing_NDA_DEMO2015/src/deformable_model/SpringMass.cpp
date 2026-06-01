/*
 * springmass.cpp
 *
 *  Created on: 2012/09/03
 *      Author: sase
 */

#include "SpringMass.h"
#include "define.h"

using namespace std;
using namespace Eigen;

// コンストラクタ
SpringMass::SpringMass(const char* confFilePath): DeformableModel() {
	ReadConfig(confFilePath);
	DeformableModel::DataLoad(MeshFilePath.c_str());

	M.resize(PosNum);
	Vel.resize(PosNum,3);
	Acl.resize(PosNum,3);
	PosPrev1.resize(PosNum,3);
	PosPrev2.resize(PosNum,3);
	VelPrev1.resize(PosNum,3);
	VelPrev2.resize(PosNum,3);
	AclPrev1.resize(PosNum,3);
	AclPrev2.resize(PosNum,3);
	Force.resize(PosNum,3);
	SurfaceInner.resize(PosNum);

	M = t_VectorX_f ::Ones(PosNum) / PosNum * mass;
	Vel = t_MatrixX_f ::Zero(PosNum,3);
	Acl = t_MatrixX_f ::Zero(PosNum,3);
	PosPrev1 = t_MatrixX_f ::Zero(PosNum,3);
	PosPrev2 = t_MatrixX_f ::Zero(PosNum,3);
	VelPrev1 = t_MatrixX_f ::Zero(PosNum,3);
	VelPrev2 = t_MatrixX_f ::Zero(PosNum,3);
	AclPrev1 = t_MatrixX_f ::Zero(PosNum,3);
	AclPrev2 = t_MatrixX_f ::Zero(PosNum,3);
	Force = t_MatrixX_f ::Zero(PosNum,3);

	cout << "Mass = " << M(1) << endl;

	SurfaceInner = VectorXi::Ones(PosNum); // Inner
	Status = VectorXi::Ones(PosNum); // Free

	////---- コネクションの情報を格納 ----////
	string linkFilePath;
	linkFilePath = MeshFilePath;
	string::size_type indexL;
	indexL = linkFilePath.find_last_of("/");
	if(indexL == string::npos){
		cout << "ERROR string::npos springmass.cpp" << endl;
		exit(0);
	}
	string linkFileName;
	linkFileName = linkFilePath.substr(indexL+1, linkFilePath.size());
	string::size_type indexDotL;
	indexDotL = linkFileName.find_last_of(".");
	linkFileName.erase(indexDotL);
	linkFileName += ".link";
	linkFilePath.erase(indexL+1);
	linkFilePath += "Link_files/";
	string LinkDirPath = linkFilePath;
	linkFilePath += linkFileName;
	DirOpe LinkDir(LinkDirPath.c_str());

	// linkファイルがあれば読み込む。なければ作成する
	if(LinkDir.search(linkFileName)){
		ifstream ifsLink(linkFilePath.c_str());
		if (ifsLink.fail()) {
			cout << "Opening the input file failed." << endl;
			cout << "filename = " << linkFileName << endl;
			exit(0);
		}
		ifsLink >> LinkNum;
		Link.resize(LinkNum,2);
		for(int i=0; i<LinkNum; i++){
			ifsLink >> Link(i,0) >> Link(i,1);
		}
	}else{
		cout << "make link." << endl;
		////---- テトラをコネクションに格納しなおす ----////
		list<string> tetlist;
		int linkCount = 0;
		for (int i = 0; i < TetNum; i++) {
			// tetraを構成するコネクションに分解
			stringstream ssTet[6];
			ssTet[0] << Tetra(i,0) << " " << Tetra(i,1);
			ssTet[1] << Tetra(i,1) << " " << Tetra(i,2);
			ssTet[2] << Tetra(i,2) << " " << Tetra(i,0);
			ssTet[3] << Tetra(i,0) << " " << Tetra(i,3);
			ssTet[4] << Tetra(i,1) << " " << Tetra(i,3);
			ssTet[5] << Tetra(i,2) << " " << Tetra(i,3);

			string str[6];
			for (int j = 0; j < 6; j++){
				str[j] = ssTet[j].str();
			}

			// 重複しているコネクションは無視する
			for (int j = 0; j < 6; j++) {
				bool same_flag = false;
				list<string>::iterator it = tetlist.begin();
				while (it != tetlist.end()) {
					stringstream tet_list;
					int num_list[2] = {0,0};
					tet_list.str(*it);
					tet_list >> num_list[0] >> num_list[1];

					stringstream tet_tmp;
					int num_tmp[2] = {0,0};
					tet_tmp.str(str[j]);
					tet_tmp >> num_tmp[0] >> num_tmp[1];

					if (comp2int(num_list,num_tmp)) {
						same_flag = true;
						break;
					}
					++it;
				}
				if(!same_flag){
					tetlist.push_back(str[j]);
					++linkCount;
				}
			}
		}

		LinkNum = linkCount;
		Link.resize(LinkNum,2);

		int list_count = 0;
		list<string>::iterator it = tetlist.begin();
		while (it != tetlist.end()) {
			stringstream ss;
			ss << *it;
			ss >> Link(list_count,0) >>Link(list_count,1);
			++ it;
			++ list_count;
		}

		ofstream ofsLink(linkFilePath.c_str());
		ofsLink << LinkNum << endl;
		for(int i=0; i<LinkNum; i++){
			ofsLink << Link(i,0) << " " << Link(i,1) << endl;
		}
	}

	K.resize(LinkNum);
	K = t_VectorX_f ::Ones(LinkNum) * spring;

	D.resize(LinkNum);
	D = t_VectorX_f ::Ones(LinkNum) * damper;

	////---- バネ長の配列確保・初期化 ----////
	Len.resize(LinkNum);
	InitLen.resize(LinkNum);
	LenPrev.resize(LinkNum);

	for (int i = 0; i < LinkNum; i++) {
		int index_a, index_b;
		index_a = Link(i,0);
		index_b = Link(i,1);

		// バネの自然長を求める
		t_Vector3_f  tmpInitA;
		t_Vector3_f  tmpInitB;
		tmpInitA = Pos.row(index_a).transpose();
		tmpInitB = Pos.row(index_b).transpose();
		InitLen(i) = t_Vector3_f (tmpInitA-tmpInitB).norm();
	}
	Len = InitLen;
	LenPrev = InitLen;


	cout << "SpringMass() End" << endl;
}

void SpringMass::Fix(){
	if(FixedNodeList.rows()>0){
		for(int i=0; i<FixedNodeList.rows(); i++)
			Status(FixedNodeList(i)) = FixedFlag;
	}else{
		cout << "FixedNode" << endl;
		int FixedNodes = 0;
		for (int i = 0; i < PosNum; i++) {
			if(InitPos(i,2)<=0){ //Z=0のノードを固定点とする
				Status(i) = FixedFlag;
				++FixedNodes;
				cout << i << " ";
			}
		}
		cout << endl;
		cout << "FixedNodes = " << FixedNodes << endl;
	}
}

void SpringMass::Contact(){
	if(ContactNodeList.rows()>0){
		for(int i=0; i<ContactNodeList.rows(); i++)
			Status(ContactNodeList(i)) = ContactFlag;
	}else{
		cout << "ContactNode" << endl;
		int ContactNodes = 0;
		for (int i = 0; i < PosNum; i++) {
			if (InitPos(i, 2) >= 0.01) { //Zcontact以上のノードを強制変位点とする
				Status(i) = ContactFlag;
				++ContactNodes;
				cout << i << " ";
			}
		}
		cout << endl;
		cout << "ContactNodes = " << ContactNodes << endl;
	}
}

void SpringMass::Unfix(){
	for(int i=0; i<PosNum; i++){
		if(Status(i)==FixedFlag)
			Status(i) = InternalFlag;
	}
}

void SpringMass::UcontactDisplacement(const t_Vector3_f & Translation, const t_Quaternion_f& Rotation){
	t_Quaternion_f InitPosQ, PosQ;
	for(int i=0; i<PosNum; i++){
		if(Status(i)==ContactFlag){
//			InitPosQ = t_Quaternion_f(0, InitPos(i,0), InitPos(i,1), 0);
//			PosQ = Rotation * InitPosQ * Rotation.inverse();
//			Pos.row(i) = PosQ.vec().transpose()+Translation.transpose();
			Pos.row(i) = InitPos.row(i) + Translation.transpose();
		}
	}
}

void SpringMass::Transport(const t_Vector3_f & trans){
	for(int i=0; i<PosNum; i++)
		Pos.row(i) += trans.transpose();
}

void SpringMass::ForceField() {
	cout << "CalcForce() start" << endl;
	Force = t_MatrixX_f ::Zero(PosNum,3);
	LenPrev = Len;
	for (int i = 0; i < LinkNum; i++) {
		int index_a, index_b;
		index_a = Link(i,0);
		index_b = Link(i,1);

		// 現在のバネの長さを求める
		t_Vector3_f  A,B;
		A = Pos.row(index_a).transpose();
		B = Pos.row(index_b).transpose();
		Len(i) = t_Vector3_f (A-B).norm();

//		// バネによる力を求める
		for (int j = 0; j < 3; j++) {
			Force(index_a, j) += K(i) * (Len(i) - InitLen(i))
					* (Pos(index_b,j) - Pos(index_a,j)) / Len(i);
			Force(index_b, j) += -K(i) * (Len(i) - InitLen(i))
					* (Pos(index_b,j) - Pos(index_a,j)) / Len(i);
		}
//		// ダンパによる力を求める
		for (int j = 0; j < 3; j++) {
			Force(index_a, j) += D(i) * (Len(i) - LenPrev(i)) / dt
					* (Pos(index_b,j) - Pos(index_a,j)) / Len(i);
			Force(index_b, j) += -D(i) * (Len(i) - LenPrev(i)) / dt
					* (Pos(index_b,j) - Pos(index_a,j)) / Len(i);
		}
	}
	// 重力による力を求める
	for (int i = 0; i < PosNum; i++) {
		Force(i,2) += -gravity * M(i);
	}

	cout << "CalcForce() end" << endl;
}

void SpringMass::ContactForce(t_Vector3_f & toolForce){
	t_Vector3_f  tForce;
	tForce << 0,0,0;
	for(int i=0; i<PosNum; i++){
		if(Status(i)==ContactFlag){
			tForce += Force.row(i).transpose();
		}
	}
	toolForce = tForce;
}

void SpringMass::CalcPos() {
	cout << "CalcPos() Start" << endl;
	PosPrev2 = PosPrev1;
	PosPrev1 = Pos;
	VelPrev2 = VelPrev1;
	VelPrev1 = Vel;
	AclPrev2 = AclPrev1;
	AclPrev1 = Acl;

	for (int i = 0; i < PosNum; i++) {
		if (Status(i) == InternalFlag || Status(i) == SurfaceFlag){
			switch(integral){
			case Trapezoidal:
				Acl.row(i) = Force.row(i) / M(i);
				Vel.row(i) = VelPrev1.row(i) + dt * (Acl.row(i) + AclPrev1.row(i)) / 2.0;
				Pos.row(i) = PosPrev1.row(i) + dt * (Vel.row(i) + VelPrev1.row(i)) / 2.0;
				break;
			case Euler:
				Acl.row(i) = Force.row(i) / M(i);
				Vel.row(i) = VelPrev1.row(i) + dt * Acl.row(i);
				Pos.row(i) = PosPrev1.row(i) + dt * Vel.row(i);
				break;
			}
		}
	}

	cout << "CalcPos() End" << endl;
	if(delay_time!=0)
		usleep(delay_time);
}

void SpringMass::CollisionDetection(t_f depth){
//	t_f offset = 0.5;
//	t_f pdepth = depth + offset;
//	for(int i=0; i<PosNum; i++){
//		float floorwidth = 50.0;
//		if(Pos(i,2)<pdepth && Pos(i,0)<floorwidth/2.0 && Pos(i,0)> -floorwidth/2.0 && Pos(i,1)<floorwidth/2.0 && Pos(i,0)> -floorwidth/2.0 && Vel(i,2)<0){
//			t_f penalty=0;
//			penalty = pdepth - Pos(i,2);
//			Force(i,2) += penalty*KFLOOR - Vel(i,2)*DFLOOR;
//		}
//	}
}

SpringMass::~SpringMass() {
}


bool SpringMass::comp2int(int x[2], int y[2]){
	// 要素の組み合わせが同じだったらtrue, 違ってたらfalseを返す
	if(x[0]==y[0] && x[1]==y[1])
		return true;
	else if(x[0]==y[1] && x[1]==y[0])
		return true;
	else
		return false;
}

void SpringMass::ReadConfig(const char* confFilePath){
	cout << "Config start" << endl;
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
			if(tag=="Mass")	mass = atof(value.c_str());
			if(tag=="Spring")	spring = atof(value.c_str());
			if(tag=="Damper")	damper = atof(value.c_str());
			if(tag=="Dt")		dt = atof(value.c_str());
			if(tag=="Integration") integral = Integration(atoi(value.c_str()));
			if(tag=="Delay") delay_time = atoi(value.c_str());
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


