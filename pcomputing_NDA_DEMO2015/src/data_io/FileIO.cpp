/*
 * FileIO.cpp
 *
 *  Created on: 2012/07/04
 *      Author: tsujita
 */

#include "FileIO.h"
#include "Log.h"
#include <fstream>
#include <string>
#include <iostream>
#include <stdlib.h>
#include <vector>
#include <algorithm>
#include <unordered_map>
#include "GetTimeofDay.h"
#include "dirope.h"
#include "define.h"
using namespace std;

namespace {
struct FaceKey {
	int v[3];

	bool operator==(const FaceKey& other) const {
		return v[0] == other.v[0] && v[1] == other.v[1] && v[2] == other.v[2];
	}
};

struct FaceKeyHash {
	size_t operator()(const FaceKey& key) const {
		size_t h = 1469598103934665603ull;
		for(int i = 0; i < 3; ++i) {
			h ^= static_cast<size_t>(key.v[i] + 0x9e3779b9);
			h *= 1099511628211ull;
		}
		return h;
	}
};

struct FaceRecord {
	Vector3i oriented;
	int tet;
	int count;
};
}



FileIO::FileIO() {
	PosNum=0;
	TetNum=0;
	SurNum=0;
}

FileIO::~FileIO() {
}

int FileIO::DataLoad(const char* MeshFilePath) {

	//////////////////Mshファイルの読み込み//////////////////////
	ifstream ifs;
	ifs.open(MeshFilePath);
	if(!ifs){
		cout << MeshFilePath << ": cannot open." << endl;
		abort();
	}

	string tmp;
	stringstream ss;
	int sute;

	// mshファイルのフォーマットを判定する GiDそのまま: new_format, 旧フォーマット: old_format
	enum format{old_format, new_format};
	enum format f = old_format;

	while(getline(ifs,tmp)){
		if(strstr(tmp.c_str(),"Coordinate") != NULL || strstr(tmp.c_str(),"Coordinates") != NULL){
			f = new_format;
			cout << MeshFilePath << " is new format msh file" << endl;
			break;
		}
	}
	ifs.close();

	if(f==new_format){
		ifs.open(MeshFilePath);
		if(!ifs){
			cout << MeshFilePath << ": cannot open." << endl;
			abort();
		}
		// "Coorinate"まで読み捨てる
		while(getline(ifs,tmp))
			if(strstr(tmp.c_str(),"Coordinate") != NULL || strstr(tmp.c_str(),"Coordinates") != NULL )break;
		// "end coordinates"までInitPos,Posに格納する
		PosNum = 0;
		vector< t_Vector3_f > PosVec;
		PosVec.reserve(100);
		t_Vector3_f PosTmp;
		while(getline(ifs,tmp)){
			if(strstr(tmp.c_str(),"End Coordinates") != NULL || strstr(tmp.c_str(),"end coordinates") != NULL) break;
			ss.clear();
			ss.str("");
			ss << tmp;
			ss >> sute >> PosTmp[0] >> PosTmp[1] >> PosTmp[2];
			PosVec.push_back(PosTmp);
			++PosNum;
		}

		InitPos.resize(PosNum,3);
		for(int i=0; i<PosNum; i++)
			InitPos.row(i) = PosVec[i].transpose() / 1000 ;

		// "Elements"まで読み捨てる
		while(getline(ifs,tmp))
			if(strstr(tmp.c_str(),"Elements") != NULL)break;

		// "end elements"までSurfaceに格納する
		TetNum = 0;
		vector< Vector4i > TetVec;
		TetVec.reserve(100);
		Vector4i TetTmp;
		while(getline(ifs,tmp)){
			if(strstr(tmp.c_str(),"End Elements") != NULL || strstr(tmp.c_str(),"end elements") != NULL ) break;
			ss.clear();
			ss.str("");
			ss << tmp;
			ss >> sute >> TetTmp[0] >> TetTmp[1] >> TetTmp[2] >> TetTmp[3];
			TetVec.push_back(TetTmp);
			++TetNum;
		}
		Tetra.resize(TetNum,4);
		Vector4i ones;
		ones << 1,1,1,1;
		for(int i=0; i<TetNum; i++)
			Tetra.row(i) = TetVec[i].transpose()-ones.transpose(); // GiDは1から始まる番号、これを0から始まる番号に直す
		ifs.close();
	}
	else if(f==old_format){
		cout << MeshFilePath << " is old format msh file" << endl;
		ifs.open(MeshFilePath);
		if(!ifs){
			cout << MeshFilePath << ": cannot open." << endl;
			abort();
		}
		ifs >> PosNum >> TetNum;
		InitPos.resize(PosNum,4);
		Tetra.resize(TetNum,4);
		t_Vector3_f PosTemp;
		for(int i=0; i<PosNum; i++){
			ifs >> sute >> PosTemp(0) >> PosTemp(1) >> PosTemp(2);
			PosTemp = PosTemp / 1000.0;
			InitPos.row(i) = PosTemp.transpose()*10;
		}
		Vector4i TetTemp;
		for(int i=0; i<TetNum; i++){
			ifs >> sute >> TetTemp(0) >> TetTemp(1) >> TetTemp(2) >> TetTemp(3);
			--TetTemp(0);
			--TetTemp(1);
			--TetTemp(2);
			--TetTemp(3);
			Tetra.row(i) = TetTemp.transpose();
		}
		ifs.close();
	}

	// Surface, SurNum, SurToTet, TetToSur の作成
	MakeSurface();

	// NodeToTetの作成
	NodeToTet.resize(PosNum);
	int nodeOfTet;
	for(int i=0; i<TetNum; i++){
		for(int j=0; j<4; j++){
			nodeOfTet = Tetra(i,j);
			NodeToTet[nodeOfTet].push_back(i);
		}
	}


	cout << " ========= Model infomation =========" << endl;
	cout << "Number of nodes    = " <<PosNum << endl;
	cout << "Number of tetras   = " <<TetNum << endl;
	cout << "Number of surfaces = " <<SurNum << endl;
	cout << endl;

	//////////////////拡大縮小・平行移動・回転//////////////////////
//	InitDilationContraction(5);
//	double theta= -M_PI/2;
//	double a = 0;
//	double b = 0;
//	double c = 1;
//	InitRotation(t_Quaternion_f(cos(theta/2),a*sin(theta/2),b*sin(theta/2),c*sin(theta/2)));
//	InitTranslation(t_Vector3_f(0,0.025,0));
//
//	ofstream ofsnew("pos.dat");
//	for(int i=0; i<PosNum; i++){
//		ofsnew << i+1 << " " << InitPos.row(i)*1000 << endl;
//	}

	return EXIT_SUCCESS;
}



void FileIO::MakeSurface(){

	vector<FaceRecord> faces;
	faces.reserve(TetNum * 4);
	unordered_map<FaceKey, int, FaceKeyHash> faceMap;
	faceMap.reserve(TetNum * 4);

	Vector3i triangle;
	t_Vector3_f G;	// 四面体の重心
	t_Vector3_f g;	// 着目する三角形の重心
	t_Vector3_f Gg;	// 四面体の重心から見た着目する三角形の重心
	t_Vector3_f n;	// 着目する面の法線ベクトル
	t_Vector3_f A,B;	// 法線ベクトルを計算するための三角形の辺ベクトル
	int tnode[4][3]={{0,1,2},{0,1,3},{0,2,3},{1,2,3}};
	TetToSur = t_MatrixX_i::Zero(TetNum,5);

	for (int j = 0; j < TetNum; j++) {
		G.transpose() =
				(InitPos.row((int)Tetra(j,0))
				+InitPos.row((int)Tetra(j,1))
				+InitPos.row((int)Tetra(j,2))
				+InitPos.row((int)Tetra(j,3)))*0.25;

		// 四面体の各面についてのループ
		for (int k = 0; k < 4; k++) {
			triangle(0) = Tetra(j,tnode[k][0]);
			triangle(1) = Tetra(j,tnode[k][1]);
			triangle(2) = Tetra(j,tnode[k][2]);

			g.transpose() = ( InitPos.row((int)triangle(0)) + InitPos.row((int)triangle(1)) + InitPos.row((int)triangle(2)) ) * 0.333333333333;
			Gg = g - G;
			A.transpose() = InitPos.row((int)triangle(1)) - InitPos.row((int)triangle(0));
			B.transpose() = InitPos.row((int)triangle(2)) - InitPos.row((int)triangle(0));
			n = A.cross(B);

			// 法線ベクトルが四面体の外向きならばそのまま
			// 内向きならば三角形の頂点リストの順番を入れ替える
			if (n.transpose()*Gg >= 0.0) {
				// keep order
			}
			else {
				int tbuf = triangle(1);
				triangle(1) = triangle(2);
				triangle(2) = tbuf;
			}

			FaceKey key = {{triangle(0), triangle(1), triangle(2)}};
			sort(key.v, key.v + 3);

			unordered_map<FaceKey, int, FaceKeyHash>::iterator it = faceMap.find(key);
			if(it == faceMap.end()) {
				FaceRecord record;
				record.oriented = triangle;
				record.tet = j;
				record.count = 1;
				faces.push_back(record);
				faceMap[key] = static_cast<int>(faces.size()) - 1;
			}
			else {
				++faces[it->second].count;
			}
		}
	}

	int sCount=0;	// 重複しない三角形カウンタ
	vector<int> surfaceTmp;
	vector<int> surToTetTmp;
	surfaceTmp.reserve(faces.size());
	surToTetTmp.reserve(faces.size());
	for (int i = 0; i < static_cast<int>(faces.size()); i++){
		if(faces[i].count == 1){
			surfaceTmp.push_back(i);
			int tetsurnum = TetToSur(faces[i].tet,0) + 1;
			TetToSur(faces[i].tet,0) = tetsurnum;
			TetToSur(faces[i].tet,tetsurnum) = sCount;
			surToTetTmp.push_back(faces[i].tet);
			++sCount;
		}
	}

	// Surfaceの作成
	SurNum = sCount;
	Surface.resize(SurNum,3);
	for (int i = 0; i < SurNum; i++)
		Surface.row(i) = faces[surfaceTmp[i]].oriented.transpose();

	// SurToTetの作成
	SurToTet.resize(SurNum);
	for(int i=0; i<SurNum; i++)
		SurToTet(i) = surToTetTmp[i];

}


void FileIO::InitDilationContraction(double dil){
	InitPos = InitPos * dil;
}

void FileIO::InitTranslation(const t_Vector3_f& trans){
	for(int i=0; i<PosNum; i++)
		InitPos.row(i) += trans.transpose();
}

void FileIO::InitRotation(const t_Quaternion_f& Rotation){
	t_Quaternion_f InitPosQ, RotPosQ;
	for(int i=0; i<PosNum; i++){
		InitPosQ = t_Quaternion_f(0, InitPos(i,0), InitPos(i,1), InitPos(i,2));
		RotPosQ = Rotation * InitPosQ * Rotation.inverse();
		InitPos.row(i) = RotPosQ.vec().transpose() ;
	}
}
