/*
 * Knife.cpp
 *
 *  Created on: 2013/07/02
 *      Author: sase
 */

#include "Knife.h"
#include "define.h"
using namespace Eigen;

Knife::Knife(const char* filepath,
		const t_Vector3_f& TransW,
		const t_Quaternion_f& RotW,
		const t_Vector3_f Tip,
		const t_Vector3_f Base,
		const t_Vector3_f CutDirection)
		:
		Rigid(filepath,TransW,RotW),
		InitPtip(Tip),InitPbase(Base),InitVcut(CutDirection)
{
	InitVcut.normalize();
	InitNray = (InitPbase-InitPtip).cross(InitVcut);
	InitNray.normalize();
	CalcPos(t_Vector3_f(0,0,0),t_Quaternion_f(1,0,0,0));
}

Knife::~Knife(){
	;
}

void Knife::CalcPos(const t_Vector3_f& Translation, const t_Quaternion_f Rotation){
	Rigid::CalcPos(Translation, Rotation);

	// 座標変換のためのプライベート変数を更新
	t_Quaternion_f InitPosQ, PosQ;

	// Ptipの回転、平行移動
	InitPosQ = t_Quaternion_f(0, InitPtip(0), InitPtip(1), InitPtip(2));
	PosQ = Rot * InitPosQ * Rot.inverse();
	Ptip = PosQ.vec() + Trans;

	// Pbaseの回転、平行移動
	InitPosQ = t_Quaternion_f(0, InitPbase(0), InitPbase(1), InitPbase(2));
	PosQ = Rot * InitPosQ * Rot.inverse();
	Pbase = PosQ.vec() + Trans;

	// Vcutの回転
	InitPosQ = t_Quaternion_f(0, InitVcut(0), InitVcut(1), InitVcut(2));
	PosQ = Rot * InitPosQ * Rot.inverse();
	Vcut = PosQ.vec(); // 平行移動は必要ない

	// Nrayの回転
	InitPosQ = t_Quaternion_f(0, InitNray(0), InitNray(1), InitNray(2));
	PosQ = Rot * InitPosQ * Rot.inverse();
	Nray = PosQ.vec(); // 平行移動は必要ない

}
