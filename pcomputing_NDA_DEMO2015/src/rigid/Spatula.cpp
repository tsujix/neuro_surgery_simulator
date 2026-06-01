/*
 * Spatula.cpp
 *
 *  Created on: Jan 13, 2014
 *      Author: tsujita
 */

#include "Spatula.h"

namespace std {

Spatula::Spatula(const char* filepath, const t_Vector3_f& TransW, const t_Quaternion_f& RotW):
		Rigid(filepath,TransW,RotW){
	visual_flag=false;
	DetectionPosNum=PosNum;
	DetectionSurNum=SurNum;
	DetectionInitPos=&InitPos;
	DetectionPos=&Pos;
	DetectionSurface=&Surface;
	collision = NULL;

}

Spatula::Spatula(const char* filepath, const char* filepath2, const t_Vector3_f& TransW, const t_Quaternion_f& RotW):
	Rigid(filepath,TransW,RotW){
	collision= new Rigid(filepath2,TransW,RotW);
	visual_flag=true;
	DetectionPosNum=collision->PosNum;
	DetectionSurNum=collision->SurNum;
	DetectionInitPos=&collision->InitPos;
	DetectionPos=&collision->Pos;
	DetectionSurface=&collision->Surface;

}

void Spatula::CalcPos(const t_Vector3_f& Translation, const t_Quaternion_f Rotation){

	t_Quaternion_f InitPosQ, PosQ;
	Trans =  TransWorld + Translation;
	Rot = Rotation * RotWorld ;

	pthread_mutex_lock(&mutex);
	for(int i=0; i<PosNum; i++){
		InitPosQ = t_Quaternion_f(0, InitPos(i,0), InitPos(i,1), InitPos(i,2));
		PosQ = Rot * InitPosQ * Rot.inverse();
		Pos.row(i) = PosQ.vec().transpose() + Trans.transpose();
	}


	if(visual_flag)collision->CalcPos(Translation,Rotation);
	pthread_mutex_unlock(&mutex);

}


Spatula::~Spatula() {
	// TODO Auto-generated destructor stub
}

} /* namespace std */
