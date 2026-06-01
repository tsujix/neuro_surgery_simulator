/*
 * Skull.cpp
 *
 *  Created on: Jan 10, 2014
 *      Author: tsujita
 */

#include "Skull.h"
#define InternalFlag	0
#define SurfaceFlag 	1
#define ContactFlag		2
#define FixedFlag		3



using namespace::std;

Skull::Skull(const char* filepath, const t_Vector3_f& TransW, const t_Quaternion_f& RotW):
		Rigid(filepath,TransW,RotW){
	Status=VectorXi::Zero(this->PosNum);
	u=t_VectorX_f::Zero(this->PosNum*3);
	for(int i=0;i<this->PosNum;++i) Status(i)=SurfaceFlag;
}

Skull::~Skull() {
	// TODO Auto-generated destructor stub
}


