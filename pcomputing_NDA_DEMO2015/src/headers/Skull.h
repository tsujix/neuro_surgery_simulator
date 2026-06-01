/*
 * Skull.h
 *
 *  Created on: Jan 10, 2014
 *      Author: tsujita
 */

#ifndef SKULL_H_
#define SKULL_H_
#include "define.h"
#include "Rigid.h"
using namespace::std;



class Skull: public Rigid{
public:
	Skull(const char* , const t_Vector3_f& , const t_Quaternion_f&) ;
	virtual ~Skull();
	VectorXi Status;
	t_VectorX_f u;		///<変位（強制変位を記録するために用意した）
};


#endif /* SKULL_H_ */
