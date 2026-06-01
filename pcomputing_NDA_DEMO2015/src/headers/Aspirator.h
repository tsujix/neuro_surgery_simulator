/*
 * Aspirator.h
 *
 *  Created on: Jan 10, 2014
 *      Author: tsujita
 */

#ifndef ASPIRATOR_H_
#define ASPIRATOR_H_

#include "define.h"
#include "Rigid.h"

namespace std {

class Aspirator:public Rigid {
public:
	Aspirator(const char* , const t_Vector3_f&, const t_Quaternion_f& );
	virtual ~Aspirator();
};

} /* namespace std */

#endif /* ASPIRATOR_H_ */
