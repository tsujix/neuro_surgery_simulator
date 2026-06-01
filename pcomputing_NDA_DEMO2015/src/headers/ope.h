/*
 * ope.h
 *
 *  Created on: 2012/07/09
 *      Author: tsujita
 */

#ifndef OPE_H_
#define OPE_H_

#include "Eigen/Dense"
#include "define.h"
using namespace std;


class ope {
public:
	ope();
	virtual ~ope();
	t_f determinant3x3(t_Matrix3_f);
};


#endif /* OPE_H_ */
