/*
 * Aspirator.cpp
 *
 *  Created on: Jan 10, 2014
 *      Author: tsujita
 */

#include "Aspirator.h"


namespace std {

Aspirator::Aspirator(const char* filepath, const t_Vector3_f& TransW, const t_Quaternion_f& RotW):
						Rigid(filepath,TransW,RotW){
	// TODO Auto-generated constructor stub

}

Aspirator::~Aspirator() {
	// TODO Auto-generated destructor stub
}

} /* namespace std */
