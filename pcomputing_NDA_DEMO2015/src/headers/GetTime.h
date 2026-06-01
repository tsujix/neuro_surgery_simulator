/*
 * GetTime.h
 *
 *  Created on: Jan 16, 2014
 *      Author: tsujita
 */

#ifndef GETTIME_H_
#define GETTIME_H_

#include "define.h"
#include "GetTimeofDay.h"

namespace std {

class GetTime {
public:
	GetTime(int);
	virtual ~GetTime();
	void 	get(int);
	double StartToNow();
	VectorXd time;
protected:
	int loop;
	int col;

};

} /* namespace std */

#endif /* GETTIME_H_ */
