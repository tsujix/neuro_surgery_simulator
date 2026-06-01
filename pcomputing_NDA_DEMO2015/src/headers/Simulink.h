/*
 * Simulink.h
 *
 *  Created on: Jan 16, 2014
 *      Author: tsujita
 */

#include "SocketSrv.h"
#include "StiffnessWarpingFEM.h"
#include "define.h"
#include "GetTime.h"
#include "Rigid.h"

#define MAX_SEND (10)
#ifndef SIMULINK_H_
#define SIMULINK_H_

namespace std {

class Simulink {
public:
	Simulink(int);
	virtual ~Simulink();
	void Send();
	void Bind();
	void add(FEM *);
	void add(GetTime *);
	void add(Rigid *);
	bool bind;
private:
	SocketSrv *socket;
	FEM *Brain;
	GetTime *GT;
	Rigid *Tool;
	int port_num;
	bool flags[MAX_SEND];
	enum {time,brain,tool,collision};
	int num_data;
};

} /* namespace std */

#endif /* SIMULINK_H_ */
