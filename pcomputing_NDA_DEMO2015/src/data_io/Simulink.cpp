/*
 * Simulink.cpp
 *
 *  Created on: Jan 16, 2014
 *      Author: tsujita
 */

#include "Simulink.h"
#include "SocketSrv.h"
#include "Spatula.h"
#include "GetTime.h"
#include "Rigid.h"


namespace std {

Simulink::Simulink(int port){
	port_num=port;
	bind=false;
	num_data=0;
	for(int i=0;i<MAX_SEND;++i) flags[i]=false;


}

Simulink::~Simulink() {
	// TODO Auto-generated destructor stub
}

void Simulink::Bind(){
	if(num_data<1) return;
	socket = new SocketSrv(port_num);
	bind=true;
}

void Simulink::Send(){
	if(num_data<1) return;
	if(socket->ConnectOrBreak==SocketSrv::Break) return;

	///時間
	if(flags[time]==true){
		for(int i=0;i<MaxTimes-1;++i)
			socket->send((double)(GT->time(i+1)-GT->time(i))*1000.);
		socket->send(GT->StartToNow()*1000.);


	}else{
		for(int i=0;i<MaxTimes;i++)socket->send(0.);
	}

	///脳情報
	if(flags[brain]==true){
		socket->send(Brain->K.rows());
		socket->send(Brain->SurNum);
		socket->send((double)Brain->ContactNodes);
	}else{
		for(int i=0;i<3;i++)socket->send(0.);
	}

	///脳情報
	if(flags[tool]==true){
		socket->send((double)Tool->Force(0));
		socket->send((double)Tool->Force(1));
		socket->send((double)Tool->Force(2));
	}else{
		for(int i=0;i<3;i++)socket->send(0.);
	}




}

void Simulink::add(FEM *obj){
	Brain=obj;
	flags[brain]=true;
	++num_data;
}



void Simulink::add(GetTime *obj){
	GT=obj;
	flags[time]=true;
	++num_data;
}

void Simulink::add(Rigid *obj){
	Tool=obj;
	flags[tool]=true;
	++num_data;
}



} /* namespace std */


