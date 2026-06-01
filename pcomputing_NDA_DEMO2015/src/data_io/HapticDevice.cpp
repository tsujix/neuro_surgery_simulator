/*
 * HapticDevice.cpp
 *
 *  Created on: 2012/10/10
 *      Author: sase
 */
#include "define.h"
#include "HapticDevice.h"


using namespace std;
using namespace Eigen;


HapticDevice::HapticDevice(int port) : socket(port){
	cout << "Haptic Device detected. PORT:" << port << endl;
}

HapticDevice::~HapticDevice() {

}


void HapticDevice::getMsg(int *msg) {
	stringstream ss;
	string recv;
	int message;
	recv = socket.read_c();
	ss.str("");	ss.clear();
	ss.str(recv.c_str());
	ss >> message;
	*msg=message;

}
void HapticDevice::getPosRot(t_Vector3_f& Translation, t_Quaternion_f& Rotation) {
	stringstream ss;
	string recv;
	Vector3d recvPos;
	double recvRot[4];
	int b1, b2;
	recv = socket.read_c();
	ss.str("");	ss.clear();
	ss.str(recv.c_str());
	ss >> recvPos(0) >> recvPos(1) >> recvPos(2) >> recvRot[0] >> recvRot[1] >> recvRot[2] >> recvRot[3] ;

#ifdef FLOAT
	float recvRotf[4];
	Vector3f recvPosf;
	for(int i=0;i<4;i++) recvRotf[i]=(float)recvRot[i];
	for(int i=0;i<3;i++) recvPosf(i)=(float)recvPos(i);
	Translation = recvPosf;
	Rotation = t_Quaternion_f(recvRotf[0],recvRotf[1],recvRotf[2],recvRotf[3]);
#else
	Translation = recvPos;
	Rotation = t_Quaternion_f(recvRot[0],recvRot[1],recvRot[2],recvRot[3]);
#endif

}


void HapticDevice::getPosRot(t_Vector3_f& Translation, t_Quaternion_f& Rotation, bool& button1, bool& button2) {
	stringstream ss;
	string recv;
	Vector3d recvPos;
	double recvRot[4];
	int b1, b2;
	recv = socket.read_c();
	ss.str("");	ss.clear();
	ss.str(recv.c_str());
	ss >> recvPos(0) >> recvPos(1) >> recvPos(2) >> recvRot[0] >> recvRot[1] >> recvRot[2] >> recvRot[3] >> b1 >> b2;

#ifdef FLOAT
	float recvRotf[4];
	Vector3f recvPosf;
	for(int i=0;i<4;i++) recvRotf[i]=(float)recvRot[i];
	for(int i=0;i<3;i++) recvPosf(i)=(float)recvPos(i);
	Translation = recvPosf;
	Rotation = t_Quaternion_f(recvRotf[0],recvRotf[1],recvRotf[2],recvRotf[3]);
#else
	Translation = recvPos;
	Rotation = t_Quaternion_f(recvRot[0],recvRot[1],recvRot[2],recvRot[3]);
#endif

	button1 = (b1!=0);
	button2 = (b2!=0);
}

void HapticDevice::getPosRot(t_Vector3_f& Translation, t_Quaternion_f& Rotation, bool& button1, bool& button2,int &msg) {
	stringstream ss;
	string recv;
	Vector3d recvPos;
	double recvRot[4];
	int b1, b2, message;
	recv = socket.read_c();
	ss.str("");	ss.clear();
	ss.str(recv.c_str());
	ss >> recvPos(0) >> recvPos(1) >> recvPos(2) >> recvRot[0] >> recvRot[1] >> recvRot[2] >> recvRot[3] >> b1 >> b2 >> message;

#ifdef FLOAT
	float recvRotf[4];
	Vector3f recvPosf;
	for(int i=0;i<4;i++) recvRotf[i]=(float)recvRot[i];
	for(int i=0;i<3;i++) recvPosf(i)=(float)recvPos(i);
	Translation = recvPosf;
	Rotation = t_Quaternion_f(recvRotf[0],recvRotf[1],recvRotf[2],recvRotf[3]);
#else
	Translation = recvPos;
	Rotation = t_Quaternion_f(recvRot[0],recvRot[1],recvRot[2],recvRot[3]);
#endif

	button1 = (b1!=0);
	button2 = (b2!=0);
	msg=message;
}

void HapticDevice::setForce(const Vector3d& toolForce) {
	stringstream ss;
	string send;
	ss.str(""); ss.clear();
	ss << toolForce(0) << " " << toolForce(1) << " " << toolForce(2);
	send = ss.str();
	socket.write_c(send);
}
void HapticDevice::setForce(const Vector3f& toolForce) {
	stringstream ss;
	string send;
	ss.str(""); ss.clear();
	ss << toolForce(0) << " " << toolForce(1) << " " << toolForce(2);
	send = ss.str();
	socket.write_c(send);
}

void HapticDevice::setForce(const Vector3d& toolForce,int msg) {
	stringstream ss;
	string send;
	ss.str(""); ss.clear();
	ss << toolForce(0) << " " << toolForce(1) << " " << toolForce(2) << " " << msg;
	send = ss.str();
	socket.write_c(send);
}
void HapticDevice::setForce(const Vector3f& toolForce,int msg) {
	stringstream ss;
	string send;
	ss.str(""); ss.clear();
	ss << toolForce(0) << " " << toolForce(1) << " " << toolForce(2) << " " <<msg;
	send = ss.str();
	socket.write_c(send);
}


void HapticDevice::setMsg(int msg) {
	socket.send(msg);
}

int HapticDevice::state(){
	return socket.ConnectOrBreak;
}

