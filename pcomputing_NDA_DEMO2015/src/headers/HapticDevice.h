/*
 * HapticDevice.h
 *
 *  Created on: 2012/10/10
 *      Author: sase
 */

#ifndef HAPTICDEVICE_H_
#define HAPTICDEVICE_H_


#include <iostream>
#include <string>
#include <sstream>
#include <stdio.h>
#include <stdlib.h> // for exit()
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h> // for TCP_NODELAY
#include <unistd.h>
#include <errno.h>
#include <arpa/inet.h> // for inet_addr()
#include <string.h> // for memset()
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "define.h"
#include "SocketSrv.h"

enum {TakeOff, Landed, Ready};



class HapticDevice{
public:
	Eigen::Vector3d Fvr;
	Eigen::Vector3d Pos;
	Eigen::Quaterniond Rot;
	HapticDevice(int port);
	~HapticDevice();
	void getMsg(int *);
	void getPosRot(t_Vector3_f& Translation, t_Quaternion_f& Rotation);
	void getPosRot(t_Vector3_f& Translation, t_Quaternion_f& Rotation,bool&,bool&);
	void getPosRot(t_Vector3_f& Translation, t_Quaternion_f& Rotation,bool&,bool&,int&);
	void setForce(const Eigen::Vector3d& toolForce);
	void setForce(const Eigen::Vector3f& toolForce);
	void setForce(const Eigen::Vector3d& toolForce,int);
	void setForce(const Eigen::Vector3f& toolForce,int);
	void setMsg(int );
	int state(); // Online or Offline
	enum{Online, Offline};
private:
	SocketSrv socket;
};


#endif /* HAPTICDEVICE_H_ */
