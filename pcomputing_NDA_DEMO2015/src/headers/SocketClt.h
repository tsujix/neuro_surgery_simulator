/*
 * SocketClt.h
 *  ソケットクライアント
 *  Created on: 2012/07/18
 *      Author: tsujita
 */

#ifndef SOCKET_H_
#define SOCKET_H_
#include "FEM.h"

#define SOCKET_ERROR (-1)

class SocketClt {
public:
	SocketClt();
	virtual ~SocketClt();
	int SendPos(FEM);
	int SendSur(FEM);
	int SendContactForce(FEM);
	int InitSocket(char*,unsigned short int);
	int SendEoD();

private:
	int dstSocket;
};



#endif /* SOCKET_H_ */
