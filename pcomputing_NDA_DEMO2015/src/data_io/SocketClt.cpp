/*
 * SocketClt.cpp
 *
 *  Created on: 2012/07/18
 *      Author: tsujita
 */

#include "SocketClt.h"
#include "define.h"
#include "FEM.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/tcp.h>




SocketClt::SocketClt(){

}

SocketClt::~SocketClt(){
	/* ソケット終了 */
	close(dstSocket);
}

int SocketClt::InitSocket(char *destination, unsigned short int port){
	/* sockaddr_in 構造体 */
	struct sockaddr_in dstAddr;


	/* sockaddr_in 構造体のセット */
	memset(&dstAddr, 0, sizeof(dstAddr));
	dstAddr.sin_port = htons(port);
	dstAddr.sin_family = AF_INET;
	dstAddr.sin_addr.s_addr = inet_addr(destination);

	/* ソケット生成 */
	dstSocket = socket(AF_INET, SOCK_STREAM, 0);

	 // バッファに書き込まれたデータをすぐ送る．
	int opt;
	opt = 1;
	if(setsockopt(dstSocket , IPPROTO_TCP, TCP_NODELAY, (char *)&opt, sizeof(int))==SOCKET_ERROR){
		cout << "setsockopt error ( TCP_NODELAY )" <<endl;
		exit(1);
	}
	//送信バッファサイズの指定
	opt = SNDBUF_SIZE;
	if (setsockopt(dstSocket, SOL_SOCKET, SO_SNDBUF, (void *)&opt, sizeof(int))==SOCKET_ERROR) {
		cout << "setsockopt error ( SO_SNDBUF )" <<endl;
		exit(1);
	}

	/* 接続 */
	cout << "Trying to connect to " << destination << endl;
	if(connect(dstSocket, (struct sockaddr *) &dstAddr, sizeof(dstAddr))==SOCKET_ERROR){
		cout << "connect error" << endl;;
		return EXIT_FAILURE;
	}
	return EXIT_SUCCESS;
}

int SocketClt::SendPos(FEM fem){

	//Linux同士なので、直接生データを送る。
	int retval;
	retval=send(dstSocket,(char *)&fem.PosNum,sizeof(fem.PosNum),0);
	if(retval==-1)
		cout << "send error=" << strerror(errno) << endl;


	for(int i=0;i<fem.PosNum;i++){
		for(int j=0;j<3;j++){
			retval=send(dstSocket,(char *)&fem.InitPos(i,j),sizeof(double),0);
			if(retval==-1)
					cout << "send error=" << strerror(errno) << endl;
		}
	}
	return EXIT_SUCCESS;
}


int SocketClt::SendSur(FEM fem){

	//Linux同士なので、直接生データを送る。
	int retval;
	retval=send(dstSocket,(char *)&fem.SurNum,sizeof(fem.SurNum),0);
	if(retval==-1)
		cout << "send error=" << strerror(errno) << endl;

	//表面ノード
	float pos;
	for(int i=0;i<fem.SurNum;i++){
		for(int j=0;j<3;j++){
			for(int k=0;k<3;k++){
				pos=(float)fem.Pos(fem.Surface(i,j),k);
				retval=send(dstSocket,(char *)&pos,sizeof(float),0);
				if(retval==-1)
					cout << "send error=" << strerror(errno) << endl;
			}
		}
	}

	return EXIT_SUCCESS;
}

int SocketClt::SendContactForce(FEM fem){

	//Linux同士なので、直接生データを送る。
	int retval;
	retval=send(dstSocket,(char *)&fem.ContactNodes,sizeof(fem.ContactNodes),0);
	if(retval==-1)
		cout << "send error=" << strerror(errno) << endl;

	//接触点位置と力
	float pos,force;
	for(int i=0;i<fem.ContactNodes;i++){
		for(int j=0;j<3;j++){
			pos=fem.Pos(fem.InvUSort(i),j);
			retval=send(dstSocket,(char *)&pos,sizeof(float),0);
			if(retval==-1)
				cout << "send error=" << strerror(errno) << endl;
		}
		for(int j=0;j<3;j++){
			force=fem.f_contact(i*3+j);
			retval=send(dstSocket,(char *)&force,sizeof(float),0);
			if(retval==-1)
				cout << "send error=" << strerror(errno) << endl;
		}
	}

	return EXIT_SUCCESS;
}

int SocketClt::SendEoD(){
	int retval,EoD;
	EoD=-1;
	retval=send(dstSocket,(char *)&EoD,sizeof(EoD),0);
	if(retval==-1){
		cout << "send error=" << strerror(errno) << endl;
		return EXIT_FAILURE;
	}
	return EXIT_SUCCESS;
}



