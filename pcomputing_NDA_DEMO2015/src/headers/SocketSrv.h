/*
 * SocketSrv.h
 *
 *  Created on: Jan 16, 2014
 *      Author: tsujita
 */

#ifndef SOCKETSRV_H_
#define SOCKETSRV_H_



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

namespace std {

class SocketSrv {
	int sock0;
	struct sockaddr_in addr;
	struct sockaddr_in client;
	unsigned int len;
	int sock;
public:
	enum {Connect, Break};
	int ConnectOrBreak;
	explicit SocketSrv(const int port);
	~SocketSrv() ;
	void write_c(const std::string send_data);
	void send(double);
	void send(int);
	std::string read_c();
	void open_c(const int port);
	void close_c();
};
} /* namespace std */

#endif /* SOCKETSRV_H_ */
