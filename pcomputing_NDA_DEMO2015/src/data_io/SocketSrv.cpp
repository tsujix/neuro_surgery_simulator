/*
 * SocketSrv.cpp
 *
 *  Created on: Jan 16, 2014
 *      Author: tsujita
 */

#include "SocketSrv.h"

using namespace::std;

SocketSrv::SocketSrv(const int port):ConnectOrBreak(Break) {
	/* ソケットの作成 */
	sock0 = socket(AF_INET, SOCK_STREAM, 0);
	if (sock0 < 0) {
		perror("socket");
		std::cout << errno << std::endl;
		exit(0);
	}
	/* ソケットの設定 */
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	addr.sin_addr.s_addr = INADDR_ANY;

	// バッファに書き込まれたデータをすぐ送る．
	{
		int opt = 1;
		int flg = setsockopt(sock0, IPPROTO_TCP, TCP_NODELAY,
				(char *) &opt, sizeof(int));
		if (flg == -1) {
			printf("setsockopt error ( TCP_NODELAY )\n");
			exit(1);
		}
	}
	{
		int opt = 65534;
		int flg = setsockopt(sock0, SOL_SOCKET, SO_SNDBUF,
				(void *) &opt, sizeof(int));
		if (flg == -1) {
			printf("setsockopt error ( SO_SNDBUF )\n");
			exit(1);
		}
	}
	{
		// bind error を出させない．
		int opt = 1;
		int flg = setsockopt(sock0, SOL_SOCKET, SO_REUSEADDR,
				(char *) &opt, sizeof(opt));
		if (flg == -1) {
			printf("setsockopt error ( SO_REUSEADDR )\n");
			exit(1);
		}
	}

	if (bind(sock0, (struct sockaddr *) &addr, sizeof(addr)) != 0) {
		perror("bind");
		std::cout << errno << std::endl;
		exit(0);
	}

	/* TCPクライアントからの接続要求を待てる状態にする */
	std::cout << "listen.\n" << std::endl;
	listen(sock0, 5);

	/* TCPクライアントからの接続要求を受け付ける */
	len = sizeof(client);
	sock = accept(sock0, (struct sockaddr *) &client, &len);
	if (sock < 0) {
		perror("accept");
		std::cout << errno << std::endl;
		exit(0);
	}

	ConnectOrBreak = Connect;
}
// デストラクタ
SocketSrv::~SocketSrv() {
	/* TCPセッションの終了 */
	close(sock);
	/* listen するsocketの終了 */
	close(sock0);
}

void SocketSrv::send(double send_data){
	int nrBytes = write(sock, &send_data, sizeof(double));
	if (nrBytes < 1) {
		perror("write");
		printf("errno %d\n", errno);
		ConnectOrBreak = Break;
	}
}

void SocketSrv::send(int send_data){
	int nrBytes = write(sock, &send_data, sizeof(int));
	if (nrBytes < 1) {
		perror("write");
		printf("errno %d\n", errno);
		ConnectOrBreak = Break;
	}
}

void SocketSrv::write_c(const std::string send_data){
	int nrBytes = write(sock, send_data.c_str(), send_data.size());
	if (nrBytes < 1) {
		perror("write");
		printf("errno %d\n", errno);
		ConnectOrBreak = Break;
	}
}


std::string SocketSrv::read_c(){
	/* サーバからデータを受信 */
	char buf[100];
	int n;
	memset(buf, 0, sizeof(buf));
	n = read(sock, buf, sizeof(buf));
	std::string tmp(buf);
	return tmp;
}

void SocketSrv::open_c(const int port){
	/* ソケットの作成 */
	sock0 = socket(AF_INET, SOCK_STREAM, 0);
	if (sock0 < 0) {
		perror("socket");
		std::cout << errno << std::endl;
		ConnectOrBreak = Break;
	}
	/* ソケットの設定 */
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	addr.sin_addr.s_addr = INADDR_ANY;

	// バッファに書き込まれたデータをすぐ送る．
	{
		int opt = 1;
		int flg = setsockopt(sock0, IPPROTO_TCP, TCP_NODELAY,
				(char *) &opt, sizeof(int));
		if (flg == -1) {
			printf("setsockopt error ( TCP_NODELAY )\n");
			exit(1);
		}
	}
	{
		int opt = 65534;
		int flg = setsockopt(sock0, SOL_SOCKET, SO_SNDBUF,
				(void *) &opt, sizeof(int));
		if (flg == -1) {
			printf("setsockopt error ( SO_SNDBUF )\n");
			exit(1);
		}
	}
	{
		// bind error を出させない．
		int opt = 1;
		int flg = setsockopt(sock0, SOL_SOCKET, SO_REUSEADDR,
				(char *) &opt, sizeof(opt));
		if (flg == -1) {
			printf("setsockopt error ( SO_REUSEADDR )\n");
			exit(1);
		}
	}

	if (bind(sock0, (struct sockaddr *) &addr, sizeof(addr)) != 0) {
		perror("bind");
		std::cout << errno << std::endl;
		exit(0);
	}

	/* TCPクライアントからの接続要求を待てる状態にする */
	std::cout << "listen.\n" << std::endl;
	listen(sock0, 5);

	/* TCPクライアントからの接続要求を受け付ける */
	len = sizeof(client);
	sock = accept(sock0, (struct sockaddr *) &client, &len);
	if (sock < 0) {
		perror("accept");
		std::cout << errno << std::endl;
		exit(0);
	}
	ConnectOrBreak = Connect;
}

void SocketSrv::close_c() {
	/* TCPセッションの終了 */
	close(sock);
	/* listen するsocketの終了 */
	close(sock0);
	ConnectOrBreak = Break;
}



