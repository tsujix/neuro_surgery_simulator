/*
 * dirope.h
 *
 *  Created on: 2012/09/27
 *      Author: sase
 */

#ifndef DIROPE_H_
#define DIROPE_H_

#include <iostream>
#include <sstream>
#include <list>
#include <sys/types.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <dirent.h>
#include <sys/types.h>
#include <sys/stat.h>

class DirOpe{
private:
	std::string dir;
	std::list<std::string> files;
	int filenum;

public:
	DirOpe(const char* dirpath);
	~DirOpe();
	void name(void)const;
	bool search(std::string filename);
	int num(void) const{
		return filenum;
	}
	std::string to_string();
};

std::ostream& operator << (std::ostream& s,  DirOpe& x);

#endif /* DIROPE_H_ */
