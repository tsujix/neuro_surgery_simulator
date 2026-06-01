/*
 * dirope.cpp
 *
 *  Created on: 2012/09/27
 *      Author: sase
 */

#include "dirope.h"


DirOpe::DirOpe(const char* dirpath):filenum(0){
	dir = dirpath;

	DIR *dp;
	if(( dp = opendir(dir.c_str()) ) == NULL ){
		perror("opendir");
		std::cout << "the file name is "<< dir.c_str() << std::endl;
		exit( EXIT_FAILURE );
	}

	struct dirent *entry;
	struct stat statbuf;
	while((entry = readdir(dp)) != NULL){
		stat(entry->d_name, &statbuf);
//		if(!S_ISDIR(statbuf.st_mode)){
			files.push_back(entry->d_name);
//		}
			filenum++;
	}
	closedir(dp);
}

DirOpe::~DirOpe(){

}


void DirOpe::name(void)const{
	std::cout << "here1" << std::endl;
}


bool DirOpe::search(std::string filename){
	std::list<std::string>::iterator it=files.begin();
	while( it != files.end()){
		std::string str;
		str = *it;
		if(str == filename)
			return true;
		++ it;
	}
	return false;
}


std::string DirOpe::to_string(){
	std::string str;
	std::stringstream ss;
	std::list<std::string>::iterator it=files.begin();
	while( it != files.end()){
		ss << *it;
		ss << "\n";
		++ it;
	}
	str = ss.str();
	return str;
}


std::ostream& operator << (std::ostream& s, DirOpe& x){
	return s << x.to_string();
}
