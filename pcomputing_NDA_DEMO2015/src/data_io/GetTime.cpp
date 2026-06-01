/*
 * GetTime.cpp
 *
 *  Created on: Jan 16, 2014
 *      Author: tsujita
 */

#include "GetTime.h"

namespace std {

GetTime::GetTime(int num) {
	// TODO Auto-generated constructor stub
	time.resize(num);
	time.Zero(num);
	loop=0;
	col=0;
}

GetTime::~GetTime() {
	// TODO Auto-generated destructor stub
}

void GetTime::get(int loop_num){

	if(loop_num>loop) {col=0;loop=loop_num;}
	time(col)=GetTimeofDay_sec();
	++col;


}double GetTime::StartToNow(){
	return (time(col-1)-time(0));
}

} /* namespace std */
