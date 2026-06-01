/*
 * RTGraph.h
 *
 *  Created on: 2012/10/23
 *      Author: sase
 */

#ifndef RTGRAPH_H_
#define RTGRAPH_H_

#include <iostream>
#include <sstream>
#include <vector>
#include <stdio.h>
#include <stdlib.h>

class RTGraph{
private:
	FILE *gp;
	std::vector<double> data;
	double ymax,ymin;
public:
	RTGraph(const char* title="");
	~RTGraph();
	void push_back(double);
};


#endif /* RTGRAPH_H_ */
