/*
 * RTGraph.cpp
 *
 *  Created on: 2012/10/23
 *      Author: sase
 */

#include "RTGraph.h"


using namespace std;

RTGraph::RTGraph(const char* title):ymax(0.0001),ymin(0){
	gp = popen("gnuplot -persist", "w");
	fprintf(gp, "set title '%s'\n",title);
	fprintf(gp, "set xlabel 'step'\n");
	fprintf(gp, "set ylabel 'value'\n");
	fprintf(gp, "set xrange [*:*]\n");
	fprintf(gp, "set yrange [*:*]\n");
}

RTGraph::~RTGraph(){
	pclose(gp);
}

void RTGraph::push_back(double x){
	data.push_back(x);
	int step = (int)data.size();
	int start,end;
	int width = 500;
	if(step > width){
		start = step-width;
		end = step;
	}
	else{
		start = 0;
		end = width;
	}
	fprintf(gp, "set xrange [%d:%d]\n",start, end);
	fprintf(gp, "set yrange [%f:%f]\n",ymin, ymax);
	fprintf(gp,"set label 1 'step: %d' at graph 0.85, graph 0.05, graph 0.9\n",end);
	string datastr("plot '-' w lp notitle\n");
	stringstream ss;
	for(int i=start;i<step;i++){
		ss.clear();
		ss.str("");
		ss << i << " " << data[i]<< "\n";
		datastr += ss.str();
		if(data[i]>ymax)ymax=data[i];
		if(data[i]<ymin)ymin=data[i];
	}
	datastr += "e\n";
	fprintf(gp,datastr.c_str());
}
