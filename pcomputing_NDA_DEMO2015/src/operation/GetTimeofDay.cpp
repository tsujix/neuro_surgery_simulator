/**********************************************************************
 *                           時間測定関数                             *
 *                       wrriten by Kenta Yamada                      *
 *          Time-stamp: <2008-11-12 14:15:54 yamaken>                 *
 *********************************************************************/
#include <time.h>
#include <sys/time.h>
#include <stdio.h>
#include "GetTimeofDay.h"

double GetTimeofDay_sec()
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec + (double)tv.tv_usec*1e-6;
}
