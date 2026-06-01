/* ========================================================== */
/*
     CalcData.h
     Time-stamp: <2009-02-10 18:30:09 masano>
*/
/* ========================================================== */


#ifndef CALCDATA_H_
#define CALCDATA_H_

#include <stdio.h>
#include "define.h"



/* *** 対象物体に関するデータを格納する構造体 *** */
typedef struct {
  int nodeCount;                    //質点の数
  int drawCount;                    //描く面の数
  int objB_SurfaceCount;
  int skull_drawCount;

  double rungedt;                    //数値計算の時間刻み
  int rungeCount;                    //何ステップ単位で解析するか

} RhData;


/// Define Data type
typedef struct {
	t_f t; // real-component
	t_f x; // x-component
	t_f y; // y-component
	t_f z; // z-component
} quaternion;


extern RhData gdata;

//setting.cppの関数宣言
void InitData(RhData &gdata);
int LoadData(RhData &gdata, char *filename);
void CntTime( int ti );
int ModelPosDataLoad(RhData &gdata, char *filename);
int ObjBDataLoad(RhData &gdata, char *filename);
int ObjBSurfaceLoad(RhData &gdata, char *filename);
int SurfaceDataLoad(RhData &gdata, char *filename);

//g_etc.cxx
//色データ
void GlRed();
void GlGreen();
void GlBlue();
void GlOrange();
void GlYellow();
void GlBlack();
void GlGray();
void GlWhite();
void GlCyan();
void GlMagenta();

void GlPoint2( t_f a[3] );
void GlTriangles( t_f a[3], t_f b[3], t_f c[3] );
void GlLine( t_f a[3], t_f b[3] );
void GlMesh( t_f a[3], t_f b[3], t_f c[3] );
void GlSphere( t_f pos[], t_f r );
void DrawCylinder(int n);
void DISPLAY_TEXT(int x, int y, char *string);
void DRAW_STRING(int x, int y, char *string, void *font);
void DrawString(const char *str,void *font,float x,float y);
void DrawString(const char *str,void *font,float x,float y,float z);
void DrawString3D(const char *str,void *font,float Width);
void glDrawArrowd(t_f x0, t_f y0, t_f z0, t_f x1, t_f y1, t_f z1);


void CrossVec( t_f vecA[3], t_f vecB[3], t_f vecC[3] );
void CrossQuat( t_f *, t_f *, t_f *);     /* etcfunc.cpp */
void CrossVec( t_f *, t_f *, t_f * );
void CrossMat( t_f (*)[3], t_f (*)[3], t_f (*)[3] );
void CalcuCenter( t_f a[3], t_f b[3], t_f c[3], t_f out[3] );
t_f Square( t_f a[3] );
void Normalize( t_f a[], t_f b[] );
void Vec3Sub( t_f a[3], t_f b[3], t_f c[3] );
void CalcuTriangleMeshNormal(t_f a[3],t_f b[3],t_f c[3],
				t_f mesh_center[3],t_f mesh_normal[3]);
quaternion Kakezan(quaternion left, quaternion right) ;
quaternion MakeRotationalQuaternion(t_f radian, t_f AxisX, t_f AxisY,t_f AxisZ) ;

#endif
