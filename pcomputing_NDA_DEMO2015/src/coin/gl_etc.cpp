/* ========================================================== */
/*
 etcfunc.cxx
 Time-stamp: <2008-04-21 16:12:10 masano>
 */
/* ========================================================== */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>
#include <math.h>
#include "VRData.h"
#include "CalcData.h"
#include "define.h"
#include <GL/glew.h>
#include <GL/gl.h>
#include <GL/glu.h>
#include <GL/glut.h>


//

int list; //void DISPLAY_TEXT(int x, int y, char *string)で使用

/*******************************/
/******* 色データ **************/
void GlRed() {
	glColor3f(1.0, 0.0, 0.0);
}

void GlGreen() {
	glColor3f(0.0, 1.0, 0.0);
}

void GlBlue() {
	glColor3f(0.0, 0.0, 1.0);
}

void GlOrange() {
	glColor3f(1.0, 0.5, 0.0);
}

void GlYellow() {
	glColor3f(1.0, 1.0, 0.0);
}

void GlBlack() {
	glColor3f(0.0, 0.0, 0.0);
}

void GlGray() {
	glColor3f(0.3, 0.3, 0.3);
}

void GlWhite() {
	glColor3f(1.0, 1.0, 1.0);
}

void GlCyan() {
	glColor3f(0.0, 1.0, 1.0);
	//	glColor3f(0, 255, 255);
}

void GlMagenta() {
	glColor3f(1.0, 0.0, 1.0);
}

/*********************************************/
/***** 点を描く ******************************/
void GlPoint(t_f a[6]) {
	glPointSize(10.0);
	glBegin(GL_POINTS);
	glVertex3_f(a[0], a[1], a[2]);
	glEnd();
}

/*********************************************/
/******** 点を描く ***************************/
void GlPoint2(t_f a[3]) {
	//glPointSize(15.0);
	glBegin(GL_POINTS);
	glVertex3_f(a[0], a[1], a[2]);
	glEnd();
}

/*********************************************/
/********** 線を引く *************************/
void GlLine(t_f a[3], t_f b[3]) {
	glBegin(GL_LINES);
	glVertex3_f(a[0], a[1], a[2]);
	glVertex3_f(b[0], b[1], b[2]);
	glEnd();
}

/**********************************************/
/********** 三角形を描く **********************/
void GlTriangles(t_f a[3], t_f b[3], t_f c[3]) {
	glBegin(GL_TRIANGLES);
	//glVertex3_f(a[0], a[1], a[2] - 0.00001);
	//glVertex3_f(b[0], b[1], b[2] - 0.00001);
	//glVertex3_f(c[0], c[1], c[2] - 0.00001);
	glVertex3_f(a[0],a[1],a[2]);
	glVertex3_f(b[0],b[1],b[2]);
	glVertex3_f(c[0],c[1],c[2]);
	glEnd();
}

/***************************************************/
/*********** メッシュを引く ************************/
void GlMesh(t_f a[3], t_f b[3], t_f c[3]) {
	glBegin(GL_LINES);
	glVertex3_f(a[0], a[1], a[2]);
	glVertex3_f(b[0], b[1], b[2]);
	glEnd();
	glBegin(GL_LINES);
	glVertex3_f(a[0], a[1], a[2]);
	glVertex3_f(c[0], c[1], c[2]);
	glEnd();
	glBegin(GL_LINES);
	glVertex3_f(c[0], c[1], c[2]);
	glVertex3_f(b[0], b[1], b[2]);
	glEnd();
}

/*******************************************************/
/************** 円を描く *******************************/
void GlCircle(t_f center[3], t_f point[3], t_f n[3]) {

	int i, j;
	t_f vec[3];
	t_f circle[20][3];
	t_f n1[3];
	t_f n2[3];
	t_f theta = 0.0;
	t_f length = 0.0;

	Vec3Sub(center, point, vec);

	Normalize(vec, n1);

	CrossVec(n, n1, n2);

	length = sqrt(Square(vec));

	for (i = 0; i < 20; ++i) {

		for (j = 0; j < 3; ++j)
			circle[i][j] = center[j] + length * n1[j] * cos(theta) + length
					* n2[j] * sin(theta);

		theta = theta + 2 * pi / 20.0;

	}

	/*
	 glBegin(GL_POLYGON);
	 for(i=0;i<20;++i)
	 glVertex3_f( circle[i][0],circle[i][1],circle[i][2] );
	 glEnd();
	 */
	glBegin(GL_LINES);
	for (i = 0; i < 20; ++i) {
		glVertex3_f(circle[i][0], circle[i][1], circle[i][2]);
	}
	glEnd();

}

/**************************************************/
/********** ポリゴンの表示 ************************/
void GlPolygon(int i, t_f pos[][3]) {

	int j;

	glBegin(GL_POLYGON);
	for (j = 0; j < i; ++j)
		glVertex3_f(pos[j][0], pos[j][1], pos[j][2]);
	glEnd();

}
/****************************************************/
/********** 球を描く ********************************/
void GlSphere(t_f pos[], t_f r) {

	glPushMatrix();
	glTranslatef(pos[0], pos[1], pos[2]);
	glutSolidSphere((double)r, 16, 16);
	glPopMatrix();

}

/***************************************************/
/************ 円筒を描く ***************************/
void DrawCylinder(int n) {
	int i;
	GLfloat a;
	t_f r = 0.01;
	a = 2.0 * M_PI / n;
	GlRed();
	glBegin(GL_POLYGON);
	for (i = 0; i < n; i++) {
		glVertex3f(r * cos(a * i), r * sin(a * i), -1.0);
	}
	glEnd();
	glBegin(GL_QUAD_STRIP);
	for (i = 0; i <= n; i++) {
		glVertex3f(r * cos(a * i), r * sin(a * i), -1.0);
		glVertex3f(r * cos(a * i), r * sin(a * i), 1.0);
	}
	glEnd();
	glBegin(GL_POLYGON);
	for (i = 0; i < n; i++) {
		glVertex3f(r * cos(a * i), r * sin(a * i), 1.0);
	}
	glEnd();
}

/* 文字を書く */
void DISPLAY_TEXT(int x, int y, char *string) {

	glDisable(GL_LIGHTING);
	glDisable(GL_LIGHT0);

	glPushAttrib(GL_ENABLE_BIT);
	glMatrixMode(GL_PROJECTION);
	glPushMatrix();
	glLoadIdentity();
	gluOrtho2D(0, 100, 0, 100);
	glMatrixMode(GL_MODELVIEW);
	glPushMatrix();
	glLoadIdentity();
	glColor3f(1.0, 1.0, 1.0);
	glCallList(list);
	glPopMatrix();
	glMatrixMode(GL_PROJECTION);
	glPopMatrix();
	glPopAttrib();
	glMatrixMode(GL_MODELVIEW);
	list = glGenLists(1);
	glNewList(list, GL_COMPILE);

	DRAW_STRING(x, y, string, GLUT_BITMAP_HELVETICA_18);
	glEndList();

	glEnable(GL_LIGHTING);
	glEnable(GL_LIGHT0);
}
void DRAW_STRING(int x, int y, char *string, void *font) {
	int len, i;
	glRasterPos2f(x, y);
	len = (int) strlen(string);
	for (i = 0; i < len; i++) {
		glutBitmapCharacter(font, string[i]);
	}
}

#ifdef Shader
void DrawString(const char *str,void *font,float x,float y)
{
	glWindowPos2f(x,y);
	while(*str){
		glutBitmapCharacter(font, *str);
		++str;
	}
}
#endif




void DrawString(const char *str,void *font,float x,float y,float z)
{
	glRasterPos3f(x,y,z);
	while(*str){
		glutBitmapCharacter(font, *str);
		++str;
	}
}

void DrawString3D(const char *str,void *font,float Width)
{
	glPushAttrib(GL_LINE_BIT);
	glLineWidth(Width);
	while(*str){
		glutStrokeCharacter(font, *str);
		++str;
	}
	glPopAttrib();
}



/* 矢印を描く http://blog.livedoor.jp/k_yon/archives/52085019.html */
void glDrawArrowd(t_f x0, t_f y0, t_f z0,
 t_f x1, t_f y1, t_f z1)
{
	GLUquadricObj *arrows[2];
	t_f x2, y2, z2, len, ang;

	x2 = x1-x0; y2 = y1-y0; z2 = z1-z0;
	len = sqrt(x2*x2 + y2*y2 + z2*z2);
	if(len != 0.0){
		ang = acos(z2*len/(sqrt(x2*x2+y2*y2+z2*z2)*len))/M_PI*180.0;

		glPushMatrix();
			glTranslate_f( x0, y0, z0);
			glRotate_f( ang, -y2*len, x2*len, 0.0);
			arrows[0] = gluNewQuadric();
			gluQuadricDrawStyle(arrows[0], GLU_FILL);
			gluCylinder(arrows[0], (double)len/80, (double)len/80, (double)len*0.9, 8, 8);
			glPushMatrix();
				glTranslate_f( 0.0, 0.0, len*0.9);
				arrows[1] = gluNewQuadric();
				gluQuadricDrawStyle(arrows[1], GLU_FILL);
				gluCylinder(arrows[1], len/30, 0.0f, len/10, 8, 8);
			glPopMatrix();
		glPopMatrix();
	}
}

