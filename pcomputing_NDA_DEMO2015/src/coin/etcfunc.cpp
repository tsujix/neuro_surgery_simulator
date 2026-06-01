/* ========================================================== */
/*
 etcfunc.cxx
 Time-stamp: <2008-04-21 15:58:32 masano>
 */
/* ========================================================== */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "CalcData.h"
#include "define.h"

/**************************************************************/
/*********** ベクトルの平方 ***********************************/
t_f Square(t_f a[3]) {

	t_f value = 0.0;

	value = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];

	//printf("square %10.9lf \n",value);
	//printf("%lf %lf %lf \n",a[0],a[1],a[2] );

	return (value);

}

/***********************************************************/
/************ ベクトル a の単位ベクトル b を得る************/
void Normalize(t_f a[], t_f b[]) {

	int i;
	t_f length = 0.0;

	length = sqrt(Square(a));

	for (i = 0; i < 3; i++) {
		b[i] = a[i] / length;
	}
}

/************************************************************/
/******* a ベクトルと b ベクトルの差 c ベクトルを得る *******/
void Vec3Sub(t_f a[3], t_f b[3], t_f c[3]) {

	int i;
	for (i = 0; i < 3; i++) {
		c[i] = a[i] - b[i];
	}
}

/************************************************************/
/************三角形 abc の重心 out を得る *******************/
void CalcuCenter(t_f a[3], t_f b[3], t_f c[3], t_f out[3]) {

	int i;
	for (i = 0; i < 3; i++) {
		out[i] = (a[i] + b[i] + c[i]) / 3;
	}
}
/*************************************************************/
/**** Vector の外積   vecC = vecA×vecB **********************/
void CrossVec(t_f a[3], t_f b[3], t_f c[3]) {
	c[0] = a[1] * b[2] - a[2] * b[1];
	c[1] = a[2] * b[0] - a[0] * b[2];
	c[2] = a[0] * b[1] - a[1] * b[0];
}

/***********************************************************/
/********** ベクトルの内積 a・b ****************************/
t_f ScalarProduct(t_f a[3], t_f b[3]) {

	t_f ab;

	ab = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

	//printf("ScalarProduct %lf \n",ab);

	return (ab);
}

/**********************************************************/
/***** quaternion の積   cq = pp×qq **********************/
void CrossQuat(t_f pp[4], t_f qq[4], t_f cq[4]) {
	cq[0] = pp[3] * qq[0] + qq[3] * pp[0] + pp[1] * qq[2] - pp[2] * qq[1];
	cq[1] = pp[3] * qq[1] + qq[3] * pp[1] + pp[2] * qq[0] - pp[0] * qq[2];
	cq[2] = pp[3] * qq[2] + qq[3] * pp[2] + pp[0] * qq[1] - pp[1] * qq[0];
	cq[3] = pp[3] * qq[3] - qq[0] * pp[0] - pp[1] * qq[1] - pp[2] * qq[2];
}

/*********************************************************/
/****** 行列の掛け算   C = A×B **************************/
void CrossMat(t_f a[3][3], t_f b[3][3], t_f c[3][3]) {
	int i, j;
	for (i = 0; i < 3; i++) {
		for (j = 0; j < 3; j++) {
			c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
		}
	}
}

/***********************************************************/
/******* 三角形要素の法線ベクトルの計算 ********************/
void CalcuTriangleMeshNormal(t_f a[3], t_f b[3], t_f c[3],
		t_f mesh_center[3], t_f mesh_normal[3]) {
	int i;
	t_f vec1[3], vec2[3];
	t_f len_mesh_normal;

	CalcuCenter(a, b, c, mesh_center);

	Vec3Sub(b, a, vec1);

	Vec3Sub(c, b, vec2);

	CrossVec(vec1, vec2, mesh_normal);

	len_mesh_normal = sqrt(Square(mesh_normal));

	for (i = 0; i < 3; ++i) {
		mesh_normal[i] = mesh_normal[i] / len_mesh_normal;
	}
}

/*************************************************/
/***** 16 進数の文字列 を 10 進数になおす ********/
int XToI(char tmp[3]) {
	int var[2];
	int volume;
	int i;
	char ttmp[2];
	for (i = 0; i < 2; i++) {
		ttmp[0] = tmp[i];
		/* atoi の結果が 0 になるときは，本当に 0 か，文字である */
		if (atoi(ttmp) == 0) {
			if (ttmp[0] == '0')
				var[i] = 0;
			else if (ttmp[0] == 'a' || ttmp[0] == 'A')
				var[i] = 10;
			else if (ttmp[0] == 'b' || ttmp[0] == 'B')
				var[i] = 11;
			else if (ttmp[0] == 'c' || ttmp[0] == 'C')
				var[i] = 12;
			else if (ttmp[0] == 'd' || ttmp[0] == 'D')
				var[i] = 13;
			else if (ttmp[0] == 'e' || ttmp[0] == 'E')
				var[i] = 14;
			else
				var[i] = 15;
		} else
			var[i] = atoi(ttmp);
	}
	/* 桁あわせ */
	volume = var[0] * 16 + var[1];
	return volume;
}

//// Kakezan
quaternion Kakezan(quaternion left, quaternion right) {
	quaternion ans;
	t_f d1, d2, d3, d4;

	d1 = left.t * right.t;
	d2 = -left.x * right.x;
	d3 = -left.y * right.y;
	d4 = -left.z * right.z;
	ans.t = d1 + d2 + d3 + d4;

	d1 = left.t * right.x;
	d2 = right.t * left.x;
	d3 = left.y * right.z;
	d4 = -left.z * right.y;
	ans.x = d1 + d2 + d3 + d4;

	d1 = left.t * right.y;
	d2 = right.t * left.y;
	d3 = left.z * right.x;
	d4 = -left.x * right.z;
	ans.y = d1 + d2 + d3 + d4;

	d1 = left.t * right.z;
	d2 = right.t * left.z;
	d3 = left.x * right.y;
	d4 = -left.y * right.x;
	ans.z = d1 + d2 + d3 + d4;

	return ans;
}

//// Make Rotational quaternion
quaternion MakeRotationalQuaternion(t_f radian, t_f AxisX, t_f AxisY,t_f AxisZ) {
	quaternion ans;
	t_f norm;
	t_f ccc, sss;

	ans.t = ans.x = ans.y = ans.z = 0.0;

	norm = AxisX * AxisX + AxisY * AxisY + AxisZ * AxisZ;
	if (norm <= 0.0)
		return ans;

	norm = 1.0 / sqrt(norm);
	AxisX *= norm;
	AxisY *= norm;
	AxisZ *= norm;

	ccc = cos(0.5 * radian);
	sss = sin(0.5 * radian);

	ans.t = ccc;
	ans.x = sss * AxisX;
	ans.y = sss * AxisY;
	ans.z = sss * AxisZ;

	return ans;
}

