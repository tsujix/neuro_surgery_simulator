/*
 * CollisionManager.h
 *
 *  Created on: Jan 13, 2014
 *      Author: tsujita
 */

#ifndef COLLISIONMANAGER_H_
#define COLLISIONMANAGER_H_
#include "define.h"
#include "Aspirator.h"
#include "Skull.h"
#include "Spatula.h"
#include "CollisionVoxel.h"
#include "StiffnessWarpingFEM.h"
#include "FEM.h"


namespace std {

class CollisionManager {
public:
	CollisionManager();
	virtual ~CollisionManager();
	void add(Skull*,Spatula*);
	void add(StiffnessWarpingFEM*,Spatula*);
	void add(FEM*,Spatula*);
	void detect();
protected:
	CollisionVoxel* CV[MaxCollisionPairs];
	int num_cv; //<CollisionVolxelのインスタンスの数
	void (CollisionVoxel::*detect_cv[MaxCollisionPairs])(); ///<接触判定コールバック関数(CollisionVoxel)
};



} /* namespace std */

#endif /* COLLISIONMANAGER_H_ */
