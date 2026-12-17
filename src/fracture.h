#pragma once

struct b3World;

// Crushes voxels in the path of fast impactors during the step, after the narrow phase and before the solver.
void b3FractureWorld_PreSolve( struct b3World* world, float dt );

void b3FractureWorld_Step( struct b3World* world, float dt );

void b3FractureWorld_Destroy( struct b3World* world );
