#include <roki_fd/roki_fd.h>

#define DT 0.001

#define BOX_HALF_HEIGHT 0.05
#define KF              0.3 /* kinetic friction of ground-body contact in contactinfo_mlcp.ztk */

/* The MLCP solver imposes v + K d + L p = 0 on a contact in collision, where v is the relative
 * velocity at the next step, d is the depth, p = f dt is the impulse, K is the compensation and L
 * is the relaxation. It is equivalent to a spring-damper f = -( k d + c v ) with c = 1/(L dt) and
 * k = K c. The contact info in contactinfo_mlcp.ztk is critically damped (c^2 = 4 m k), namely
 * L = 1/(4 m K dt), for K = 300 and the mass m = 0.5/4 per vertex of the bottom of the box. */

/* create a simulation of a box on the floor with the initial displacement and velocity. */
static rkFDCell *create_box_on_floor(rkFD *fd, double dis[], double vel[])
{
  rkFDCell *cell;
  zVec v;

  rkFDCreate( fd );
  rkFDContactInfoScanFile( fd, "contactinfo_mlcp.ztk" );
  cell = rkFDChainRegFile( fd, "box.ztk" );
  rkFDChainRegFile( fd, "floor.ztk" );
  v = zVecAlloc( 6 );
  zVecCopyArray( dis, 6, v );
  rkFDChainSetDis( cell, v );
  zVecCopyArray( vel, 6, v );
  rkFDChainSetVel( cell, v );
  zVecFree( v );
  rkFDODE2Assign( fd, Regular );
  rkFDODE2AssignRegular( fd, RKG );
  rkFDPrpSetDT( fd, DT );
  rkFDSetSolver( fd, MLCP );
  rkFDUpdateInit( fd );
  return cell;
}

static void simulate(rkFD *fd, rkFDCell *cell, double t, zVec dis)
{
  while( rkFDTime(fd) < t - zTOL ) rkFDUpdate( fd );
  rkChainGetJointDisAll( rkFDCellChain(cell), dis );
}

/* a box dropped in a tilted posture comes to rest on the floor and does not creep. */
static void assert_rest(void)
{
  rkFD fd;
  rkFDCell *cell;
  double dis0[] = { 0, 0, 0.1, zDeg2Rad(20), zDeg2Rad(10), zDeg2Rad(30) };
  double vel0[] = { 0, 0, 0, 0, 0, 0 };
  zVec dis1, dis2;

  dis1 = zVecAlloc( 6 );
  dis2 = zVecAlloc( 6 );
  cell = create_box_on_floor( &fd, dis0, vel0 );
  simulate( &fd, cell, 1.0, dis1 );
  simulate( &fd, cell, 2.0, dis2 );
  zAssert( rkFDSolverUpdate_MLCP (box at rest),
    fabs( zVecElemNC(dis2,2) - BOX_HALF_HEIGHT ) < 1.0e-3 &&
    sqrt( zSqr( zVecElemNC(dis2,0) - zVecElemNC(dis1,0) ) + zSqr( zVecElemNC(dis2,1) - zVecElemNC(dis1,1) ) ) < 1.0e-3 );
  rkFDUpdateDestroy( &fd );
  rkFDDestroy( &fd );
  zVecFree( dis1 );
  zVecFree( dis2 );
}

/* a box sliding on the floor stops after travelling v^2/(2 mu g). */
static void assert_slide(void)
{
  rkFD fd;
  rkFDCell *cell;
  double dis0[] = { 0, 0, BOX_HALF_HEIGHT, 0, 0, 0 };
  double vel0[] = { 0.5, 0, 0, 0, 0, 0 };
  double d;
  zVec dis1, dis2;

  dis1 = zVecAlloc( 6 );
  dis2 = zVecAlloc( 6 );
  d = zSqr( vel0[0] ) / ( 2 * KF * RK_G );
  cell = create_box_on_floor( &fd, dis0, vel0 );
  simulate( &fd, cell, 0.4, dis1 );
  simulate( &fd, cell, 0.5, dis2 );
  zAssert( rkFDSolverUpdate_MLCP (sliding box),
    fabs( zVecElemNC(dis2,0) - d ) < 0.1 * d &&
    fabs( zVecElemNC(dis2,0) - zVecElemNC(dis1,0) ) < 1.0e-4 );
  rkFDUpdateDestroy( &fd );
  rkFDDestroy( &fd );
  zVecFree( dis1 );
  zVecFree( dis2 );
}

int main(void)
{
  assert_rest();
  assert_slide();
  return 0;
}
