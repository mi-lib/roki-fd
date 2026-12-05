#include <roki_fd/roki_fd.h>

#define DT 0.001

#define BOX_HALF_HEIGHT       0.05
#define BOX_MASS              0.5
#define BOX_SMALL_HALF_HEIGHT 0.03
#define KF                    0.3   /* kinetic friction of ground-body contact in contactinfo.ztk */
#define ELASTICITY            100.0 /* elasticity of soft-body contact in contactinfo.ztk */

enum{ SOLVER_VOLUME, SOLVER_VERT };

static void set_dis_vel(rkFDCell *cell, double dis[], double vel[])
{
  zVec v;

  v = zVecAlloc( 6 );
  zVecCopyArray( dis, 6, v );
  rkFDChainSetDis( cell, v );
  zVecCopyArray( vel, 6, v );
  rkFDChainSetVel( cell, v );
  zVecFree( v );
}

/* create a simulation of a box on a floor with the initial displacement and velocity. */
static rkFDCell *create_box_on_floor(rkFD *fd, char floor[], double dis[], double vel[])
{
  rkFDCell *cell;

  rkFDCreate( fd );
  rkFDContactInfoScanFile( fd, "contactinfo.ztk" );
  cell = rkFDChainRegFile( fd, "box.ztk" );
  rkFDChainRegFile( fd, floor );
  set_dis_vel( cell, dis, vel );
  return cell;
}

static void start(rkFD *fd, int solver)
{
  rkFDODE2Assign( fd, Regular );
  rkFDODE2AssignRegular( fd, RKG );
  rkFDPrpSetDT( fd, DT );
  if( solver == SOLVER_VOLUME )
    rkFDSetSolver( fd, Volume );
  else
    rkFDSetSolver( fd, Vert );
  rkFDUpdateInit( fd );
}

static void finish(rkFD *fd)
{
  rkFDUpdateDestroy( fd );
  rkFDDestroy( fd );
}

static void simulate(rkFD *fd, rkFDCell *cell, double t, zVec dis)
{
  while( rkFDTime(fd) < t - zTOL ) rkFDUpdate( fd );
  rkChainGetJointDisAll( rkFDCellChain(cell), dis );
}

static double dist_xy(zVec dis1, zVec dis2)
{
  return sqrt( zSqr( zVecElemNC(dis2,0) - zVecElemNC(dis1,0) ) + zSqr( zVecElemNC(dis2,1) - zVecElemNC(dis1,1) ) );
}

/* a box dropped in a tilted posture comes to rest on the rigid floor and does not creep. */
static bool check_rest(int solver)
{
  rkFD fd;
  rkFDCell *cell;
  double dis0[] = { 0, 0, 0.1, zDeg2Rad(20), zDeg2Rad(10), zDeg2Rad(30) };
  double vel0[] = { 0, 0, 0, 0, 0, 0 };
  zVec dis1, dis2;
  bool result;

  dis1 = zVecAlloc( 6 );
  dis2 = zVecAlloc( 6 );
  cell = create_box_on_floor( &fd, "floor.ztk", dis0, vel0 );
  start( &fd, solver );
  simulate( &fd, cell, 1.0, dis1 );
  simulate( &fd, cell, 2.0, dis2 );
  result = fabs( zVecElemNC(dis2,2) - BOX_HALF_HEIGHT ) < 1.0e-3 && dist_xy( dis1, dis2 ) < 1.0e-3;
  finish( &fd );
  zVecFree( dis1 );
  zVecFree( dis2 );
  return result;
}

/* a box sliding on the rigid floor stops after travelling v^2/(2 mu g). */
static bool check_slide(int solver)
{
  rkFD fd;
  rkFDCell *cell;
  double dis0[] = { 0, 0, BOX_HALF_HEIGHT, 0, 0, 0 };
  double vel0[] = { 0.5, 0, 0, 0, 0, 0 };
  double d;
  zVec dis1, dis2;
  bool result;

  dis1 = zVecAlloc( 6 );
  dis2 = zVecAlloc( 6 );
  d = zSqr( vel0[0] ) / ( 2 * KF * RK_G );
  cell = create_box_on_floor( &fd, "floor.ztk", dis0, vel0 );
  start( &fd, solver );
  simulate( &fd, cell, 0.4, dis1 );
  simulate( &fd, cell, 0.5, dis2 );
  result = fabs( zVecElemNC(dis2,0) - d ) < 0.1 * d && dist_xy( dis1, dis2 ) < 1.0e-4;
  finish( &fd );
  zVecFree( dis1 );
  zVecFree( dis2 );
  return result;
}

/* a box on the elastic floor sinks by mg/(4k), supported by the four vertices of the bottom. */
static bool check_soft(void)
{
  rkFD fd;
  rkFDCell *cell;
  double dis0[] = { 0, 0, BOX_HALF_HEIGHT, 0, 0, 0 };
  double vel0[] = { 0, 0, 0, 0, 0, 0 };
  double d;
  zVec dis;
  bool result;

  dis = zVecAlloc( 6 );
  d = BOX_MASS * RK_G / ( 4 * ELASTICITY );
  cell = create_box_on_floor( &fd, "floor_soft.ztk", dis0, vel0 );
  start( &fd, SOLVER_VOLUME );
  simulate( &fd, cell, 2.0, dis );
  result = fabs( BOX_HALF_HEIGHT - zVecElemNC(dis,2) - d ) < 0.1 * d &&
           sqrt( zSqr( zVecElemNC(dis,0) ) + zSqr( zVecElemNC(dis,1) ) ) < 1.0e-3;
  finish( &fd );
  zVecFree( dis );
  return result;
}

/* a small box stacked on a box rests on it. */
static bool check_stack(void)
{
  rkFD fd;
  rkFDCell *cell[2];
  double dis0[2][6] = {
    { 0, 0, BOX_HALF_HEIGHT, 0, 0, 0 },
    { 0.01, 0, 2*BOX_HALF_HEIGHT+BOX_SMALL_HALF_HEIGHT, 0, 0, zDeg2Rad(20) } };
  double vel0[] = { 0, 0, 0, 0, 0, 0 };
  zVec dis[2];
  bool result;

  dis[0] = zVecAlloc( 6 );
  dis[1] = zVecAlloc( 6 );
  cell[0] = create_box_on_floor( &fd, "floor.ztk", dis0[0], vel0 );
  cell[1] = rkFDChainRegFile( &fd, "box_small.ztk" );
  set_dis_vel( cell[1], dis0[1], vel0 );
  start( &fd, SOLVER_VOLUME );
  simulate( &fd, cell[0], 1.0, dis[0] );
  rkChainGetJointDisAll( rkFDCellChain(cell[1]), dis[1] );
  result = fabs( zVecElemNC(dis[0],2) - dis0[0][2] ) < 1.0e-3 &&
           fabs( zVecElemNC(dis[1],2) - dis0[1][2] ) < 1.0e-3 &&
           fabs( zVecElemNC(dis[1],0) - zVecElemNC(dis[0],0) - dis0[1][0] ) < 1.0e-3 &&
           fabs( zVecElemNC(dis[1],1) - zVecElemNC(dis[0],1) - dis0[1][1] ) < 1.0e-3;
  finish( &fd );
  zVecFree( dis[0] );
  zVecFree( dis[1] );
  return result;
}

int main(void)
{
  zAssert( rkFDSolverUpdate_Volume (box at rest on rigid floor), check_rest( SOLVER_VOLUME ) );
  zAssert( rkFDSolverUpdate_Volume (box sliding on rigid floor), check_slide( SOLVER_VOLUME ) );
  zAssert( rkFDSolverUpdate_Volume (box on elastic floor), check_soft() );
  zAssert( rkFDSolverUpdate_Volume (stacked boxes), check_stack() );
  zAssert( rkFDSolverUpdate_Vert (box at rest on rigid floor), check_rest( SOLVER_VERT ) );
  zAssert( rkFDSolverUpdate_Vert (box sliding on rigid floor), check_slide( SOLVER_VERT ) );
  return 0;
}
