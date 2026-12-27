#include <roki_fd/roki_fd.h>

/* register chains, one of which fails to be read, unregister one of them, and run a simulation
 * with the rest. Run it with a memory checker to see that the chains, including their ABIs, are
 * destroyed by rkFDChainUnreg and rkFDDestroy. The simulation leaves the external wrenches of the
 * contacts at the last step in the ABI of the links, which rkFDDestroy has to destroy. */
int main(void)
{
  rkFD fd;
  rkFDCell *box[2];
  zVec dis;
  bool result;

  rkFDCreate( &fd );
  zEchoOff();
  result = rkFDChainRegFile( &fd, "nonexistent.ztk" ) == NULL;
  zEchoOn();
  zAssert( rkFDChainRegFile (file not found), result && zListIsEmpty(&fd.list) );

  box[0] = rkFDChainRegFile( &fd, "box.ztk" );
  box[1] = rkFDChainRegFile( &fd, "box.ztk" );
  rkFDChainRegFile( &fd, "floor.ztk" );
  dis = zVecAlloc( 6 );
  zVecSetElem( dis, 2, 0.05 );
  rkFDChainSetDis( box[0], dis );
  zVecFree( dis );
  result = rkFDChainUnreg( &fd, box[1] );
  zAssert( rkFDChainUnreg, result && zListSize(&fd.list) == 2 );

  rkFDODE2Assign( &fd, Regular );
  rkFDODE2AssignRegular( &fd, RKG );
  rkFDPrpSetDT( &fd, 0.001 );
  rkFDSetSolver( &fd, Vert );
  rkFDUpdateInit( &fd );
  while( rkFDTime(&fd) < 0.1 ) rkFDUpdate( &fd );
  dis = zVecAlloc( 6 );
  rkChainGetJointDisAll( rkFDCellChain(box[0]), dis );
  zAssert( rkFDUpdate (box at rest on floor), fabs( zVecElemNC(dis,2) - 0.05 ) < 1.0e-3 );
  zVecFree( dis );
  zAssert( rkFDUpdate (external wrenches left in ABI),
    !zListIsEmpty( rkLinkExtWrenchBuf( rkChainRoot( rkFDCellChain(box[0]) ) ) ) );
  rkFDUpdateDestroy( &fd );
  rkFDDestroy( &fd );
  return 0;
}
