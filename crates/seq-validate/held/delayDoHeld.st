/* delayDo.st, which waits at the look the test names until told is set */
#define is_told		1
#define is_active_mon	0
#define is_allTold	0
#define is_enable_mon	0
#define is_standby_mon	0
#define is_stateAt_mon	0
#define efTest(ef)	(look(__LINE__) && efTest(ef))
#define efTestAndClear(ef)	(efTestAndClear(ef) && cleared(is_##ef))
#define efClear(ef)	(efClear(ef), clears(is_##ef))
#define efSet(ef)	(waits(is_##ef), efSet(ef), sets(is_##ef))
#include "../../std-rs/src/snl/delayDo.st"

ss activeHeard
{
  state hears { when ( hears(active) ) {} state hears }
}
