"""A re-delivered manual ABORT (same original stamp) is acknowledged only.

Production thread state owner and Abort receiver. A copy whose stamp equals
the one that latched the current Abort epoch, with no recovery pending,
re-asserts the stop and changes nothing else: no epoch bump, no safety report
reset, no ticket invalidated. A new press acts fully, an ABORT still beats a
pending recovery, and an untimed ABORT (no "...:K" marker) is keyed on its
frame header stamp so a late copy after a completed Reset is retired.
"""
from pathlib import Path
import ast,os,subprocess,tempfile,unittest
from test_launch_abort_policy import function
ROOT=Path(os.environ.get('BOARD_A20_SOURCE',Path(__file__).resolve().parents[1]))
BASE=Path(__file__).resolve().parents[1]

MAIN=r'''
#include <string.h>
typedef int SedsResult;
#define SEDS_OK 0
#define SEDS_DT_ABORT 135612662U
typedef struct {const uint8_t*payload;size_t payload_len;uint64_t timestamp;const char*sender;size_t sender_len;uint32_t ty;uint16_t time_epoch;} SedsPacketView;
#include "network_stamp.h"
static uint8_t board_recovery_automatic_is_stale(const SedsPacketView*p){(void)p;return 0;}
static struct{void*r;}g_router;
static bool board_recovery_manual_stop_source_allowed(void*r,const SedsPacketView*p){(void)r;(void)p;return true;}
ACTUAL_RECEIVER
static unsigned stops;
static void stop_apply(void){assert(g_thread_comm_state_mutex.locked);stops++;}
static const char MARKED[]="SEDS_MANUAL_ABORT_V1:K",TEXT[]="Manual Abort Command Issued",BARE[]="SEDS_MANUAL_ABORT_V1:";
static void deliver(const char*body,uint64_t ms){
 SedsPacketView p={.ty=SEDS_DT_ABORT,.payload=(const uint8_t*)body,.payload_len=strlen(body),.timestamp=ms,.sender="GS",.sender_len=2};
 assert(Abort_handler(&p,0)==SEDS_OK);
}
static uint32_t epoch(void){BoardRecoverySnapshot s;assert(board_recovery_snapshot(&s)==0);return s.abort_epoch;}
static void reset_all(uint64_t at){
 uint32_t e=epoch();BoardRecoverySnapshot s;
 assert(board_recovery_begin_prepare(0,e)==0);assert(board_recovery_apply_safe(0,e,&s)==-14);
 board_recovery_execute_owned();assert(!thread_comm_get_abort()&&epoch()==e+1);floor_ms=at;
}
static unsigned completions;static bool complete_fails;
static bool owner_complete(uint64_t g,uint32_t o,uint32_t n,uint8_t d,uint64_t i,uint64_t src){(void)g;(void)o;(void)n;(void)d;(void)i;(void)src;completions++;return !complete_fails;}
static uint8_t owner_stop(void){return 1;}
#define T(n) (UINT64_C(1767225600000)+(n)*1000U) /* network UTC ms */
int main(int argc,char**argv){
 assert(argc==2);TX_BYTE_POOL pool={0};assert(thread_comm_init(&pool)==0);
 board_recovery_bind_owner(read_outputs,prepare,finish);assert(thread_comm_bind_manual_stop_apply(stop_apply)==0);
 const char*c=argv[1];uint32_t e0=epoch();
 /* New press latches, re-applies the stop and starts a new epoch, as before. */
 deliver(MARKED,T(1));assert(thread_comm_get_abort()&&stops==1&&epoch()==e0+1);
 if(!strcmp(c,"same-stamp")){
  g_safety_report.reason=7U;g_safety_report_closing=1U;
  deliver(MARKED,T(1));
  assert(thread_comm_get_abort()&&abort_latch);
  assert(epoch()==e0+1);                       /* no epoch bump */
  assert(g_safety_report.reason==7U&&g_safety_report_closing==1U); /* report kept */
  assert(stops==2);                            /* stop re-asserted */
  assert(thread_comm_request_manual_abort_original_utc(network_stamp_key(0,T(1)))==TX_SUCCESS&&epoch()==e0+1);
  /* The query/ticket of this epoch is still valid. */
  BoardRecoverySnapshot s;assert(board_recovery_begin_prepare(0,e0+1)==0);assert(board_recovery_apply_safe(0,e0+1,&s)==-14);
  return 0;
 }
 if(!strcmp(c,"new-press")){
  g_safety_report.reason=7U;
  deliver(MARKED,T(2));assert(epoch()==e0+2&&g_safety_report.reason==0U&&stops==2);
  deliver(TEXT,T(3));assert(epoch()==e0+3&&stops==3);
  /* A source-less local Stop keeps acting in full every time. */
  assert(thread_comm_request_manual_abort()==TX_SUCCESS&&epoch()==e0+4&&stops==4);
  assert(thread_comm_request_manual_abort()==TX_SUCCESS&&epoch()==e0+5&&stops==5);
  return 0;
 }
 if(!strcmp(c,"beats-recovery")){
  BoardRecoverySnapshot s;
  assert(board_recovery_begin_prepare(0,e0+1)==0);
  deliver(MARKED,T(1));                         /* same stamp, recovery pending */
  assert(epoch()==e0+2&&stops==2&&thread_comm_get_abort());
  assert(board_recovery_apply_safe(0,e0+1,&s)==-10);
  board_recovery_execute_owned();assert(thread_comm_get_abort()&&abort_latch);
  /* Also once the recovery is granted and waiting for its owner. */
  assert(board_recovery_begin_prepare(0,e0+2)==0);assert(board_recovery_apply_safe(0,e0+2,&s)==-14);
  deliver(MARKED,T(1));assert(epoch()==e0+3&&stops==3);
  board_recovery_execute_owned();assert(thread_comm_get_abort()&&abort_latch&&finished==0);
  return 0;
 }
 if(!strcmp(c,"untimed-same-stamp")){
  /* Same-stamp untimed copy: matched on its header stamp. */
  deliver(TEXT,T(3));assert(epoch()==e0+2&&stops==2);
  g_safety_report.reason=7U;deliver(TEXT,T(3));assert(epoch()==e0+2&&stops==3&&g_safety_report.reason==7U);
  deliver(BARE,T(3));assert(epoch()==e0+2&&stops==4);
  return 0;
 }
 if(!strcmp(c,"untimed-late-after-reset")){
  deliver(TEXT,T(3));assert(epoch()==e0+2&&stops==2);
  /* A late untimed copy after a completed Reset must not re-abort. */
  reset_all(T(10));unsigned before=stops;uint32_t e=epoch();
  deliver(TEXT,T(3));assert(!thread_comm_get_abort()&&!abort_latch&&stops==before&&epoch()==e);
  deliver(BARE,T(9));assert(!thread_comm_get_abort()&&stops==before&&epoch()==e);
  deliver(MARKED,T(1));assert(!thread_comm_get_abort()&&stops==before&&epoch()==e);
  /* A new untimed press after the Reset acts in full. */
  deliver(TEXT,T(11));assert(thread_comm_get_abort()&&stops==before+1&&epoch()==e+1);
  /* An uptime stamp (no network UTC) keys nothing: it acts as before. */
  reset_all(T(20));e=epoch();before=stops;
  deliver(TEXT,100U);assert(thread_comm_get_abort()&&stops==before+1&&epoch()==e+1);
  deliver(TEXT,100U);assert(stops==before+2&&epoch()==e+2);
  /* Neither does a missing stamp. */
  deliver(BARE,0U);assert(stops==before+3&&epoch()==e+3);
  return 0;
 }
 if(!strcmp(c,"storage-barrier")){
  /* A reset's storage barrier is taken before begin_prepare sets pending:
   * a same-stamp copy from there on still beats the reset. */
  stopped=1;assert(board_recovery_bind_bootstrap_owner(owner_complete,owner_stop));
  assert(board_recovery_prepare_storage_only(e0+1)==0);
  deliver(MARKED,T(1));assert(epoch()==e0+2&&stops==2);
  assert(board_recovery_begin_prepare(0,e0+1)==-10);
  /* A held (unverified) store alone also lets every copy act in full. */
  deliver(MARKED,T(1));assert(epoch()==e0+2&&stops==3); /* matched again */
  bootstrap_hold=true;deliver(MARKED,T(1));assert(epoch()==e0+3&&stops==4);
  return 0;
 }
 if(!strcmp(c,"routine-query")){
  /* The GS polls QUERY every 2 s (250 ms after an Abort): routine reads do
   * not end the latch, a same-stamp copy after several stays ack-only. */
  for(int i=0;i<8;i++){ROUTINE_QUERY(e0+1);BoardRecoverySnapshot s;assert(board_recovery_snapshot(&s)==0&&s.abort_epoch==e0+1);}
  g_safety_report.reason=7U;
  deliver(MARKED,T(1));assert(epoch()==e0+1&&stops==2&&g_safety_report.reason==7U);
  ROUTINE_QUERY(e0+1);deliver(TEXT,T(1));assert(epoch()==e0+1&&stops==3);
  return 0;
 }
 if(!strcmp(c,"staged-reset")){
  /* Between a QUERY and the reset command a copy only re-asserts the stop;
   * once the reset command is staged a copy acts in full and the reset goes
   * stale. (The harness store hold is a no-op, so this checks the latch.) */
  stopped=1;assert(board_recovery_bind_bootstrap_owner(owner_complete,owner_stop));
  ROUTINE_QUERY(e0+1);deliver(MARKED,T(1));assert(epoch()==e0+1&&stops==2);
  assert(board_recovery_stage_storage_hold(e0+1)==0);
  deliver(MARKED,T(1));assert(thread_comm_get_abort()&&epoch()==e0+2&&stops==3);
  assert(board_recovery_prepare_storage_only(e0+1)==-10);
  assert(board_recovery_begin_prepare(0,e0+1)==-10);
  deliver(MARKED,T(1));assert(epoch()==e0+2&&stops==4); /* re-recorded */
  return 0;
 }
 if(!strcmp(c,"failed-finish")){
  /* The owner completes but its finalization fails: the board keeps its stop
   * and the pending cutoff must not retire a manual Stop. */
  stopped=1;complete_fails=true;assert(board_recovery_bind_bootstrap_owner(owner_complete,owner_stop));
  BoardRecoverySnapshot s;
  assert(board_recovery_prepare_storage_only(e0+1)==0);bootstrap_hold=true;
  assert(board_recovery_begin_prepare(0,e0+1)==0);
  assert(board_recovery_bind_bootstrap_request(1U,e0+1,0,7U,network_stamp_key(0,T(5))));
  assert(board_recovery_apply_safe(0,e0+1,&s)==-14);
  board_recovery_execute_owned();assert(completions==1&&thread_comm_get_abort());
  uint32_t e=epoch();unsigned before=stops;
  assert(thread_comm_request_manual_abort_original_utc(network_stamp_key(0,T(1)))==TX_SUCCESS);
  assert(thread_comm_get_abort()&&epoch()==e+1&&stops==before+1);
  return 0;
 }
 if(!strcmp(c,"completed-before-boundary")){
  /* Owner completed, storage boundary not yet published: a late copy of the
   * press is retired, a newer press still acts. */
  stopped=1;assert(board_recovery_bind_bootstrap_owner(owner_complete,owner_stop));
  BoardRecoverySnapshot s;
  assert(board_recovery_prepare_storage_only(e0+1)==0);bootstrap_hold=true;
  assert(board_recovery_begin_prepare(0,e0+1)==0);
  assert(board_recovery_bind_bootstrap_request(1U,e0+1,0,7U,network_stamp_key(0,T(5))));
  assert(board_recovery_apply_safe(0,e0+1,&s)==-14);
  board_recovery_execute_owned();assert(!thread_comm_get_abort()&&epoch()==e0+2&&completions==1);
  unsigned before=stops;
  deliver(MARKED,T(1));deliver(TEXT,T(4));
  assert(!thread_comm_get_abort()&&epoch()==e0+2&&stops==before);
  deliver(TEXT,T(6));assert(thread_comm_get_abort()&&epoch()==e0+3&&stops==before+1);
  return 0;
 }
 if(!strcmp(c,"automatic")){
  assert(AUTOMATIC_ABORT==0&&epoch()==e0+1&&stops==1);
  reset_all(T(10));uint32_t e=epoch();
  assert(thread_comm_set_flight_state(FLIGHT_STATE_FILL)==TX_SUCCESS);
  assert(AUTOMATIC_ABORT==1&&thread_comm_get_abort()&&epoch()==e+1&&stops==1);
  assert(AUTOMATIC_ABORT==0&&epoch()==e+1);
  /* A manual press after an automatic latch still starts a new epoch. */
  deliver(MARKED,T(11));assert(epoch()==e+2&&stops==2);
  return 0;
 }
 assert(0);
}
'''

def board_text():
 return {'AUTOMATIC_ABORT':'thread_comm_request_automatic_abort()','FLIGHT_STATE_FILL':'VALVE_FLIGHT_STATE_FILL'}

class RedeliveredManualAbortTests(unittest.TestCase):
 def test_same_stamp_untimed_new_press_recovery_and_automatic(self):
  strings=[n.value for n in ast.walk(ast.parse((BASE/'tests/test_board_recovery_owner.py').read_text())) if isinstance(n,ast.Constant)and isinstance(n.value,str)]
  tx=next(s for s in strings if 'typedef unsigned UINT;'in s)
  code=next(s for s in strings if 'PRODUCTION'in s and 'int main(void)'in s)
  code=code[:code.index('int main(void)')]
  stub='uint8_t board_recovery_manual_time_retired(uint64_t source){(void)source;return 0;}'
  assert stub in code
  # Completed-floor model of board_recovery_floor.c: pending never retires.
  code=code.replace(stub,'static uint64_t floor_ms;\nuint8_t board_recovery_manual_time_retired(uint64_t source){return source&&source!=UINT64_MAX&&floor_ms&&source<network_stamp_key(0,floor_ms);}')
  hold='bool persistent_store_bootstrap_pending(void){return false;}'
  assert hold in code
  code=code.replace(hold,'static bool bootstrap_hold;\nbool persistent_store_bootstrap_pending(void){return bootstrap_hold;}')
  code='#include "network_stamp.h"\n'+code.replace('PRODUCTION',(ROOT/'Core/Src/thread_comm.c').read_text())
  # A routine QUERY reaches thread_comm only through the hook older sources had.
  hook='void board_recovery_note_query(' in code
  code+='\n#define ROUTINE_QUERY(e) '+('board_recovery_note_query(e)' if hook else '((void)(e))')+'\n'
  main=MAIN.replace('ACTUAL_RECEIVER',function((ROOT/'Core/Src/telemetry.c').read_text(),'Abort_handler'))
  for k,v in board_text().items():main=main.replace(k,v)
  code+='unsigned long tx_time_get(void){return 100;}\n'+main
  with tempfile.TemporaryDirectory(prefix='redelivered-abort-')as tmp:
   p=Path(tmp);(p/'tx_api.h').write_text(tx);(p/'test.c').write_text(code);binary=p/'test'
   subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-I'+str(p),'-I'+str(ROOT/'Core/Inc'),str(p/'test.c'),'-o',str(binary)],check=True)
   for case in ['same-stamp','new-press','beats-recovery','untimed-same-stamp','untimed-late-after-reset','storage-barrier','routine-query','staged-reset','failed-finish','completed-before-boundary','automatic']:
    with self.subTest(case=case):
     r=subprocess.run([str(binary),case],capture_output=True,text=True)
     self.assertEqual(r.returncode,0,r.stderr[-2000:])
  with self.subTest(case='query-no-hook'):
   # The transport's QUERY branch does not touch the manual latch.
   transport=(ROOT/'Core/Src/board_recovery_transport.c').read_text()
   query=transport[transport.index('if(request.operation==BOARD_RECOVERY_QUERY)'):transport.index('board_bootstrap_storage_stage_first_leg(&request')]
   self.assertNotIn('board_recovery_note_query',query)
if __name__=='__main__':unittest.main()
