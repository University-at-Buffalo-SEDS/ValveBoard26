"""Portable post-Launch vent rule (post_launch_vent_rule.c) on its own.

The vent is due 4 minutes after Launch (and at least 150 s after the countdown
start), or 5 s after the board was told Landed, whichever comes first, and
never within 60 s of Launch. The module has plain inputs only, so the same
cases hold for any board that takes it (e.g. the planned CAN valve board).
"""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "post_launch_vent_rule.h"
#define S 1000ULL
/* In flight: the countdown starts at liftoff (continuity breaks), so the
 * launch and start clocks run together. */
static uint8_t flight(uint64_t t){return post_launch_vent_due(t,t,0,0);}

static void four_minutes(void){
 assert(!flight(0));assert(!flight(60*S));assert(!flight(150*S));
 assert(!flight(VENT_AFTER_LAUNCH_MS-1U));assert(flight(VENT_AFTER_LAUNCH_MS));
 assert(flight(VENT_AFTER_LAUNCH_MS+3600*S));
 assert(post_launch_vent_remaining_ms(60*S,60*S,0,0)==180*S);
 assert(post_launch_vent_remaining_ms(VENT_AFTER_LAUNCH_MS,VENT_AFTER_LAUNCH_MS,0,0)==0);
}

static void landed_five_seconds(void){
 /* Told Landed at T+100 s. */
 for(uint64_t d=0;d<VENT_AFTER_LANDED_MS;d+=100)assert(!post_launch_vent_due(100*S+d,100*S+d,1,d));
 assert(post_launch_vent_due(100*S+VENT_AFTER_LANDED_MS,100*S+VENT_AFTER_LANDED_MS,1,VENT_AFTER_LANDED_MS));
 assert(post_launch_vent_remaining_ms(101*S,101*S,1,1*S)==4*S);
 /* Landed late: 4 minutes still comes first. */
 assert(post_launch_vent_due(VENT_AFTER_LAUNCH_MS,VENT_AFTER_LAUNCH_MS,1,2*S));
 assert(post_launch_vent_remaining_ms(238*S,238*S,1,1*S)==2*S);
}

static void landed_before_launch_ignored(void){
 /* Landed told before Launch (since_landed > since_launch). */
 assert(!post_launch_vent_due(100*S,100*S,1,100*S+1));
 assert(!post_launch_vent_due(200*S,200*S,1,300*S));
 assert(post_launch_vent_due(VENT_AFTER_LAUNCH_MS,VENT_AFTER_LAUNCH_MS,1,300*S));
 /* Told exactly at Launch counts (after the guard). */
 assert(post_launch_vent_due(VENT_BURN_GUARD_MS,VENT_BURN_GUARD_MS,1,VENT_BURN_GUARD_MS));
}

static void landed_before_countdown_start_ignored(void){
 /* Operator valve command at T+300 s restarted the countdown; Landed at T+200 s. */
 assert(!post_launch_vent_due(310*S,10*S,1,110*S));
 assert(!post_launch_vent_due(449*S,149*S,1,249*S));
 assert(post_launch_vent_due(450*S,150*S,1,250*S));
 /* Landed told after the operator command: 5 s after it. */
 assert(!post_launch_vent_due(320*S,20*S,1,4*S));
 assert(post_launch_vent_due(321*S,21*S,1,5*S));
}

static void burn_guard(void){
 /* A wrong Landed during the burn never vents before Launch + 60 s. */
 for(uint64_t t=0;t<VENT_BURN_GUARD_MS;t+=250)assert(!post_launch_vent_due(t,t,1,t));
 assert(post_launch_vent_due(VENT_BURN_GUARD_MS,VENT_BURN_GUARD_MS,1,VENT_BURN_GUARD_MS-10*S));
 assert(post_launch_vent_remaining_ms(20*S,20*S,1,10*S)==40*S);
}

static void start_floor(void){
 /* Countdown started late (link lost at T+200 s): 150 s after its start. */
 assert(!post_launch_vent_due(349*S,149*S,0,0));
 assert(post_launch_vent_due(350*S,150*S,0,0));
 assert(post_launch_vent_remaining_ms(300*S,100*S,0,0)==50*S);
 /* Started before Launch (link lost on the pad): 4 minutes after Launch. */
 assert(!post_launch_vent_due(VENT_AFTER_LAUNCH_MS-1U,900*S,0,0));
 assert(post_launch_vent_due(VENT_AFTER_LAUNCH_MS,900*S,0,0));
}

static void monotonic(void){
 /* Once due, it stays due as every clock advances together. */
 for(uint64_t landed_at=0;landed_at<=400*S;landed_at+=7*S)
  for(uint64_t start=0;start<=300*S;start+=13*S){
   uint8_t was=0;uint64_t first=0;
   for(uint64_t t=0;t<=600*S;t+=250){
    const uint8_t l=t>=landed_at;const uint64_t sl=l?t-landed_at:0;
    const uint64_t ss=t>=start?t-start:0;
    const uint8_t due=post_launch_vent_due(t,ss,l,sl);
    const uint64_t left=post_launch_vent_remaining_ms(t,ss,l,sl);
    assert(due==(left==0));
    if(was)assert(due);
    if(due&&!was){was=1;first=t;assert(t>=VENT_BURN_GUARD_MS);}
    if(!due)assert(t+left>t);
   }
   assert(was);
   /* Whichever comes first, never later than both, never before the guard. */
   uint64_t a=VENT_AFTER_LAUNCH_MS;if(start+VENT_AFTER_LINK_LOSS_MS>a)a=start+VENT_AFTER_LINK_LOSS_MS;
   uint64_t expect=a;
   if(landed_at>=start&&landed_at+VENT_AFTER_LANDED_MS<expect)expect=landed_at+VENT_AFTER_LANDED_MS;
   if(expect<VENT_BURN_GUARD_MS)expect=VENT_BURN_GUARD_MS;
   expect=(expect+249)/250*250;
   assert(first==expect);
  }
}

int main(int argc,char**argv){
 if(argc<2)return 2;
 const char*c=argv[1];
 if(!strcmp(c,"four_minutes"))four_minutes();
 else if(!strcmp(c,"landed"))landed_five_seconds();
 else if(!strcmp(c,"landed_before_launch"))landed_before_launch_ignored();
 else if(!strcmp(c,"landed_before_start"))landed_before_countdown_start_ignored();
 else if(!strcmp(c,"guard"))burn_guard();
 else if(!strcmp(c,"start"))start_floor();
 else if(!strcmp(c,"monotonic"))monotonic();
 else return 2;
 puts("ok");return 0;
}
'''


class PostLaunchVentRuleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='vb-vent-rule-')
        tmp = Path(cls.tmp.name)
        (tmp / 'rule.c').write_text(HARNESS)
        cls.exe = tmp / 'rule'
        # No board, RTOS or HAL header: the module stands alone.
        subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                        '-I', str(ROOT / 'Core/Inc'), str(tmp / 'rule.c'),
                        str(ROOT / 'Core/Src/post_launch_vent_rule.c'), '-o', str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, name):
        result = subprocess.run([str(self.exe), name], capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_no_vent_at_60_or_150_s_vent_at_4_minutes(self): self.run_case('four_minutes')
    def test_vent_5_s_after_landed(self): self.run_case('landed')
    def test_landed_before_launch_is_ignored(self): self.run_case('landed_before_launch')
    def test_landed_before_operator_restart_is_ignored(self): self.run_case('landed_before_start')
    def test_never_within_60_s_of_launch(self): self.run_case('guard')
    def test_late_countdown_start_keeps_150_s(self): self.run_case('start')
    def test_whichever_first_and_monotonic(self): self.run_case('monotonic')

    def test_module_is_portable(self):
        for name in ('Core/Inc/post_launch_vent_rule.h', 'Core/Src/post_launch_vent_rule.c'):
            text = (ROOT / name).read_text()
            includes = [l for l in text.splitlines() if l.startswith('#include')]
            self.assertTrue(all(i in ('#include <stdint.h>', '#include "post_launch_vent_rule.h"') for i in includes),
                            includes)
        header = (ROOT / 'Core/Inc/post_launch_vent_rule.h').read_text()
        self.assertIn('#define VENT_AFTER_LAUNCH_MS 240000U', header)
        self.assertIn('#define VENT_AFTER_LANDED_MS 5000U', header)
        self.assertIn('#define VENT_BURN_GUARD_MS 60000U', header)
        self.assertIn('#define VENT_AFTER_LINK_LOSS_MS 150000U', header)
        self.assertIn('post_launch_vent_rule.c', (ROOT / 'CMakeLists.txt').read_text())


if __name__ == '__main__':
    unittest.main()
