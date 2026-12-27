/* Compare the integer interval solver with a full trigger scan.
 * The oracle uses absolute time from the first valley, not peak offsets.
 */
#include "wg_r5_window.h"
#ifdef WG_WIN_ARM_CHECK
bool target_window(const wg_win_need_t *r,uint16_t c,wg_win_result_t *z)
{ return wg_win_plan(r,c,z); }
#else
#include <stdio.h>
#include <assert.h>
#include <limits.h>

static uint32_t rand_state=435u;
static unsigned draw(unsigned limit)
{
    rand_state=rand_state*1664525u+1013904223u;
    return (rand_state>>8u)%limit;
}
static void check(uint16_t c,wg_win_need_t r)
{
    wg_win_result_t p,m;
    const bool hit=wg_win_plan(&r,c,&p);
    int worst=INT_MIN,first=0,last=0;
    for (int t=1;t<7200;t++) {
        const int earliest=t-r.jitter;
        const int last_result=t+3*4+2+2*(190+50)+r.jitter;
        const int end=last_result+r.execute;
        const int left=earliest-(c+r.after),right=14400-c-r.before-last_result;
        const int closer=(left<right)?left:right;
        const bool pass=earliest>c+r.after && last_result<14400-c-r.before &&
                        end<14400-r.commit;
        const bool ok=wg_win_score(&r,c,(uint16_t)t,&m);
        assert(ok==pass);
        if (!pass) continue;
        if (!first) first=t;
        last=t;
        if (closer>worst) worst=closer;
        assert(m.early_slack==left && m.late_slack==right);
        assert(m.compute_limit==14400-r.commit-last_result && m.commit_slack==14400-r.commit-end);
    }
    assert(hit==(first>0));
    if (hit) {
        assert(p.lead_min==7200-last && p.lead_max==7200-first);
        assert((p.early_slack<p.late_slack?p.early_slack:p.late_slack)==worst);
        assert(p.commit_slack>0);
    } else {assert(p.lead_min==0 && p.candidate_ccr4==0);}
}

int main(void)
{
    wg_win_result_t o;
    wg_win_need_t s={432,72,15,6000,144};
    assert(wg_win_plan(&s,6480,&o));
    assert(o.candidate_ccr4==7133 && o.early_slack==206 && o.late_slack==206);
    assert(o.compute_limit==6614 && o.commit_slack==614);
    assert(!wg_win_score(&s,6480,0,&o) && !wg_win_score(&s,6480,7200,&o));
    assert(!wg_win_plan(0,6480,&o) && !wg_win_plan(&s,6480,0));
    assert(!wg_win_plan(&s,6481,&o) && !wg_win_plan(&s,719,&o));
    for (int i=0;i<5;i++) {
        wg_win_need_t q=s;
        uint16_t *fields[]={&q.after,&q.before,&q.jitter,&q.execute,&q.commit};
        *fields[i]=0;
        assert(!wg_win_plan(&q,6480,&o));
        *fields[i]=UINT16_MAX;
        check(6480,q);
    }
    for (unsigned c=720;c<=6480;c++) check((uint16_t)c,s);
    for (int k=0;k<4096;k++) {
        const wg_win_need_t q={(uint16_t)(1+draw(1300)),(uint16_t)(1+draw(450)),
           (uint16_t)(1+draw(240)),(uint16_t)(1+draw(9500)),(uint16_t)(1+draw(540))};
        check((uint16_t)(720+draw(5761)),q);
    }
    puts("PASS 9862 timing cases x 7199 up-count trigger positions");
    return 0;
}
#endif
