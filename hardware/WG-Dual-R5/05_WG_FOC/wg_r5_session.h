/* Session supervision for a serialized WG_FOC task.
 * No CAN parser or command decoder. Supply controller status and validated,
 * timestamped metadata from the selected application protocol.
 * Nothing in this file requests torque or raises EN. */
#ifndef WG_R5_SESSION_H
#define WG_R5_SESSION_H
#include "wg_r5.h"
#include <stdint.h>
typedef struct {
    wg_r5_board_t *board;
    void (*clear_queue)(void *ctx);
    void *queue;
    uint32_t epoch, seq, last_ms;
    uint16_t identifier;
    bool fault, waiting, live;
} wg_r5_session_t;
typedef struct {
    uint32_t epoch, sequence, received_ms, id;
    uint8_t dlc;
    bool data, standard, verified, stop;
} wg_r5_metadata_t;
enum { WG_R5_GAP_MS=30u, WG_R5_AGE_MS=5u };
static inline bool wg_r5_lost(wg_r5_session_t *s)
{
    if(s){
        s->live=false;
        s->waiting=false;
        s->fault=true;
        if(s->board)wg_r5_trip(s->board,WG_R5_TRIPPED);
        if(s->clear_queue)s->clear_queue(s->queue);
    }
    return false;
}
/* Local action only, after the physical inhibit and a new board init.
 * Keep this object across reconnects. Epoch zero and reuse are invalid.
 * Across power cycles use a fresh epoch negotiated by the application. */
static inline bool wg_r5_local_session(wg_r5_session_t *s,uint32_t now,uint32_t epoch)
{
    if(!s||!s->board||!s->clear_queue||s->identifier>0x7ffu||
       !epoch||epoch<=s->epoch||s->board->error||s->board->requested||
       s->board->axis[0].running||s->board->axis[1].running||
       s->board->axis[0].granted||s->board->axis[1].granted)return wg_r5_lost(s);
    s->clear_queue(s->queue);
    s->epoch=epoch;s->seq=0;s->last_ms=now;
    s->fault=s->live=false;s->waiting=true;
    return true;
}
/* Call from a watchdog independent of RX (e.g. every 1 ms), and at the
 * authorization edge. 'healthy' includes no bus-off, error passive, stuff
 * error, RX overrun, stale timestamps or abandoned pending TX request. */
static inline bool wg_r5_watch(wg_r5_session_t *s,uint32_t now,bool healthy)
{
    if(!s || s->fault)return false;
    if(!s->board || s->board->error || !s->epoch || !healthy ||
       (uint32_t)(now-s->last_ms)>=WG_R5_GAP_MS)return wg_r5_lost(s);
    return s->live && !s->waiting;
}
/* Pass only frames addressed to this session, before dispatching control data.
 * RX queue time cannot extend the lease. Return true = fresh payload allowed,
 * not a local start request. Invalid payloads revoke the whole session. */
static inline bool wg_r5_receive(wg_r5_session_t *s,uint32_t now,bool healthy,const wg_r5_metadata_t *f)
{
    if(!s || s->fault)return false;
    (void)wg_r5_watch(s,now,healthy);
    if(s->fault)return false;
    if(!f || !f->verified || !f->data || !f->standard || f->id!=s->identifier ||
       f->dlc!=8u || f->stop || f->epoch!=s->epoch || !f->sequence ||
       f->sequence!=s->seq+1u || (uint32_t)(now-f->received_ms)>WG_R5_AGE_MS ||
       (uint32_t)(f->received_ms-s->last_ms)>=WG_R5_GAP_MS)return wg_r5_lost(s);
    s->last_ms=f->received_ms;s->seq=f->sequence;
    s->waiting=false;s->live=true;
    return true;
}
#endif
