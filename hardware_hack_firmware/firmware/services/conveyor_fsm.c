/** @file conveyor_fsm.c
 * @brief Deterministic belt policy with wrap-safe timers and no SDK dependency.
 */
#include "conveyor_fsm.h"
#include <stddef.h>
void conveyor_fsm_init(conveyor_fsm_t *fsm)
{
    if (fsm != NULL)
    {
        *fsm = (conveyor_fsm_t){ .state = CON_BOOT_WAIT_WIFI };
    }
}
void conveyor_fsm_interrupt(conveyor_fsm_t *fsm)
{
    if (fsm != NULL)
    {
        if (fsm->state == CON_SORTING)
        {
            fsm->manual_clearance = true;
            fsm->unresolved = true;
        }
        if (fsm->state == CON_CLASSIFYING)
        {
            fsm->unresolved = true;
        }
        fsm->state = CON_BOOT_WAIT_WIFI;
        fsm->phase = 0U;
    }
}
bool conveyor_fsm_arm(conveyor_fsm_t *fsm)
{
    if ((fsm == NULL) || (fsm->state != CON_BOOT_WAIT_WIFI))
    {
        return false;
    }
    fsm->state = CON_IDLE;
    return true;
}
void conveyor_fsm_presence(conveyor_fsm_t *fsm, bool present)
{
    if ((fsm != NULL) && !present)
    {
        fsm->unresolved = false;
        fsm->manual_clearance = false;
    }
}
conveyor_action_t conveyor_fsm_command(conveyor_fsm_t *fsm, bool reverse,
    uint32_t duration_ms, bool present, uint32_t now_ms)
{
    if ((fsm == NULL) || (fsm->state != CON_IDLE) || (duration_ms == 0U) ||
        (duration_ms > 15000U) || fsm->manual_clearance || (reverse && fsm->unresolved))
    {
        return CON_ACTION_NONE;
    }
    fsm->since_ms = now_ms;
    fsm->duration_ms = duration_ms;
    fsm->phase = 0U;
    if (!reverse && present)
    {
        fsm->state = CON_CLASSIFYING;
        return CON_ACTION_CLASSIFY;
    }
    fsm->state = reverse ? CON_REVERSE : CON_FORWARD;
    return reverse ? CON_ACTION_REVERSE : CON_ACTION_FORWARD;
}
conveyor_action_t conveyor_fsm_decide(conveyor_fsm_t *fsm,
    conveyor_decision_t decision, uint32_t now_ms)
{
    if ((fsm == NULL) || (fsm->state != CON_CLASSIFYING))
    {
        return CON_ACTION_NONE;
    }
    if ((decision != CON_DECISION_ACCEPT) && (decision != CON_DECISION_REJECT))
    {
        fsm->unresolved = true;
        fsm->state = CON_IDLE;
        return CON_ACTION_NEUTRAL;
    }
    fsm->decision = decision;
    fsm->state = CON_SORTING;
    fsm->since_ms = now_ms;
    fsm->phase = 0U;
    return decision == CON_DECISION_ACCEPT ? CON_ACTION_ACCEPT : CON_ACTION_REJECT;
}
conveyor_action_t conveyor_fsm_step(conveyor_fsm_t *fsm, bool falling,
    uint32_t now_ms, const conveyor_timing_t *timing)
{
    if ((fsm == NULL) || (timing == NULL))
    {
        return CON_ACTION_NONE;
    }
    const uint32_t elapsed_ms = now_ms - fsm->since_ms;
    switch (fsm->state)
    {
        case CON_IDLE:
            if (falling && !fsm->manual_clearance)
            {
                fsm->state = CON_CLASSIFYING;
                return CON_ACTION_CLASSIFY;
            }
            break;
        case CON_FORWARD:
            if (falling)
            {
                fsm->state = CON_CLASSIFYING;
                fsm->since_ms = now_ms;
                fsm->phase = 1U;
                return CON_ACTION_BRAKE;
            }
            if (elapsed_ms >= fsm->duration_ms)
            {
                fsm->state = CON_IDLE;
                return CON_ACTION_STOP;
            }
            break;
        case CON_REVERSE:
            if (elapsed_ms >= fsm->duration_ms)
            {
                fsm->state = CON_IDLE;
                return CON_ACTION_STOP;
            }
            break;
        case CON_CLASSIFYING:
            if ((fsm->phase == 1U) && (elapsed_ms >= timing->brake_ms))
            {
                fsm->phase = 0U;
                return CON_ACTION_CLASSIFY;
            }
            break;
        case CON_SORTING:
            if ((fsm->phase == 0U) && (elapsed_ms >= timing->settle_ms))
            {
                fsm->phase = 1U;
                fsm->since_ms = now_ms;
                return CON_ACTION_FORWARD;
            }
            if ((fsm->phase == 1U) && (elapsed_ms >= timing->clear_ms))
            {
                fsm->phase = 2U;
                return CON_ACTION_STOP;
            }
            if (fsm->phase == 2U)
            {
                fsm->phase = 3U;
                fsm->since_ms = now_ms;
                return CON_ACTION_NEUTRAL;
            }
            if ((fsm->phase == 3U) && (elapsed_ms >= timing->settle_ms))
            {
                if (fsm->decision == CON_DECISION_ACCEPT)
                {
                    if (fsm->accept_count < UINT32_MAX) { ++fsm->accept_count; }
                }
                else
                {
                    if (fsm->reject_count < UINT32_MAX) { ++fsm->reject_count; }
                }
                fsm->unresolved = false;
                fsm->state = CON_IDLE;
            }
            break;
        case CON_BOOT_WAIT_WIFI:
        default:
            break;
    }
    return CON_ACTION_NONE;
}
const char *conveyor_fsm_state_name(conveyor_state_t state)
{
    switch (state)
    {
        case CON_IDLE: return "IDLE";
        case CON_FORWARD: return "CON_FOR";
        case CON_REVERSE: return "CON_REV";
        case CON_CLASSIFYING: return "CLASSIFYING";
        case CON_SORTING: return "SORTING";
        case CON_BOOT_WAIT_WIFI:
        default: return "BOOT_WAIT_WIFI";
    }
}
