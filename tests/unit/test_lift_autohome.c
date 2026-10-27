/* lift_autohome: ADR-0002 gate / one-shot / observe. Host-only. */
#include "lift_autohome.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define BOOT 7u

static lift_autohome_t aut;
static lift_autohome_inputs_t good;
static mechanism_action_request_t req;
static mechanism_action_status_t st;

static void full(void)
{
    memset(&good, 0, sizeof(good));
    good.safety_ok = good.motion_allowed = good.bms_ok = good.motor_ready = true;
    good.feedback_ok = good.params_measured = good.online = good.confirmed = true;
    good.now = 1000000;
}

static void observe(mechanism_result_t r, mechanism_reason_t why, bool homed)
{
    memset(&st, 0, sizeof(st));
    st.boot_generation = BOOT;
    st.result = r;
    st.reason = why;
    st.homed = homed;
    amr_lift_autohome_observe(&aut, &st);
}

static void gate_matrix(void)
{
    /* Every missing condition must block, including confirmed alone. */
    for (unsigned k = 0; k < 8u; ++k) {
        amr_lift_autohome_init(&aut, BOOT);
        full();
        bool *slot = &good.safety_ok;
        /* Field order in lift_autohome_inputs_t matches this index order. */
        slot[k] = false;
        assert(!amr_lift_autohome_ready(&good));
        assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_ERR_STATE);
        assert(!aut.started && aut.state == AMR_LIFT_AUTOHOME_WAITING);
    }
    /* NULL inputs must not crash and must not be ready. */
    assert(!amr_lift_autohome_ready(NULL));
    assert(amr_lift_autohome_build(NULL, &good, &req) == AMR_ERR_PARAM);
    assert(amr_lift_autohome_build(&aut, NULL, &req) == AMR_ERR_PARAM);
    assert(amr_lift_autohome_build(&aut, &good, NULL) == AMR_ERR_PARAM);
}

static void build_once(void)
{
    amr_lift_autohome_init(&aut, BOOT);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    /* Request shape: HOME, 2 mm/s, 120 s, internal id, no target. */
    assert(req.op == MECHANISM_HOME);
    assert(req.speed_limit == AMR_LIFT_AUTOHOME_SPEED_UM_S);
    assert(req.speed_limit == 2000);
    assert(req.timeout_us == AMR_LIFT_AUTOHOME_TIMEOUT_US);
    assert(req.timeout_us == 120000000u);
    assert(req.action_id == AMR_LIFT_AUTOHOME_ACTION_ID);
    assert(req.boot_generation == BOOT);
    assert(req.target == 0);
    assert(req.accepted_at == good.now);
    assert(aut.started && aut.state == AMR_LIFT_AUTOHOME_RUNNING);
    assert(aut.action_id == AMR_LIFT_AUTOHOME_ACTION_ID);
    /* One-shot: a second build is refused even with everything still fine. */
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_ERR_STATE);
    assert(aut.state == AMR_LIFT_AUTOHOME_RUNNING);
}

static void observe_paths(void)
{
    /* SUCCEEDED -> DONE, reason cleared, homed propagated. */
    amr_lift_autohome_init(&aut, BOOT);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    observe(MECHANISM_ACCEPTED, MECHANISM_REASON_NONE, false);
    assert(aut.state == AMR_LIFT_AUTOHOME_RUNNING && !aut.homed);
    observe(MECHANISM_SUCCEEDED, MECHANISM_REASON_NONE, true);
    assert(aut.state == AMR_LIFT_AUTOHOME_DONE);
    assert(aut.reason == MECHANISM_REASON_NONE && aut.homed);

    /* FAILED -> DONE with the kernel reason preserved. */
    amr_lift_autohome_init(&aut, BOOT);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    observe(MECHANISM_FAILED, MECHANISM_REASON_SAFETY, false);
    assert(aut.state == AMR_LIFT_AUTOHOME_DONE);
    assert(aut.reason == MECHANISM_REASON_SAFETY);

    /* CANCELED -> DONE too: an operator cancel still consumes the attempt. */
    amr_lift_autohome_init(&aut, BOOT);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    observe(MECHANISM_CANCELED, MECHANISM_REASON_NONE, false);
    assert(aut.state == AMR_LIFT_AUTOHOME_DONE);

    /* REJECTED (submit refused) -> DONE, never back to WAITING. */
    amr_lift_autohome_init(&aut, BOOT);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    observe(MECHANISM_REJECTED, MECHANISM_REASON_CONFIG, false);
    assert(aut.state == AMR_LIFT_AUTOHOME_DONE);
    assert(aut.reason == MECHANISM_REASON_CONFIG);

    /* A stale generation must not move our state. */
    amr_lift_autohome_init(&aut, BOOT);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    memset(&st, 0, sizeof(st));
    st.boot_generation = BOOT + 1u;
    st.result = MECHANISM_SUCCEEDED;
    st.homed = true;
    amr_lift_autohome_observe(&aut, &st);
    assert(aut.state == AMR_LIFT_AUTOHOME_RUNNING && !aut.homed);
}

static void rearm_path(void)
{
    amr_lift_autohome_init(&aut, BOOT);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    observe(MECHANISM_FAILED, MECHANISM_REASON_LIMIT, false);
    assert(aut.state == AMR_LIFT_AUTOHOME_DONE);
    /* Re-arm only after a fresh human confirmation round. */
    amr_lift_autohome_rearm(&aut);
    assert(aut.state == AMR_LIFT_AUTOHOME_WAITING && !aut.started);
    full();
    assert(amr_lift_autohome_build(&aut, &good, &req) == AMR_OK);
    assert(aut.started && aut.state == AMR_LIFT_AUTOHOME_RUNNING);
    /* homed is not invented by re-arm. */
    assert(!aut.homed);
    observe(MECHANISM_SUCCEEDED, MECHANISM_REASON_NONE, true);
    assert(aut.homed && aut.state == AMR_LIFT_AUTOHOME_DONE);
}

static void null_safety(void)
{
    amr_lift_autohome_init(NULL, BOOT);
    amr_lift_autohome_rearm(NULL);
    observe(MECHANISM_SUCCEEDED, MECHANISM_REASON_NONE, true);
    amr_lift_autohome_observe(NULL, &st);
    amr_lift_autohome_observe(&aut, NULL);
}

int main(void)
{
    gate_matrix();
    build_once();
    observe_paths();
    rearm_path();
    null_safety();
    puts("lift_autohome: gate/one-shot/observe/rearm/null passed");
    return 0;
}
