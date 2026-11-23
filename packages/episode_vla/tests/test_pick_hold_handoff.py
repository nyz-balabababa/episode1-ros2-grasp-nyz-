import json
import numpy as np
from episode_vla.progress import ChunkBuffer

def q(arm=0,grip=1):
    return np.array([arm,0,0,0,0,0,grip],float)

def admit(p,rows,origin=None,command=None,revision=0,now=.3):
    return p.replace(np.asarray(rows),0,1,now,q() if origin is None else origin,
                     q() if command is None else command,revision)

def test_contact_like_gap_continuation_keeps_closed_command():
    p=ChunkBuffer(handoff_mode="pick_hold")
    for _ in range(6):p.observe(q(0,.6),q(0,.04))
    rows=np.tile(q(.06,.4),(50,1));rows[:,6]=np.linspace(.4,.1,50)
    assert admit(p,rows,q(0,.6),q(0,.04))=="accepted"
    assert p.last_admission["preserved_close"]
    assert np.max(p.actions[:,6])==.04
    assert p.sample(.3)[6]==.04

def test_explicit_reopen_is_not_silently_clamped():
    p=ChunkBuffer(handoff_mode="pick_hold")
    for _ in range(6):p.observe(q(0,.6),q(0,.04))
    rows=np.tile(q(.06,.4),(50,1));rows[20:,6]=1
    assert admit(p,rows,q(0,.6),q(0,.04))=="rejected"
    assert not p.last_admission["preserved_close"]

def test_serial_close_aligns_arm_before_closing():
    p=ChunkBuffer(handoff_mode="pick_hold");p.observe(q(),q())
    assert admit(p,[q(.06,0)]*50)=="accepted"
    json.dumps(p.last_admission)
    a=p.sample(.3)
    assert a[0]==.06 and a[6]==1
    p.observe(q(.04),q(.04))
    assert p.sample(.34)[6]==0

def test_serial_bridge_does_not_expand_join_bound():
    p=ChunkBuffer(handoff_mode="pick_hold");p.observe(q(),q())
    assert admit(p,[q(.13,0)]*50)=="rejected"

def test_serial_bridge_stall_remains_bounded():
    p=ChunkBuffer(handoff_mode="pick_hold");p.observe(q(),q())
    assert admit(p,[q(.06,0)]*50)=="accepted"
    json.dumps(p.last_admission)
    assert p.sample(.3) is not None
    assert p.sample(.81) is None and p.stalled

def test_stage_fence_still_rejects_late_result():
    p=ChunkBuffer(handoff_mode="pick_hold");p.observe(q(),q())
    p.observe(q(0,.5),q(0,0))
    assert admit(p,[q(0,0)]*50)=="rejected"
    assert p.last_admission["reason"]=="phase_revision"

def test_prefix_is_replayed_not_skipped():
    p=ChunkBuffer(handoff_mode="pick_hold")
    p.observe(q(.05),q(.05));p.observe(q(.06),q(.06))
    rows=[q(.06,1),q(.07,0)]+[q(.07,0)]*48
    assert admit(p,rows)=="accepted"
    assert p.last_admission["prefix_recovery"]
    assert p.phase==0
    assert p.sample(.3)[6]==1
