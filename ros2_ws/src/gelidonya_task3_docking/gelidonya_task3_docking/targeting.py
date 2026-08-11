from collections import deque

BERTH_PAIRS={'left':{1,3},'middle':{7,2},'right':{0,1}}
UNAMBIGUOUS={0:'right',2:'middle',3:'left',7:'middle'}
PARALLEL={4:'right',5:'middle',6:'left'}

def resolve_berth(ids, pairs=BERTH_PAIRS):
    seen=set(ids); matches=[name for name,pair in pairs.items() if set(pair)<=seen]
    if len(matches)==1: return matches[0]
    if matches: return None
    candidates={UNAMBIGUOUS[i] for i in seen if i in UNAMBIGUOUS}
    return next(iter(candidates)) if len(candidates)==1 else None

def resolve_parallel(ids):
    candidates={PARALLEL[i] for i in ids if i in PARALLEL}
    return next(iter(candidates)) if len(candidates)==1 else None

class TemporalLock:
    """Consecutive confirmation; a lock survives misses and competing flashes."""
    def __init__(self, frames=5, soft_timeout=.5, hard_timeout=2.):
        if not 3 <= frames <= 5: raise ValueError('confirmation_frames must be 3..5')
        self.frames=frames; self.soft=soft_timeout; self.hard=hard_timeout; self.reset()
    def reset(self):
        self.candidate=None; self.count=0; self.locked=None; self.last_seen=None
    def update(self, candidate, now):
        if self.locked is not None:
            if candidate==self.locked: self.last_seen=now
            return self.locked
        if candidate is None: self.candidate=None; self.count=0; return None
        if candidate==self.candidate: self.count+=1
        else: self.candidate=candidate; self.count=1
        if self.count>=self.frames: self.locked=candidate; self.last_seen=now
        return self.locked
    def loss(self, now):
        if self.locked is None or self.last_seen is None: return 'unlocked'
        age=now-self.last_seen
        return 'hard' if age>=self.hard else ('soft' if age>=self.soft else 'ok')
