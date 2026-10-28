import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from lift_action_guard import STATE_TTL_SECONDS, require_fresh_states

class GuardTests(unittest.TestCase):
    def latest(self):
        return {name: (10., {}) for name in STATE_TTL_SECONDS}

    def test_slow_topic_regular_publication_with_jitter(self):
        state = self.latest();state['system']=(8.95,{})
        require_fresh_states(state,10.)  # 1.05 sec age is normal for 1 Hz.

    def test_each_source_still_expires(self):
        for name, ttl in STATE_TTL_SECONDS.items():
            with self.subTest(name=name):
                state=self.latest();state[name]=(10.-ttl,{})
                with self.assertRaisesRegex(AssertionError, 'Stale '+name):
                    require_fresh_states(state,10.)

    def test_fast_safety_expiry_is_independent(self):
        state=self.latest();state['safety']=(9.4,{});state['system']=(8.,{})
        with self.assertRaisesRegex(AssertionError, 'Stale safety'):
            require_fresh_states(state,10.)

    def test_missing_and_future_sources_fail(self):
        state=self.latest();del state['mechanism']
        with self.assertRaisesRegex(AssertionError, 'Missing state topics: mechanism'):
            require_fresh_states(state,10.)
        state=self.latest();state['drive']=(10.01,{})
        with self.assertRaisesRegex(AssertionError, 'Stale drive'):
            require_fresh_states(state,10.)

if __name__=='__main__': unittest.main()
