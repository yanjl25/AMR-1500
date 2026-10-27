"""Measure actual encoder-derived speed using producer time, not arrival bursts."""
class SpeedWindow:
    def __init__(self,tick_ms):
        self.tick=tick_ms;self.travel=0;self.peak=0.;self.fast_span=0.;self.best_span=0.;self.samples=0
    def observe(self,travel_mdeg,tick_ms):
        dt=((tick_ms-self.tick)&0xffffffff)/1000
        if dt==0:
            assert travel_mdeg==self.travel,'Position changed at duplicate source time'
            return
        assert 0<dt<.7,'Speed measurement source gap/future'
        speed=abs(travel_mdeg-self.travel)/dt;self.peak=max(self.peak,speed);self.samples+=1
        self.fast_span=self.fast_span+dt if speed>=90000 else 0.
        self.best_span=max(self.best_span,self.fast_span);self.tick=tick_ms;self.travel=travel_mdeg
    def qualify(self):
        assert self.samples>=2 and self.best_span>=.15-1e-8,'No sustained >=90deg/s segment for 0.15s'
        return dict(peak_deg_s=self.peak/1000,fastest_continuous_seconds=self.best_span,
            sample_count=self.samples,threshold_deg_s=90,measurement='encoder positions / producer uptime')
