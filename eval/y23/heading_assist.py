import numpy as np
class HeadingAssist:
    """Simulation only. Set initial heading relative to route, in radians."""
    def __init__(self, initial_heading, follow_lateral_reference, bias=0.):
        self.heading=initial_heading
        self.follow=follow_lateral_reference
        self.bias=bias
        self.ref=self.base_y=self.ref_y=0.
    def command(self,cmd,memory):
        self.base_y+=.02*(cmd[0]*np.sin(self.heading)+cmd[1]*np.cos(self.heading))
        if cmd[0]<=.17:return 0.
        if memory[0]==0 and abs(memory[1])<=100:
            cross=self.base_y-(self.ref_y if self.follow else 0.)
            return np.clip(4*(self.ref-self.heading)-1.2*cross,-.25,.25)
        if 0<memory[0]<60:
            return np.clip(.5*(self.ref-self.heading),-.08,.08)
        return 0.
    def imu(self,gy,gz,wy,wz):
        self.heading-=.005*(gy*wy+gz*(wz-self.bias))/max(.4,gy*gy+gz*gz)
    def finish(self,cmd):
        self.ref+=.02*cmd[2]
        self.ref_y+=.02*(np.sin(self.ref)*cmd[0]+np.cos(self.ref)*cmd[1])
