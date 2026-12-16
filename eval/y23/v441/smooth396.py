import math
class GravityBias:
    """Fit gyro z offset and linear drift from successive body gravity directions."""
    def __init__(self,gravity,initial):
        self.g=tuple(gravity)
        self.fx=self.fy=0.;self.aa=800.;self.ab=0.;self.bb=45.;self.ra=800*initial;self.rb=0.
        self.t=self.prev=0.;self.initial=initial
    def update(self,g,w,dt=.005):
        x,y,z=g;u,v,r=self.g;self.g=(x,y,z)
        a,b,c=w
        X,Y,Z=(x+u)*.5,(y+v)*.5,(z+r)*.5
        self.t+=dt
        U,V=self.fx,self.fy
        self.fx+=.012*(X-U);self.fy+=.012*(Y-V)
        # Project onto the preceding low-pass signal to suppress differenced gravity noise.
        theta=math.sqrt(a*a+b*b+(c-self.initial)**2)*dt*.5
        factor=theta/math.tan(theta) if theta else 1.
        rx=(x-u)*factor/dt-Y*c+Z*b
        ry=(y-v)*factor/dt-Z*a+X*c
        value=U*ry-V*rx;weight=max(0.,U*X+V*Y)
        t=self.t/100
        self.aa+=weight;self.ab+=weight*t;self.bb+=weight*t*t
        self.ra+=value;self.rb+=value*t
        det=self.aa*self.bb-self.ab**2
        intercept=(self.bb*self.ra-self.ab*self.rb)/det
        slope=(self.aa*self.rb-self.ab*self.ra)/det/100
        integrated=max(-.002,min(.002,intercept-self.initial+.5*slope*self.t))*self.t
        change=max(-.0001,min(.0001,(integrated-self.prev)*.005));self.prev+=change
        return change,intercept+slope*self.t

