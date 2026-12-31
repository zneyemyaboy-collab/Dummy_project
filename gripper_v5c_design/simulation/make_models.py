"""Create the three self-contained PLECS 4.8 test circuits used by this review.
All dimensions use the normal Schematic five-unit grid. There is no hardware I/O.
"""
from pathlib import Path
from itertools import combinations
from collections import Counter
import json,math,html,re
ROOT=Path(__file__).resolve().parent
RESULTS=ROOT/'results'
RESULTS.mkdir(exist_ok=True)
class Sheet:
    def __init__(self,name,caption,vars,span,dt,size):
        self.name=name;self.params=vars;self.span=span;self.dt=dt;self.size=size
        self.comps={};self.poles={};self.edges=[];self.lines=[];self.texts=[];self.tags={}
        self.note(size[0]//10*5,30,caption,True)
    def c(self,kind,name,x,y,d='up',visible=True,label='south',flip=False,**pr):
        assert name not in self.comps and x%5==y%5,(name,x,y)
        self.comps[name]=(kind,x,y,d,visible,label,flip,pr)
        pins={'up':[(0,-20),(0,20)],'down':[(0,20),(0,-20)],'right':[(20,0),(-20,0)],'left':[(-20,0),(20,0)]}[d]
        if kind in ['CurrentSource','DCCurrentSource','Diode']:
            # Arrow points in the direction of conduction, T1 enters at the tail.
            pins=pins[::-1]
        if kind=='Diode':pins=[(a*3//2,b*3//2)for a,b in pins]
        if kind in ('CurrentSource','MosfetWithDiode'):pins=pins+[(-35,0)]
        if kind=='Voltmeter':pins=pins+[(15,0)]
        if kind=='Ammeter':pins=pins+[(0,-15)]
        if kind in ('PulseGenerator','Step','Constant'):pins=[(30,0)]
        if kind=='Goto':pins=[(-20,0)]
        if kind=='From':pins=[(10,0)]
        if kind=='SignalMux':pins=[(10,0)]+[(-15,(2*i-int(pr['Width'])+1)*5)for i in range(int(pr['Width']))]
        if kind=='Output':pins=[(-30,0)]
        for i,(dx,dy)in enumerate(pins,1):self.poles[name+'.'+str(i)]=(x+dx,y+dy)
        return name
    def note(self,x,y,txt,head=False):
        self.texts.append((x,y,txt,head))
    def src(self,n,x,y,var='Vs'):
        return self.c('DCVoltageSource',n,x,y,label='west',V=var)
    def r(self,n,x,y,var,v=False):
        return self.c('Resistor',n,x,y,'up'if v else 'left',True,'west' if v else 'north',R=var)
    def l(self,n,x,y,var,ii=0,v=False):
        return self.c('Inductor',n,x,y,'up'if v else 'left',True,'east' if v else 'north',L=var,i_init=ii)
    def cap(self,n,x,y,var,init=0):
        return self.c('Capacitor',n,x,y,label='west',C=var,v_init=init)
    def diode(self,n,x,y,vf,ron,d='right'):
        return self.c('Diode',n,x,y,d,True,'north' if d=='right'else 'west',d=='right',Vf=vf,Ron=ron,thermal='',Rth=0,T_init=0)
    def sig(self,n,m,pts=()):self.wire(n,m,pts,True)
    def wire(self,a,b,pts=(),sig=False):self.edges.append((a,'Signal' if sig else 'Wire',pts,b))
    def node(self,a,pts,*branches):self.edges.append((a,'Wire',pts,branches))
    def tap(self,n,x,y):
        self.c('Goto','G_'+n,x,y,'right',False,Tag=n,Visibility=1)
    def get(self,n,x,y):
        self.c('From','F_'+n,x,y,'right',False,Tag=n,Visibility=1)
    def meter(self,n,x,y,a=False):
        if a:
            self.c('Ammeter','M_'+n,x,y,'left',False);self.tap(n,x+55,y-45)
            self.sig('M_'+n+'.3','G_'+n+'.1',[(x,y-45)])
        else:
            self.c('Voltmeter','M_'+n,x,y,'up',False);self.tap(n,x+60,y)
            self.sig('M_'+n+'.3','G_'+n+'.1')
    def pulse(self,n,x,y,hi,lo,f,duty,delay):
        return self.c('PulseGenerator',n,x,y,'right',True,'south',Hi=hi,Lo=lo,f=f,DutyCycle=duty,Delay=delay,DataType=10)
    def drive(self,n,tag,x,y,hi,lo,f,duty,delay):
        self.pulse(n,x,y,hi,lo,f,duty,delay)
        self.tap(tag,x+85,y);self.sig(n+'.1','G_'+tag+'.1')
    def mos(self,n,x,y,tag,var='Ron'):
        self.c('MosfetWithDiode',n,x,y,'up',True,'east',Ron=var,s_init=0,thermal='',Rth=0,T_init=0)
        self.get(tag,x-65,y);self.sig('F_'+tag+'.1',n+'.3')
    def load(self,n,x,y,tag):
        self.c('CurrentSource',n,x,y,'down',True,'east',False,DiscretizationBehavior=2,StateSpaceInlining=2)
        self.get(tag,x-55,y);self.sig('F_'+tag+'.1',n+'.3')
    def out(self,channels,x,y):
        self.channels=channels;N=len(channels)
        self.c('SignalMux','Vector',x,y,'right',False,Width=N)
        self.c('Output','Samples',x+100,y,'right',True,'south',Index=1,Width=N)
        self.sig('Vector.1','Samples.1')
        for j,n in enumerate(channels):
            yy=y+(2*j-N+1)*20;ym=y+(2*j-N+1)*5
            self.get(n,x-155,yy)
            xx=x-40-20*min(j,N-1-j)
            self.sig('F_'+n+'.1',f'Vector.{j+2}',[] if yy==ym else [(xx,yy),(xx,ym)])
    def save(self):
        a=[];add=a.append
        def pts(z):return '['+'; '.join(f'{x}, {y}'for x,y in z)+']'
        def quote(s):return json.dumps(str(s),ensure_ascii=False)
        W,H=self.size
        add('Plecs {')
        for k,v in [('Name',self.name),('Version','4.8'),('CircuitModel','ContStateSpace'),('StartTime','0'),('TimeSpan',self.span),('Solver','auto'),('MaxStep',self.dt),('RelTol','1e-7'),('InitializationCommands',' '.join(f'{k}={v};'for k,v in self.params.items()))]:
            add('  '+k+' '+quote(v))
        add('  Terminal {\n    Type Output\n    Index "1"\n  }\n  Schematic {')
        add(f'    Location [55, 65; {W+55}, {H+65}]\n    ZoomFactor 1\n    SliderPosition [0, 0]')
        for n,(kind,x,y,d,visible,label,flip,pr)in self.comps.items():
            add('    Component {')
            for k,v in [('Type',kind),('Name',quote(n)),('Show','on'if visible else 'off'),('Position',pts([(x,y)])),('Direction',d),('Flipped','on'if flip else'off'),('LabelPosition',label)]:add('      '+k+' '+v)
            for key,val in pr.items():add('      Parameter {\n        Variable '+quote(key)+'\n        Value '+quote(val)+'\n        Show off\n      }')
            add('    }')
        used=Counter()
        def endpoint(n,prefix,p):
            used[n]+=1;n,i=n.split('.')
            add(p+prefix+'Component '+quote(n)+'\n'+p+prefix+'Terminal '+i)
        def path(start,points,goal,p,signal):
            if points:add(p+'Points '+pts(points))
            line=[start]+list(points)
            if type(goal)==str:
                endpoint(goal,'Dst',p);line.append(self.poles[goal])
            else:
                assert points
                for c,g in goal:
                    add(p+'Branch {');path(points[-1],c,g,p+'  ',signal);add(p+'}')
            for q,r in zip(line,line[1:]):
                if q==r:continue
                assert q[0]==r[0] or q[1]==r[1],(self.name,goal,q,r)
                self.lines.append((q,r,signal))
        for a0,t,q,b0 in self.edges:
            add('    Connection {\n      Type '+t)
            endpoint(a0,'Src','      ')
            path(self.poles[a0],q,b0,'      ',t=='Signal')
            add('    }')
        for x,y,s,h in self.texts:
            msg='<html><body><p>'+('<b>'if h else'')+html.escape(s)+('</b>'if h else'')+'</p></body></html>'
            add('    Annotation {\n      Name '+quote(msg)+'\n      Position '+pts([(x,y)])+'\n    }')
        assert used==Counter(self.poles.keys()),(self.name,[(k,used[k])for k in self.poles if used[k]!=1])
        add('  }\n}')
        text='\n'.join(a)+'\n'
        assert text.count('{')==text.count('}')
        # Geometry tests on icon bodies, excluding leads. No diagonal wires or crossings through bodies.
        boxes={}
        for n,(k,x,y,d,*_) in self.comps.items():
            dx,dy={'From':(9,8),'Goto':(10,8),'SignalMux':(3,5*len(self.channels)),'Output':(19,9),'CurrentSource':(12,12),'PulseGenerator':(18,14),'MosfetWithDiode':(15,14)}.get(k,(10,10))
            boxes[n]=(x-dx,y-dy,x+dx,y+dy)
        def hit(a,b):return max(a[0],b[0])<min(a[2],b[2])and max(a[1],b[1])<min(a[3],b[3])
        clashes=[(a,b)for a,b in combinations(boxes,2)if hit(boxes[a],boxes[b])]
        cuts=[(j,n)for j,(u,v,s)in enumerate(self.lines)for n,b in boxes.items() if hit((min(u[0],v[0])-.1,min(u[1],v[1])-.1,max(u[0],v[0])+.1,max(u[1],v[1])+.1),b)]
        assert not clashes and not cuts,(self.name,clashes,cuts[:9])
        (ROOT/(self.name+'.plecs')).write_text(text,'utf8',newline='\n')
        return {'name':self.name,'component_count':len(self.comps),'connections':len(self.edges),'outputs':self.channels,'model_vars':self.params,'default_span_s':self.span,'max_step_s':self.dt,'wire_segments':len(self.lines),'layout_orthogonal':True,'icon_collisions':clashes,'crossed_icons':cuts,'unused_terminals':0,'duplicate_terminals':0,'c_scripts':0}
def chain_nodes(taps):
    # Nested taps in monotonically increasing x. A tap has (x, y, terminal reference).
    head,*rest=taps
    x,y,term=head
    if rest:
        return ([(x,y)],[((),term),chain_nodes(rest)])
    return ([(x,y)],term)
def bus():
    # Non-isolated loop. Rcom = supply + weighted shared path; Rtail = unshared part.
    a=Sheet('J6_Bus','01    J6 supply and one-way 28D input    |    test currents, not live CAN readings',
       dict(Vs=18, Rcom=0.22, Rtail=0.18, Lline=2e-6, Rf=0.05, Vf=0.32, Rd=0.07,
        Cvm=111.9e-6, Resr=0.06, Vbreak=28.9, Rtv=2.78, R21=15400,R22=1000,Csense=1.1e-6,
        Iarm0=1.4,Iarm1=2.2,Iload0=0.09,Iload1=0.42,Tstart=0.002,Tpulse=0.002,Period=0.020,
        Vinit=17.32,Is0=0.09,Vsense0=1.0561),0.007,2e-6,(1540,705))
    a.src('Supply',75,250)
    a.meter('Ibus',155,110,True)
    a.r('Rshared',260,110,'Rcom')
    a.load('Axes',335,250,'arm')
    a.r('Rtail',415,110,'Rtail')
    a.l('Llead',510,110,'Lline','Is0')
    a.meter('Iin',595,110,True)
    a.meter('J1',665,250)
    a.r('F1_R',735,110,'Rf')
    a.diode('D1',810,110,'Vf','Rd')
    a.r('ESR',900,205,'Resr',True);a.cap('Cbulk',900,310,'Cvm','Vinit')
    a.meter('VM',965,250)
    a.diode('D2_TVS',1080,250,'Vbreak','Rtv','down')
    a.load('Bridge',1180,250,'drive')
    a.r('R21',1270,175,'R21',True);a.r('R22',1270,305,'R22',True)
    a.cap('C40_41',1360,305,'Csense','Vsense0')
    a.meter('PA3',1430,305)
    a.wire('Supply.1','M_Ibus.1',[(75,110)]);a.wire('M_Ibus.2','Rshared.1')
    a.node('Rshared.2',[(335,110)],((),'Axes.1'),((),'Rtail.1'))
    a.wire('Rtail.2','Llead.1');a.wire('Llead.2','M_Iin.1')
    a.node('M_Iin.2',[(665,110)],((),'M_J1.1'),((),'F1_R.1'));a.wire('F1_R.2','D1.1')
    a.node('D1.2',[(900,110)],((),'ESR.1'),chain_nodes([(965,110,'M_VM.1'),(1080,110,'D2_TVS.1'),(1180,110,'Bridge.1'),(1270,110,'R21.1')]))
    a.wire('ESR.2','Cbulk.1')
    a.node('R21.2',[(1270,240)],((),'R22.1'),chain_nodes([(1360,240,'C40_41.1'),(1430,240,'M_PA3.1')]))
    a.node('Supply.2',[(75,385),(335,385)],((),'Axes.2'),chain_nodes([(665,385,'M_J1.2'),(900,385,'Cbulk.2'),(965,385,'M_VM.2'),(1080,385,'D2_TVS.2'),(1180,385,'Bridge.2'),(1270,385,'R22.2'),(1360,385,'C40_41.2'),(1430,385,'M_PA3.2')]))
    a.drive('Axis_step','arm',130,510,'Iarm1','Iarm0','1/Period','Tpulse/Period','Tstart')
    a.drive('Drive_step','drive',130,600,'Iload1','Iload0','1/Period','Tpulse/Period','Tstart')
    a.note(177,449,'01   Load pulses',True)
    a.note(650,467,'02   External fixture and observables',True)
    a.note(650,505,'Ibus includes the other axes. Iin feeds only J1.')
    a.note(650,545,'Drive > 0 draws from VM. Negative current imposes regeneration.')
    a.note(650,585,'F1 is resistance only. D2 is a piecewise linear sensitivity model.')
    a.note(650,625,'Vinit / Is0 / Vsense0 describe start conditions. PA3 is before ADC quantization.')
    a.note(1230,435,'03   Ibus [A], Iin [A], J1 [V], VM [V], PA3 [V]',True)
    a.out(['Ibus','Iin','J1','VM','PA3'],1270,550)
    return a
def bridge():
    a=Sheet('Phase_A','02    SERVO28D phase A    |    four switches, series winding, low-side R9',
        dict(Vs=17.3,Ron=0.03,Rs=0.05,Rcoil=5.6,Lcoil=0.004,F=20000,D=0.2,Dead=120e-9,Pos=1,I0=0),
        .006,1e-6,(1260,720))
    a.src('VM',80,255)
    a.meter('Idc',175,105,True)
    a.mos('Q1_H',335,180,'AH');a.mos('Q1_L',335,350,'AL')
    a.mos('Q2_H',895,180,'BH');a.mos('Q2_L',895,350,'BL')
    a.r('RA',470,265,'Rcoil');a.l('LA',590,265,'Lcoil','I0')
    a.meter('Iph',715,265,True)
    a.r('R9',335,430,'Rs',True)
    a.meter('Vsh',460,430);a.meter('Vab',1030,265)
    a.wire('VM.1','M_Idc.1',[(80,105)])
    a.node('M_Idc.2',[(335,105)],((),'Q1_H.1'),([(895,105)],'Q2_H.1'))
    a.node('Q1_H.2',[(335,265)],((),'Q1_L.1'),([(395,265)],[((),'RA.1'),([(395,135),(1030,135)],'M_Vab.1')]))
    a.wire('RA.2','LA.1');a.wire('LA.2','M_Iph.1')
    a.node('Q2_H.2',[(895,265)],((),'M_Iph.2'),([(895,300)],[((),'Q2_L.1'),([(1030,300)],'M_Vab.2')]))
    a.node('Q1_L.2',[(335,390)],((),'R9.1'),([(460,390)],'M_Vsh.1'))
    a.node('VM.2',[(80,490),(335,490)],((),'R9.2'),chain_nodes([(460,490,'M_Vsh.2'),(895,490,'Q2_L.2')]))
    for x,tag,enable in [(115,'A','Pos'),(400,'B','(1-Pos)')]:
        a.drive(tag+'_upper',tag+'H',x,565,enable,0,'F','D','Dead')
        a.drive(tag+'_lower',tag+'L',x,645,1,'1-'+enable,'F','1-D-2*Dead*F','D/F+2*Dead')
    a.note(690,390,'Standstill PWM fixture',True)
    a.note(690,420,'Pos = 1 or 0 reverses winding current.')
    a.note(690,447,'One leg chops. Opposite lower FET stays on.')
    a.note(960,542,'Idc [A], Iph [A], Vsh [V], Vab [V]',True)
    a.out(['Idc','Iph','Vsh','Vab'],1000,625)
    return a
def buck():
    a=Sheet('Buck_5V','03    MD8942 synchronous buck power stage    |    imposed duty, continuous conduction only',
        dict(Vs=17.3,F=1.1e6,D=0.31,Ron=.65,L1=10e-6,RL=.10,Cap=67.6e-6,ESR=0.01,
             Ibase=.25,Istep=.25,StepT=20e-6,Iinit=.25,Vinit=5.15306),50e-6,2e-8,(1230,655))
    a.src('VM',85,225)
    a.meter('Ivm',170,105,True)
    a.mos('HS',310,170,'pwm')
    a.mos('LS',310,330,'sync')
    a.l('L1',440,250,'L1','Iinit')
    a.r('DCR',545,250,'RL')
    a.meter('IL',650,250,True)
    a.r('ESR',765,295,'ESR',True)
    a.cap('Cout',765,365,'Cap','Vinit')
    a.load('Load',915,330,'load')
    a.meter('V5',1050,330)
    a.wire('VM.1','M_Ivm.1',[(85,105)])
    a.wire('M_Ivm.2','HS.1',[(310,105)])
    a.node('HS.2',[(310,250)],((),'LS.1'),((),'L1.1'))
    a.wire('L1.2','DCR.1');a.wire('DCR.2','M_IL.1')
    a.node('M_IL.2',[(765,250)],((),'ESR.1'),chain_nodes([(915,250,'Load.1'),(1050,250,'M_V5.1')]))
    a.wire('ESR.2','Cout.1')
    a.node('VM.2',[(85,420),(310,420)],((),'LS.2'),chain_nodes([(765,420,'Cout.2'),(915,420,'Load.2'),(1050,420,'M_V5.2')]))
    a.drive('Drive_H','pwm',100,505,1,0,'F','D',0)
    a.drive('Drive_L','sync',100,585,0,1,'F','D',0)
    a.c('Step','Load_step',380,545,'right',True,Time='StepT',Before='Ibase',After='Istep',DataType=10)
    a.tap('load',470,545);a.sig('Load_step.1','G_load.1')
    a.note(785,95,'CCM transfer and load-step fixture',True)
    a.note(785,135,'Ideal complementary timing, finite switch and copper resistance.')
    a.note(785,170,'External duty is fixed. No proprietary loop, PFM or peak limiter.')
    a.note(915,480,'Ivm [A], IL [A], V5 [V]',True)
    a.out(['Ivm','IL','V5'],970,550)
    return a
if __name__=='__main__':
    data=[m().save() for m in [bus,bridge,buck]]
    (RESULTS/'layout.json').write_text(json.dumps(data,indent=2),'utf8')
    for item in data:print(item['name'],item['component_count'],item['connections'],item['outputs'])
